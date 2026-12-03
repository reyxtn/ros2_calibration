#include "go2_calib/cloud_pair_calib_node.hpp"

#include <chrono>
#include <optional>

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/exceptions.h>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/ros_helpers.hpp"

namespace go2_calib
{

CloudPairCalibNode::CloudPairCalibNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("cloud_pair_calib", options)
{
  const auto source_topic = declare_parameter<std::string>("source_topic", "/utlidar/cloud");
  const auto target_topic = declare_parameter<std::string>("target_topic", "/lidar_points");
  const auto stationary_topic =
    declare_parameter<std::string>("stationary_topic", "/go2_calib/stationary");
  const bool require_stationary = declare_parameter<bool>("require_stationary", true);
  const double stationary_timeout = declare_parameter<double>("stationary_timeout", 2.0);
  parent_frame_ = declare_parameter<std::string>("parent_frame", "hesai_lidar");
  child_frame_ = declare_parameter<std::string>("child_frame", "utlidar_lidar");
  tf_child_frame_ = declare_parameter<std::string>("tf_child_frame", "");
  if (tf_child_frame_.empty()) {
    tf_child_frame_ = child_frame_;
  }
  const bool publish_tf = declare_parameter<bool>("publish_tf", true);
  source_scans_ = static_cast<std::size_t>(std::max<int64_t>(
      1, declare_parameter<int64_t>("source_scans", static_cast<int64_t>(source_scans_))));
  target_scans_ = static_cast<std::size_t>(std::max<int64_t>(
      1, declare_parameter<int64_t>("target_scans", static_cast<int64_t>(target_scans_))));
  min_inlier_ratio_ = declare_parameter<double>("min_inlier_ratio", min_inlier_ratio_);
  max_rmse_ = declare_parameter<double>("max_rmse", max_rmse_);
  const double period = std::max(0.1, declare_parameter<double>("update_period", 2.0));

  PairAlignConfig align;
  align.registration = declareRegistrationConfig(*this, align.registration);
  align.planar = declare_parameter<bool>("planar", align.planar);
  search_heading_ = declare_parameter<bool>("search_heading", search_heading_);

  align.level_start = declare_parameter<bool>("level_start", align.level_start);
  align.floor_min_depth = declare_parameter<double>("level.min_depth", align.floor_min_depth);
  align.floor.max_tilt_deg = 30.0;
  align.floor.distance_threshold =
    declare_parameter<double>("level.distance_threshold", align.floor.distance_threshold);
  align.floor.max_tilt_deg = declare_parameter<double>("level.max_tilt_deg", align.floor.max_tilt_deg);
  align.floor.min_inliers = static_cast<std::size_t>(std::max<int64_t>(
      3, declare_parameter<int64_t>("level.min_inliers", static_cast<int64_t>(align.floor.min_inliers))));

  PreprocessConfig source_defaults;
  source_defaults.voxel_size = 0.05;
  PreprocessConfig target_defaults;
  target_defaults.voxel_size = 0.05;
  source_preprocessor_ = std::make_unique<CloudPreprocessor>(
    declarePreprocessConfig(*this, "source", source_defaults));
  target_preprocessor_ = std::make_unique<CloudPreprocessor>(
    declarePreprocessConfig(*this, "target", target_defaults));
  aligner_ = std::make_unique<PairAligner>(align);
  planar_ = align.planar;

  filter_ = std::make_unique<ExtrinsicFilter>(declareFilterConfig(*this), declarePrior(*this));
  publisher_ = std::make_unique<ExtrinsicPublisher>(
    *this, parent_frame_, child_frame_, publish_tf, declareOutputPath(*this));
  gate_ = std::make_unique<StationaryGate>(
    *this, stationary_topic, stationary_timeout, require_stationary);
  source_clouds_ = CloudAccumulator(source_scans_);
  target_clouds_ = CloudAccumulator(target_scans_);

  if (tf_child_frame_ != child_frame_) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
  }

  const rclcpp::QoS input_qos = declareInputQoS(*this);
  source_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    source_topic, input_qos,
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onSource(msg);});
  target_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    target_topic, input_qos,
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onTarget(msg);});
  timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_ = create_wall_timer(
    std::chrono::duration<double>(period), [this]() {onTimer();}, timer_group_);

  RCLCPP_INFO(
    get_logger(), "Calibrating %s -> %s by registering %s onto %s, result file %s",
    parent_frame_.c_str(), child_frame_.c_str(), source_topic.c_str(), target_topic.c_str(),
    publisher_->path().c_str());
}

Cloud::Ptr CloudPairCalibNode::prepare(
  const sensor_msgs::msg::PointCloud2 & msg, const std::string & expected_frame,
  const CloudPreprocessor & preprocessor)
{
  if (msg.header.frame_id != expected_frame) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Cloud frame is %s, expected %s; skipping",
      msg.header.frame_id.c_str(), expected_frame.c_str());
    return nullptr;
  }
  const Cloud::Ptr raw = toCloud(msg);
  if (!raw) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Malformed PointCloud2; skipping");
    return nullptr;
  }
  return preprocessor.process(*raw);
}

void CloudPairCalibNode::onSource(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!gate_->isStationary()) {
    std::lock_guard<std::mutex> lock(mutex_);
    source_clouds_.clear();
    target_clouds_.clear();
    return;
  }
  const Cloud::Ptr cloud = prepare(*msg, child_frame_, *source_preprocessor_);
  std::lock_guard<std::mutex> lock(mutex_);
  source_clouds_.add(cloud);
}

void CloudPairCalibNode::onTarget(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!gate_->isStationary()) {
    std::lock_guard<std::mutex> lock(mutex_);
    source_clouds_.clear();
    target_clouds_.clear();
    return;
  }
  const Cloud::Ptr cloud = prepare(*msg, parent_frame_, *target_preprocessor_);
  std::lock_guard<std::mutex> lock(mutex_);
  target_clouds_.add(cloud);
}

void CloudPairCalibNode::onTimer()
{
  Cloud::Ptr source;
  Cloud::Ptr target;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (source_clouds_.size() < source_scans_ || target_clouds_.size() < target_scans_) {
      return;
    }
    source = source_clouds_.merged();
    target = target_clouds_.merged();
    source_clouds_.clear();
    target_clouds_.clear();
  }

  const auto start = std::chrono::steady_clock::now();
  const bool search = search_heading_ && !filter_->initialized() && !seed_;
  const Eigen::Isometry3d guess = filter_->initialized() ? filter_->current() :
    seed_ ? *seed_ : filter_->current();
  const PairAlignment alignment = aligner_->align(source, target, guess, search);
  const Registration & registration = alignment.registration;
  const double seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  if (alignment.level) {
    RCLCPP_DEBUG(
      get_logger(), "Floor heights: source %.3f m, target %.3f m",
      alignment.level->source_height, alignment.level->target_height);
  }

  const bool good = registration.converged && registration.inlier_ratio >= min_inlier_ratio_ &&
    registration.rmse <= max_rmse_;
  if (!filter_->initialized()) {
    seed_.reset();
    if (good) {
      seed_ = registration.transform;
    }
  }
  if (!good) {
    if (!registration.converged) {
      RCLCPP_INFO(
        get_logger(), "Registration failed%s, %zu/%zu points, %.2f s",
        alignment.level || !planar_ ? "" : ": floor missing in one cloud",
        source->size(), target->size(), seconds);
      return;
    }
    RCLCPP_INFO(
      get_logger(), "Registration rejected: %s, inliers %.2f, rmse %.3f m, %zu/%zu points, %.2f s",
      describe(registration.transform).c_str(), registration.inlier_ratio, registration.rmse,
      source->size(), target->size(), seconds);
    return;
  }

  const FilterResult result = filter_->update(registration.transform);
  if (result == FilterResult::kRejected || result == FilterResult::kPending) {
    RCLCPP_INFO(
      get_logger(), "Registration %s: %s, inliers %.2f, rmse %.3f m, %.2f s",
      result == FilterResult::kPending ? "pending" : "rejected by the filter",
      describe(registration.transform).c_str(), registration.inlier_ratio, registration.rmse,
      seconds);
    return;
  }
  RCLCPP_INFO(
    get_logger(), "Link %s, step %.4f deg %.4f m, inliers %.2f, rmse %.3f m, %.2f s%s",
    describe(filter_->current()).c_str(), rad2deg(filter_->lastStepRotation()),
    filter_->lastStepTranslation(), registration.inlier_ratio, registration.rmse, seconds,
    result == FilterResult::kInitialized ? ", initialized" : "");
  publishLink(filter_->current());
}

void CloudPairCalibNode::publishLink(const Eigen::Isometry3d & link)
{
  if (!publisher_->save(link, "registered point clouds")) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Could not write %s", publisher_->path().c_str());
  }
  if (tf_child_frame_ == child_frame_) {
    publisher_->sendTf(link, child_frame_);
    return;
  }
  try {
    const auto msg = tf_buffer_->lookupTransform(child_frame_, tf_child_frame_, tf2::TimePointZero);
    publisher_->sendTf(link * fromTransformMsg(msg.transform), tf_child_frame_);
  } catch (const tf2::TransformException & error) {
    RCLCPP_WARN(
      get_logger(), "No TF from %s to %s yet, so %s is not published: %s",
      tf_child_frame_.c_str(), child_frame_.c_str(), tf_child_frame_.c_str(), error.what());
  }
}

}  // namespace go2_calib

RCLCPP_COMPONENTS_REGISTER_NODE(go2_calib::CloudPairCalibNode)
