#include "go2_calib/floor_calib_node.hpp"

#include <chrono>

#include <rclcpp_components/register_node_macro.hpp>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/ros_helpers.hpp"

namespace go2_calib
{

FloorCalibNode::FloorCalibNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("floor_calib", options)
{
  const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/lidar_points");
  const auto planar_topic = declare_parameter<std::string>("planar_topic", "/go2_calib/hesai_planar");
  const auto stationary_topic =
    declare_parameter<std::string>("stationary_topic", "/go2_calib/stationary");
  const bool require_stationary = declare_parameter<bool>("require_stationary", true);
  const double stationary_timeout = declare_parameter<double>("stationary_timeout", 2.0);
  parent_frame_ = declare_parameter<std::string>("parent_frame", "base_link");
  child_frame_ = declare_parameter<std::string>("child_frame", "hesai_lidar");
  const bool publish_tf = declare_parameter<bool>("publish_tf", true);
  base_height_ = declare_parameter<double>("base_height", base_height_);
  floor_band_ = std::max(0.01, declare_parameter<double>("floor_band", floor_band_));
  min_scans_ = static_cast<std::size_t>(std::max<int64_t>(
      1, declare_parameter<int64_t>("scans_per_update", static_cast<int64_t>(min_scans_))));
  const double period = std::max(0.1, declare_parameter<double>("update_period", 1.0));

  PlaneFitConfig plane;
  plane.distance_threshold = declare_parameter<double>("plane.distance_threshold", plane.distance_threshold);
  plane.max_tilt_deg = declare_parameter<double>("plane.max_tilt_deg", plane.max_tilt_deg);
  plane.max_iterations = static_cast<int>(declare_parameter<int64_t>("plane.max_iterations", plane.max_iterations));
  plane.min_inliers = static_cast<std::size_t>(std::max<int64_t>(
      3, declare_parameter<int64_t>("plane.min_inliers", static_cast<int64_t>(plane.min_inliers))));

  PreprocessConfig cloud_defaults;
  cloud_defaults.max_range = 10.0;
  preprocessor_ = std::make_unique<CloudPreprocessor>(
    declarePreprocessConfig(*this, "cloud", cloud_defaults));
  fitter_ = std::make_unique<PlaneFitter>(plane);

  prior_ = declarePrior(*this);
  prior_yaw_ = matrixToRpy(prior_.linear()).z();
  planar_yaw_ = prior_yaw_;
  planar_xy_ = prior_.translation().head<2>();
  filter_ = std::make_unique<ExtrinsicFilter>(declareFilterConfig(*this), prior_);
  publisher_ = std::make_unique<ExtrinsicPublisher>(
    *this, parent_frame_, child_frame_, publish_tf, declareOutputPath(*this));
  gate_ = std::make_unique<StationaryGate>(
    *this, stationary_topic, stationary_timeout, require_stationary);
  accumulator_ = CloudAccumulator(min_scans_);

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    cloud_topic, declareInputQoS(*this),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(msg);});
  if (!planar_topic.empty()) {
    planar_sub_ = create_subscription<geometry_msgs::msg::TransformStamped>(
      planar_topic, rclcpp::QoS(1).transient_local(),
      [this](geometry_msgs::msg::TransformStamped::ConstSharedPtr msg) {onPlanar(msg);});
  }
  timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_ = create_wall_timer(
    std::chrono::duration<double>(period), [this]() {onTimer();}, timer_group_);

  RCLCPP_INFO(
    get_logger(), "Calibrating %s -> %s from the floor in %s, result file %s",
    parent_frame_.c_str(), child_frame_.c_str(), cloud_topic.c_str(), publisher_->path().c_str());
}

void FloorCalibNode::onPlanar(geometry_msgs::msg::TransformStamped::ConstSharedPtr msg)
{
  if (msg->header.frame_id != parent_frame_ || msg->child_frame_id != child_frame_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Walking result is for %s -> %s, expected %s -> %s; ignoring",
      msg->header.frame_id.c_str(), msg->child_frame_id.c_str(), parent_frame_.c_str(), child_frame_.c_str());
    return;
  }
  const Eigen::Isometry3d planar = fromTransformMsg(msg->transform);
  if (!planar.matrix().allFinite()) {
    return;
  }
  std::lock_guard<std::mutex> lock(planar_mutex_);
  planar_yaw_ = matrixToRpy(planar.linear()).z();
  planar_xy_ = planar.translation().head<2>();
  from_walking_ = true;
}

void FloorCalibNode::onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!gate_->isStationary()) {
    std::lock_guard<std::mutex> lock(mutex_);
    accumulator_.clear();
    return;
  }
  if (msg->header.frame_id != child_frame_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Cloud frame is %s, expected %s; skipping",
      msg->header.frame_id.c_str(), child_frame_.c_str());
    return;
  }
  const Cloud::Ptr raw = toCloud(*msg);
  if (!raw) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Malformed PointCloud2; skipping");
    return;
  }
  const Cloud::Ptr clean = preprocessor_->process(*raw);
  std::lock_guard<std::mutex> lock(mutex_);
  accumulator_.add(clean);
}

Cloud::Ptr FloorCalibNode::cropNearFloor(
  const Cloud & cloud, const Eigen::Isometry3d & base_from_sensor) const
{
  const Eigen::Vector3f up = (base_from_sensor.linear().transpose() * Eigen::Vector3d::UnitZ()).cast<float>();
  const float sensor_height = static_cast<float>(base_height_ + base_from_sensor.translation().z());
  const float band = static_cast<float>(floor_band_);
  Cloud::Ptr out(new Cloud);
  for (const auto & p : cloud) {
    const float height = up.dot(p.getVector3fMap()) + sensor_height;
    if (std::abs(height) < band) {
      out->push_back(p);
    }
  }
  out->width = static_cast<std::uint32_t>(out->size());
  out->height = 1;
  return out;
}

void FloorCalibNode::onTimer()
{
  Cloud::Ptr merged;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (accumulator_.size() < min_scans_) {
      return;
    }
    merged = accumulator_.merged();
    accumulator_.clear();
  }

  const Eigen::Isometry3d current = filter_->current();
  const Cloud::Ptr floor = cropNearFloor(*merged, current);
  const Eigen::Vector3d expected_up = current.linear().transpose() * Eigen::Vector3d::UnitZ();
  const auto plane = fitter_->fit(floor, expected_up);
  if (!plane) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "No floor found among %zu points near the expected height",
      floor->size());
    return;
  }

  Eigen::Isometry3d candidate = Eigen::Isometry3d::Identity();
  candidate.linear() = levelRotation(plane->normal, prior_yaw_);
  candidate.translation() = Eigen::Vector3d(
    prior_.translation().x(), prior_.translation().y(), plane->offset - base_height_);

  const FilterResult result = filter_->update(candidate);
  if (result == FilterResult::kRejected || result == FilterResult::kPending) {
    RCLCPP_INFO(
      get_logger(), "Floor estimate %s: %s, %zu inliers",
      result == FilterResult::kPending ? "pending" : "rejected", describe(candidate).c_str(),
      plane->inliers);
    return;
  }

  double yaw;
  Eigen::Vector2d xy;
  bool from_walking;
  {
    std::lock_guard<std::mutex> lock(planar_mutex_);
    yaw = planar_yaw_;
    xy = planar_xy_;
    from_walking = from_walking_;
  }
  Eigen::Isometry3d link = filter_->current();
  link.linear() = levelRotation(link.linear().transpose() * Eigen::Vector3d::UnitZ(), yaw);
  link.translation().x() = xy.x();
  link.translation().y() = xy.y();

  RCLCPP_INFO(
    get_logger(), "Floor link %s, step %.4f deg %.4f m, %zu inliers%s", describe(link).c_str(),
    rad2deg(filter_->lastStepRotation()), filter_->lastStepTranslation(), plane->inliers,
    result == FilterResult::kInitialized ? ", initialized" : "");
  publisher_->sendTf(link, child_frame_);
  const char * note = from_walking ?
    "roll, pitch and z from the floor; x, y and yaw from walking" :
    "roll, pitch and z from the floor; x, y and yaw are the prior";
  if (!publisher_->save(link, note)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Could not write %s", publisher_->path().c_str());
  }
}

}  // namespace go2_calib

RCLCPP_COMPONENTS_REGISTER_NODE(go2_calib::FloorCalibNode)
