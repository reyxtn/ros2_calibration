#include "go2_calib/motion_calib_node.hpp"

#include <chrono>
#include <cmath>

#include <rclcpp_components/register_node_macro.hpp>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/ros_helpers.hpp"

namespace go2_calib
{

MotionCalibNode::MotionCalibNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("motion_calib", options)
{
  const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/lidar_points");
  const auto odom_topic = declare_parameter<std::string>("odom_topic", "/utlidar/robot_odom");
  const auto output_topic = declare_parameter<std::string>("output_topic", "/go2_calib/hesai_planar");
  parent_frame_ = declare_parameter<std::string>("parent_frame", "base_link");
  child_frame_ = declare_parameter<std::string>("child_frame", "hesai_lidar");
  pair_interval_ = std::max(0.1, declare_parameter<double>("pair_interval", pair_interval_));
  max_odom_gap_ = std::max(0.005, declare_parameter<double>("max_odom_gap", max_odom_gap_));
  min_inlier_ratio_ = declare_parameter<double>("min_inlier_ratio", min_inlier_ratio_);

  HandEyeConfig hand_eye;
  hand_eye.straight_max_turn_deg =
    declare_parameter<double>("straight_max_turn_deg", hand_eye.straight_max_turn_deg);
  hand_eye.straight_min_distance =
    declare_parameter<double>("straight_min_distance", hand_eye.straight_min_distance);
  hand_eye.turn_min_deg = declare_parameter<double>("turn_min_deg", hand_eye.turn_min_deg);
  hand_eye.min_straight = static_cast<std::size_t>(std::max<int64_t>(
      3, declare_parameter<int64_t>("min_straight", static_cast<int64_t>(hand_eye.min_straight))));
  hand_eye.min_turns = static_cast<std::size_t>(std::max<int64_t>(
      3, declare_parameter<int64_t>("min_turns", static_cast<int64_t>(hand_eye.min_turns))));
  hand_eye.max_samples = static_cast<std::size_t>(std::max<int64_t>(
      10, declare_parameter<int64_t>("max_samples", static_cast<int64_t>(hand_eye.max_samples))));

  RegistrationConfig registration;
  registration.correspondence_distances = {1.0, 0.5, 0.2};
  registration.max_iterations = 30;
  PreprocessConfig cloud_defaults;
  cloud_defaults.min_range = 0.8;
  cloud_defaults.max_range = 20.0;
  cloud_defaults.voxel_size = 0.1;

  preprocessor_ = std::make_unique<CloudPreprocessor>(declarePreprocessConfig(*this, "cloud", cloud_defaults));
  registrar_ = std::make_unique<CloudRegistrar>(declareRegistrationConfig(*this, registration));
  hand_eye_ = std::make_unique<PlanarHandEye>(hand_eye);
  prior_ = declarePrior(*this);

  const rclcpp::QoS input_qos = declareInputQoS(*this);
  link_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>(
    output_topic, rclcpp::QoS(1).transient_local());
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdom(msg);});
  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    cloud_topic, input_qos,
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(msg);});
  timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {onTimer();}, timer_group_);

  RCLCPP_INFO(
    get_logger(), "Calibrating %s -> %s heading and position from %s while walking, using %s",
    parent_frame_.c_str(), child_frame_.c_str(), cloud_topic.c_str(), odom_topic.c_str());
}

// The sensors stamp with unrelated clocks, so scans and odometry are paired by arrival time.
void MotionCalibNode::onOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  const Eigen::Isometry3d pose = fromPoseMsg(msg->pose.pose);
  if (!pose.matrix().allFinite()) {
    return;
  }
  const rclcpp::Time now = get_clock()->now();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!odom_.empty() && now < odom_.back().first) {
    odom_.clear();
  }
  odom_.emplace_back(now, pose);
  while (!odom_.empty() && (now - odom_.front().first).seconds() > 5.0) {
    odom_.pop_front();
  }
}

void MotionCalibNode::onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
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
  Scan scan{get_clock()->now(), preprocessor_->process(*raw)};
  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = scan;
}

std::optional<Eigen::Isometry3d> MotionCalibNode::bodyAt(const rclcpp::Time & time) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::optional<Eigen::Isometry3d> best;
  double best_gap = max_odom_gap_;
  for (const auto & entry : odom_) {
    const double gap = std::abs((entry.first - time).seconds());
    if (gap <= best_gap) {
      best_gap = gap;
      best = entry.second;
    }
  }
  return best;
}

Eigen::Isometry3d MotionCalibNode::currentLink() const
{
  if (!estimate_) {
    return prior_;
  }
  return makeIsometry(
    Eigen::Vector3d(estimate_->x, estimate_->y, prior_.translation().z()),
    Eigen::Vector3d(0.0, 0.0, estimate_->yaw));
}

void MotionCalibNode::onTimer()
{
  std::optional<Scan> latest;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest = latest_;
  }
  if (!latest || !latest->cloud || (anchor_ && latest->time == anchor_->time)) {
    return;
  }
  if (!anchor_ || latest->time < anchor_->time) {
    anchor_ = latest;
    return;
  }
  const double interval = (latest->time - anchor_->time).seconds();
  if (interval < pair_interval_) {
    return;
  }
  const Scan start = *anchor_;
  anchor_ = latest;
  if (interval > 2.0 * pair_interval_) {
    return;
  }

  const auto body_start = bodyAt(start.time);
  const auto body_end = bodyAt(latest->time);
  if (!body_start || !body_end) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "No odometry near the scan times; is %s running?",
      odom_sub_->get_topic_name());
    return;
  }
  const Eigen::Isometry3d body_motion = body_start->inverse() * (*body_end);
  if (!hand_eye_->wants(body_motion)) {
    return;
  }

  const Eigen::Isometry3d link = currentLink();
  const Eigen::Isometry3d guess = link.inverse() * body_motion * link;
  const Registration sensor_motion = registrar_->align(latest->cloud, start.cloud, guess);
  RCLCPP_DEBUG(
    get_logger(), "Step over %.2f s: body moved %.2f m and turned %.1f deg; registration %s, inliers %.2f",
    interval, body_motion.translation().head<2>().norm(), rad2deg(matrixToRpy(body_motion.linear()).z()),
    sensor_motion.converged ? "converged" : "failed", sensor_motion.inlier_ratio);
  if (!sensor_motion.converged || sensor_motion.inlier_ratio < min_inlier_ratio_) {
    ++failed_registrations_;
    return;
  }
  if (hand_eye_->add(body_motion, sensor_motion.transform)) {
    ++accepted_steps_;
  }
  estimate_ = hand_eye_->solve();
  report();
}

void MotionCalibNode::report()
{
  if (accepted_steps_ < reported_steps_ + 10) {
    return;
  }
  reported_steps_ = accepted_steps_;
  if (!estimate_) {
    RCLCPP_INFO(
      get_logger(), "Collected %zu straight and %zu turning steps, %zu failed; walk straight and turn",
      hand_eye_->straightCount(), hand_eye_->turnCount(), failed_registrations_);
    return;
  }
  RCLCPP_INFO(
    get_logger(), "Planar link yaw %.2f deg, spread %.2f deg, x %.3f y %.3f m, odom scale %.3f, "
    "rms %.3f m, from %zu straight and %zu turning steps",
    rad2deg(estimate_->yaw), rad2deg(estimate_->yaw_spread), estimate_->x, estimate_->y,
    estimate_->odom_scale, estimate_->rms, estimate_->straight, estimate_->turns);

  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = get_clock()->now();
  msg.header.frame_id = parent_frame_;
  msg.child_frame_id = child_frame_;
  msg.transform = toTransformMsg(
    makeIsometry(Eigen::Vector3d(estimate_->x, estimate_->y, 0.0), Eigen::Vector3d(0.0, 0.0, estimate_->yaw)));
  link_pub_->publish(msg);
}

}  // namespace go2_calib

RCLCPP_COMPONENTS_REGISTER_NODE(go2_calib::MotionCalibNode)
