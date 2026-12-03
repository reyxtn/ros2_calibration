#include "go2_calib/imu_calib_node.hpp"

#include <array>

#include <rclcpp_components/register_node_macro.hpp>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/ros_helpers.hpp"

namespace go2_calib
{

namespace
{

Eigen::Vector3d toEigen(const geometry_msgs::msg::Vector3 & v)
{
  return Eigen::Vector3d(v.x, v.y, v.z);
}

geometry_msgs::msg::Vector3 toVector3(const Eigen::Vector3d & v)
{
  geometry_msgs::msg::Vector3 out;
  out.x = v.x();
  out.y = v.y();
  out.z = v.z();
  return out;
}

void rotateCovariance(const Eigen::Matrix3d & rotation, std::array<double, 9> & covariance)
{
  if (covariance[0] < 0.0) {
    return;
  }
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> c(covariance.data());
  const Eigen::Matrix3d rotated = rotation * c * rotation.transpose();
  c = rotated;
}

}  // namespace

ImuCalibNode::ImuCalibNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("imu_calib", options)
{
  const auto imu_topic = declare_parameter<std::string>("imu_topic", "/utlidar/imu");
  const auto odom_topic = declare_parameter<std::string>("odom_topic", "/utlidar/robot_odom");
  const auto output_topic = declare_parameter<std::string>("output_topic", "/utlidar/imu_corrected");
  const auto stationary_topic =
    declare_parameter<std::string>("stationary_topic", "/go2_calib/stationary");
  parent_frame_ = declare_parameter<std::string>("parent_frame", "base_link");
  child_frame_ = declare_parameter<std::string>("child_frame", "utlidar_imu");
  const bool publish_tf = declare_parameter<bool>("publish_tf", true);

  StationaryConfig stationary;
  stationary.window_size = static_cast<std::size_t>(std::max<int64_t>(
      2, declare_parameter<int64_t>("stationary.window_size", stationary.window_size)));
  stationary.gyro_max = declare_parameter<double>("stationary.gyro_max", stationary.gyro_max);
  stationary.accel_norm_tol =
    declare_parameter<double>("stationary.accel_norm_tol", stationary.accel_norm_tol);
  stationary.accel_std_max =
    declare_parameter<double>("stationary.accel_std_max", stationary.accel_std_max);

  const bool require_standing = declare_parameter<bool>("require_standing", true);
  const double min_height = declare_parameter<double>("standing.min_height", 0.25);
  const double max_height = declare_parameter<double>("standing.max_height", 0.40);
  const double odom_timeout = declare_parameter<double>("standing.timeout", 1.0);

  GyroAlignConfig gyro;
  gyro.min_rate = declare_parameter<double>("gyro.min_rate", gyro.min_rate);
  gyro.min_second_axis_rate =
    declare_parameter<double>("gyro.min_second_axis_rate", gyro.min_second_axis_rate);
  gyro.min_samples = static_cast<std::size_t>(std::max<int64_t>(
      10, declare_parameter<int64_t>("gyro.min_samples", static_cast<int64_t>(gyro.min_samples))));
  update_every_ = static_cast<std::size_t>(std::max<int64_t>(
      1, declare_parameter<int64_t>("gyro.update_every", static_cast<int64_t>(update_every_))));

  const Eigen::Isometry3d prior = declarePrior(*this);
  imu_position_ = prior.translation();
  base_from_imu_ = prior.linear();

  detector_ = std::make_unique<StationaryDetector>(stationary);
  posture_ = std::make_unique<PostureGate>(
    *this, odom_topic, min_height, max_height, odom_timeout, require_standing);
  aligner_ = std::make_unique<GyroAligner>(gyro);
  filter_ = std::make_unique<ExtrinsicFilter>(declareFilterConfig(*this), prior);
  publisher_ = std::make_unique<ExtrinsicPublisher>(
    *this, parent_frame_, child_frame_, publish_tf, declareOutputPath(*this));

  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(output_topic, rclcpp::SensorDataQoS());
  stationary_pub_ = create_publisher<std_msgs::msg::Bool>(stationary_topic, rclcpp::QoS(10));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    imu_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(msg);});
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdom(msg);});

  RCLCPP_INFO(
    get_logger(), "Calibrating %s -> %s by matching %s gyro to %s turn rates, result file %s",
    parent_frame_.c_str(), child_frame_.c_str(), imu_topic.c_str(), odom_topic.c_str(),
    publisher_->path().c_str());
}

void ImuCalibNode::onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  const Eigen::Vector3d gyro = toEigen(msg->angular_velocity);
  const Eigen::Vector3d accel = toEigen(msg->linear_acceleration);
  if (!gyro.allFinite() || !accel.allFinite()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping IMU sample with NaN or inf");
    return;
  }
  gyro_sum_ += gyro;
  ++gyro_count_;

  if (filter_->initialized()) {
    publishCorrected(*msg);
  }

  if (!detector_->addSample(gyro, accel)) {
    return;
  }
  const bool still = detector_->isStationary();
  const bool standing = posture_->isStanding();
  std_msgs::msg::Bool flag;
  flag.data = still && standing;
  stationary_pub_->publish(flag);
  if (detector_->accelScale() == 0.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Accel norm is neither about 1 g nor about 9.8 m/s^2");
  }
  if (still && !standing) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000, "Robot is still but not standing, body height %.2f m; waiting",
      posture_->height());
  }
}

// Each odometry message is paired with the mean gyro since the previous one, so both cover the same time.
void ImuCalibNode::onOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  if (gyro_count_ == 0) {
    return;
  }
  const Eigen::Vector3d imu_rate = gyro_sum_ / static_cast<double>(gyro_count_);
  gyro_sum_.setZero();
  gyro_count_ = 0;
  if (!aligner_->add(toEigen(msg->twist.twist.angular), imu_rate)) {
    return;
  }
  if (++pairs_since_update_ >= update_every_) {
    pairs_since_update_ = 0;
    updateCalibration();
  }
}

void ImuCalibNode::updateCalibration()
{
  const auto alignment = aligner_->solve();
  if (!alignment) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000, "Collected %zu turning samples; walk and turn to finish",
      aligner_->samples());
    return;
  }

  Eigen::Isometry3d candidate = Eigen::Isometry3d::Identity();
  candidate.linear() = alignment->base_from_imu;
  candidate.translation() = imu_position_;
  const FilterResult result = filter_->update(candidate);
  if (result == FilterResult::kRejected || result == FilterResult::kPending) {
    RCLCPP_INFO(
      get_logger(), "Gyro estimate %s: %s, residual %.3f of %.3f rad/s",
      result == FilterResult::kPending ? "pending" : "rejected", describe(candidate).c_str(),
      alignment->residual, alignment->rate_rms);
    return;
  }

  base_from_imu_ = filter_->current().linear();
  RCLCPP_INFO(
    get_logger(), "IMU link %s, step %.4f deg, residual %.3f of %.3f rad/s, %zu samples%s",
    describe(filter_->current()).c_str(), rad2deg(filter_->lastStepRotation()), alignment->residual,
    alignment->rate_rms, alignment->samples, result == FilterResult::kInitialized ? ", initialized" : "");
  publisher_->sendTf(filter_->current(), child_frame_);
  const char * note = "rotation from gyro against odometry turn rates; position is the prior";
  if (!publisher_->save(filter_->current(), note)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Could not write %s", publisher_->path().c_str());
  }
}

// Only the gyro shares the calibrated frame, so accel and orientation are marked unknown.
void ImuCalibNode::publishCorrected(const sensor_msgs::msg::Imu & msg)
{
  sensor_msgs::msg::Imu out;
  out.header = msg.header;
  out.header.frame_id = parent_frame_;
  out.angular_velocity = toVector3(base_from_imu_ * toEigen(msg.angular_velocity));
  out.angular_velocity_covariance = msg.angular_velocity_covariance;
  rotateCovariance(base_from_imu_, out.angular_velocity_covariance);
  out.orientation.w = 1.0;
  out.orientation_covariance[0] = -1.0;
  out.linear_acceleration_covariance[0] = -1.0;
  imu_pub_->publish(out);
}

}  // namespace go2_calib

RCLCPP_COMPONENTS_REGISTER_NODE(go2_calib::ImuCalibNode)
