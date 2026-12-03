#pragma once

#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>

#include "go2_calib/extrinsic_filter.hpp"
#include "go2_calib/extrinsic_publisher.hpp"
#include "go2_calib/gyro_aligner.hpp"
#include "go2_calib/posture_gate.hpp"
#include "go2_calib/stationary_detector.hpp"

namespace go2_calib
{

/**
 * Calibrates the IMU rotation against base_link from gyro and odometry turn rates while walking.
 * It also tells the other nodes when the robot stands still, and republishes the gyro in the base frame.
 */
class ImuCalibNode : public rclcpp::Node
{
public:
  explicit ImuCalibNode(const rclcpp::NodeOptions & options);

private:
  void onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void onOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void updateCalibration();
  void publishCorrected(const sensor_msgs::msg::Imu & msg);

  std::string parent_frame_;
  std::string child_frame_;
  Eigen::Vector3d imu_position_ = Eigen::Vector3d::Zero();
  std::size_t update_every_ = 150;

  std::unique_ptr<StationaryDetector> detector_;
  std::unique_ptr<PostureGate> posture_;
  std::unique_ptr<GyroAligner> aligner_;
  std::unique_ptr<ExtrinsicFilter> filter_;
  std::unique_ptr<ExtrinsicPublisher> publisher_;
  Eigen::Matrix3d base_from_imu_ = Eigen::Matrix3d::Identity();

  Eigen::Vector3d gyro_sum_ = Eigen::Vector3d::Zero();
  std::size_t gyro_count_ = 0;
  std::size_t pairs_since_update_ = 0;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stationary_pub_;
};

}  // namespace go2_calib
