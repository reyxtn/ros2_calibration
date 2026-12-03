#pragma once

#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "go2_calib/cloud_preprocessor.hpp"
#include "go2_calib/cloud_registrar.hpp"
#include "go2_calib/planar_hand_eye.hpp"

namespace go2_calib
{

/**
 * Calibrates the heading and horizontal position of a LiDAR on the body from walking, using odometry.
 */
class MotionCalibNode : public rclcpp::Node
{
public:
  explicit MotionCalibNode(const rclcpp::NodeOptions & options);

private:
  struct Scan
  {
    rclcpp::Time time;
    Cloud::Ptr cloud;
  };

  void onOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onTimer();
  std::optional<Eigen::Isometry3d> bodyAt(const rclcpp::Time & time) const;
  Eigen::Isometry3d currentLink() const;
  void report();

  std::string parent_frame_;
  std::string child_frame_;
  double pair_interval_ = 0.5;
  double max_odom_gap_ = 0.05;
  double min_inlier_ratio_ = 0.5;
  Eigen::Isometry3d prior_ = Eigen::Isometry3d::Identity();

  std::unique_ptr<CloudPreprocessor> preprocessor_;
  std::unique_ptr<CloudRegistrar> registrar_;
  std::unique_ptr<PlanarHandEye> hand_eye_;
  std::optional<PlanarLink> estimate_;
  std::optional<Scan> anchor_;
  std::size_t accepted_steps_ = 0;
  std::size_t reported_steps_ = 0;
  std::size_t failed_registrations_ = 0;

  mutable std::mutex mutex_;
  std::deque<std::pair<rclcpp::Time, Eigen::Isometry3d>> odom_;
  std::optional<Scan> latest_;

  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr link_pub_;
};

}  // namespace go2_calib
