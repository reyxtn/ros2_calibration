#pragma once

#include <mutex>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace go2_calib
{

/**
 * Tells from the odom body height whether the robot is standing, so nothing is learned while it lies down.
 */
class PostureGate
{
public:
  /**
   * Args:
   *   node: the node that owns the subscription.
   *   topic: odometry topic whose z is the body height above the floor.
   *   min_height: lowest standing body height, in meters.
   *   max_height: highest standing body height, in meters.
   *   timeout: odometry older than this counts as not standing, in seconds.
   *   required: when false, the gate is always open.
   */
  PostureGate(
    rclcpp::Node & node, const std::string & topic, double min_height, double max_height,
    double timeout, bool required);

  bool isStanding() const;

  /** Last body height in meters, NaN before the first message. */
  double height() const;

private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  double min_height_;
  double max_height_;
  double timeout_;
  bool required_;
  mutable std::mutex mutex_;
  double height_;
  rclcpp::Time stamp_;
};

}  // namespace go2_calib
