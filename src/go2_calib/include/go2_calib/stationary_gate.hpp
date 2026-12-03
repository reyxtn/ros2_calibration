#pragma once

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

namespace go2_calib
{

/**
 * Listens to the stationary flag from the IMU node, so other nodes only learn while the robot stands still.
 */
class StationaryGate
{
public:
  /**
   * Args:
   *   node: the node that owns the subscription.
   *   topic: topic with the stationary flag.
   *   timeout: a flag older than this counts as not still, in seconds.
   *   required: when false, the gate is always open.
   */
  StationaryGate(rclcpp::Node & node, const std::string & topic, double timeout, bool required);

  bool isStationary() const;

private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription_;
  double timeout_;
  bool required_;
  mutable std::mutex mutex_;
  bool stationary_ = false;
  rclcpp::Time stamp_;
};

}  // namespace go2_calib
