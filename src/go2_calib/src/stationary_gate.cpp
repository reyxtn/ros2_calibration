#include "go2_calib/stationary_gate.hpp"

namespace go2_calib
{

StationaryGate::StationaryGate(
  rclcpp::Node & node, const std::string & topic, double timeout, bool required)
: clock_(node.get_clock()), timeout_(timeout), required_(required), stamp_(0, 0, clock_->get_clock_type())
{
  if (!required_) {
    return;
  }
  subscription_ = node.create_subscription<std_msgs::msg::Bool>(
    topic, rclcpp::QoS(10),
    [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      stationary_ = msg->data;
      stamp_ = clock_->now();
    });
}

bool StationaryGate::isStationary() const
{
  if (!required_) {
    return true;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!stationary_) {
    return false;
  }
  return (clock_->now() - stamp_).seconds() <= timeout_;
}

}  // namespace go2_calib
