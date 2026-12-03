#include "go2_calib/posture_gate.hpp"

#include <cmath>
#include <limits>

namespace go2_calib
{

PostureGate::PostureGate(
  rclcpp::Node & node, const std::string & topic, double min_height, double max_height,
  double timeout, bool required)
: clock_(node.get_clock()), min_height_(min_height), max_height_(max_height), timeout_(timeout),
  required_(required), height_(std::numeric_limits<double>::quiet_NaN()),
  stamp_(0, 0, clock_->get_clock_type())
{
  if (!required_) {
    return;
  }
  subscription_ = node.create_subscription<nav_msgs::msg::Odometry>(
    topic, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      const double z = msg->pose.pose.position.z;
      if (!std::isfinite(z)) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      height_ = z;
      stamp_ = clock_->now();
    });
}

bool PostureGate::isStanding() const
{
  if (!required_) {
    return true;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!std::isfinite(height_) || height_ < min_height_ || height_ > max_height_) {
    return false;
  }
  return (clock_->now() - stamp_).seconds() <= timeout_;
}

double PostureGate::height() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return height_;
}

}  // namespace go2_calib
