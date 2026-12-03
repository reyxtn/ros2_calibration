#include "go2_calib/extrinsic_publisher.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>

#include "go2_calib/ros_helpers.hpp"

namespace go2_calib
{

ExtrinsicPublisher::ExtrinsicPublisher(
  rclcpp::Node & node, const std::string & parent_frame, const std::string & child_frame,
  bool publish_tf, const std::string & output_path)
: node_(node), parent_frame_(parent_frame), child_frame_(child_frame), writer_(output_path)
{
  if (publish_tf) {
    broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(&node);
  }
}

void ExtrinsicPublisher::sendTf(const Eigen::Isometry3d & parent_from_frame, const std::string & frame)
{
  if (!broadcaster_) {
    return;
  }
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = node_.now();
  msg.header.frame_id = parent_frame_;
  msg.child_frame_id = frame;
  msg.transform = toTransformMsg(parent_from_frame);
  broadcaster_->sendTransform(msg);
}

bool ExtrinsicPublisher::save(const Eigen::Isometry3d & parent_from_child, const std::string & note)
{
  return writer_.write(node_.get_name(), parent_frame_, child_frame_, parent_from_child, note);
}

}  // namespace go2_calib
