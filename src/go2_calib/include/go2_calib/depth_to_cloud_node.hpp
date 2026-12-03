#pragma once

#include <memory>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "go2_calib/depth_projector.hpp"

namespace go2_calib
{

/**
 * Turns depth images into point clouds for the registration node.
 */
class DepthToCloudNode : public rclcpp::Node
{
public:
  explicit DepthToCloudNode(const rclcpp::NodeOptions & options);

private:
  void onInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void onDepth(sensor_msgs::msg::Image::ConstSharedPtr msg);
  bool decodeDepth(const sensor_msgs::msg::Image & msg, std::vector<float> & depth) const;

  double depth_scale_ = 0.001;
  double min_period_ = 0.5;
  std::unique_ptr<DepthProjector> projector_;

  std::mutex mutex_;
  std::optional<CameraIntrinsics> intrinsics_;
  uint32_t info_width_ = 0;
  uint32_t info_height_ = 0;
  rclcpp::Time last_output_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

}  // namespace go2_calib
