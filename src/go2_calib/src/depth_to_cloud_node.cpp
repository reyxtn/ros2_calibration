#include "go2_calib/depth_to_cloud_node.hpp"

#include <cmath>
#include <cstring>

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp_components/register_node_macro.hpp>

#include "go2_calib/ros_helpers.hpp"

namespace go2_calib
{

namespace
{

bool hostIsBigEndian()
{
  const uint16_t probe = 1;
  uint8_t first = 0;
  std::memcpy(&first, &probe, 1);
  return first == 0;
}

}  // namespace

DepthToCloudNode::DepthToCloudNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("depth_to_cloud", options), last_output_(0, 0, get_clock()->get_clock_type())
{
  const auto depth_topic = declare_parameter<std::string>("depth_topic", "/camera/depth/image_rect_raw");
  const auto info_topic = declare_parameter<std::string>("info_topic", "/camera/depth/camera_info");
  const auto output_topic = declare_parameter<std::string>("output_topic", "/go2_calib/depth_points");
  depth_scale_ = declare_parameter<double>("depth_scale", depth_scale_);
  const double max_rate = declare_parameter<double>("max_rate_hz", 2.0);
  min_period_ = max_rate > 0.0 ? 1.0 / max_rate : 0.0;

  DepthProjectorConfig config;
  config.min_depth = declare_parameter<double>("min_depth", config.min_depth);
  config.max_depth = declare_parameter<double>("max_depth", config.max_depth);
  config.stride = static_cast<int>(declare_parameter<int64_t>("stride", config.stride));
  projector_ = std::make_unique<DepthProjector>(config);

  const rclcpp::QoS input_qos = declareInputQoS(*this);
  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::QoS(2).reliable());
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    info_topic, input_qos,
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {onInfo(msg);});
  depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
    depth_topic, input_qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onDepth(msg);});
}

void DepthToCloudNode::onInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  CameraIntrinsics k;
  k.fx = msg->k[0];
  k.fy = msg->k[4];
  k.cx = msg->k[2];
  k.cy = msg->k[5];
  const bool valid = k.fx > 0.0 && k.fy > 0.0 && std::isfinite(k.fx) && std::isfinite(k.fy) &&
    std::isfinite(k.cx) && std::isfinite(k.cy) && msg->width > 0 && msg->height > 0;
  if (!valid) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Ignoring invalid camera_info");
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  intrinsics_ = k;
  info_width_ = msg->width;
  info_height_ = msg->height;
}

bool DepthToCloudNode::decodeDepth(const sensor_msgs::msg::Image & msg, std::vector<float> & depth) const
{
  const bool is_u16 = msg.encoding == "16UC1" || msg.encoding == "mono16";
  const bool is_f32 = msg.encoding == "32FC1";
  if (!is_u16 && !is_f32) {
    return false;
  }
  if (static_cast<bool>(msg.is_bigendian) != hostIsBigEndian()) {
    return false;
  }
  const std::size_t bytes = is_u16 ? 2 : 4;
  const std::size_t width = msg.width;
  const std::size_t height = msg.height;
  if (width == 0 || height == 0 || msg.step < width * bytes ||
    msg.data.size() < static_cast<std::size_t>(msg.step) * height)
  {
    return false;
  }

  depth.resize(width * height);
  for (std::size_t v = 0; v < height; ++v) {
    const uint8_t * row = msg.data.data() + v * msg.step;
    for (std::size_t u = 0; u < width; ++u) {
      if (is_u16) {
        uint16_t raw = 0;
        std::memcpy(&raw, row + u * 2, 2);
        depth[v * width + u] = static_cast<float>(raw * depth_scale_);
      } else {
        float meters = 0.0f;
        std::memcpy(&meters, row + u * 4, 4);
        depth[v * width + u] = meters;
      }
    }
  }
  return true;
}

void DepthToCloudNode::onDepth(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  const rclcpp::Time now = this->now();
  CameraIntrinsics k;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!intrinsics_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for camera_info");
      return;
    }
    if (msg->width != info_width_ || msg->height != info_height_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "Depth image is %ux%u but camera_info says %ux%u",
        msg->width, msg->height, info_width_, info_height_);
      return;
    }
    if (last_output_.nanoseconds() > 0 && (now - last_output_).seconds() < min_period_ &&
      (now - last_output_).seconds() >= 0.0)
    {
      return;
    }
    last_output_ = now;
    k = *intrinsics_;
  }

  std::vector<float> depth;
  if (!decodeDepth(*msg, depth)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Unsupported or malformed depth image, encoding %s",
      msg->encoding.c_str());
    return;
  }
  const Cloud::Ptr cloud = projector_->project(
    depth, static_cast<int>(msg->width), static_cast<int>(msg->height), k);

  sensor_msgs::msg::PointCloud2 out;
  pcl::toROSMsg(*cloud, out);
  out.header = msg->header;
  cloud_pub_->publish(out);
}

}  // namespace go2_calib

RCLCPP_COMPONENTS_REGISTER_NODE(go2_calib::DepthToCloudNode)
