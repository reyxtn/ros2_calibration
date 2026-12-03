#include "go2_calib/ros_helpers.hpp"

#include <algorithm>
#include <cstdio>

#include <pcl_conversions/pcl_conversions.h>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

geometry_msgs::msg::Transform toTransformMsg(const Eigen::Isometry3d & transform)
{
  const Eigen::Quaterniond q = Eigen::Quaterniond(transform.linear()).normalized();
  geometry_msgs::msg::Transform msg;
  msg.translation.x = transform.translation().x();
  msg.translation.y = transform.translation().y();
  msg.translation.z = transform.translation().z();
  msg.rotation.x = q.x();
  msg.rotation.y = q.y();
  msg.rotation.z = q.z();
  msg.rotation.w = q.w();
  return msg;
}

Eigen::Isometry3d fromTransformMsg(const geometry_msgs::msg::Transform & msg)
{
  Eigen::Quaterniond q(msg.rotation.w, msg.rotation.x, msg.rotation.y, msg.rotation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = q.normalized().toRotationMatrix();
  transform.translation() = Eigen::Vector3d(msg.translation.x, msg.translation.y, msg.translation.z);
  return transform;
}

Eigen::Isometry3d fromPoseMsg(const geometry_msgs::msg::Pose & msg)
{
  geometry_msgs::msg::Transform transform;
  transform.translation.x = msg.position.x;
  transform.translation.y = msg.position.y;
  transform.translation.z = msg.position.z;
  transform.rotation = msg.orientation;
  return fromTransformMsg(transform);
}

Cloud::Ptr toCloud(const sensor_msgs::msg::PointCloud2 & msg)
{
  int xyz_found = 0;
  for (const auto & field : msg.fields) {
    const bool is_xyz = field.name == "x" || field.name == "y" || field.name == "z";
    if (is_xyz && field.datatype == sensor_msgs::msg::PointField::FLOAT32 && field.count == 1 &&
      field.offset + 4 <= msg.point_step)
    {
      ++xyz_found;
    }
  }
  const std::size_t width = msg.width;
  const std::size_t height = msg.height;
  const bool layout_ok = msg.point_step > 0 &&
    width * msg.point_step <= msg.row_step &&
    height * static_cast<std::size_t>(msg.row_step) <= msg.data.size();
  if (xyz_found != 3 || !layout_ok) {
    return nullptr;
  }
  Cloud::Ptr cloud(new Cloud);
  pcl::fromROSMsg(msg, *cloud);
  return cloud;
}

std::string describe(const Eigen::Isometry3d & transform)
{
  const Eigen::Vector3d t = transform.translation();
  const Eigen::Vector3d rpy = matrixToRpy(transform.linear());
  char text[160];
  std::snprintf(
    text, sizeof(text), "xyz %.3f %.3f %.3f m, rpy %.2f %.2f %.2f deg",
    t.x(), t.y(), t.z(), rad2deg(rpy.x()), rad2deg(rpy.y()), rad2deg(rpy.z()));
  return text;
}

Eigen::Isometry3d declarePrior(rclcpp::Node & node)
{
  const Eigen::Vector3d xyz(
    node.declare_parameter<double>("prior_x", 0.0),
    node.declare_parameter<double>("prior_y", 0.0),
    node.declare_parameter<double>("prior_z", 0.0));
  const Eigen::Vector3d rpy(
    deg2rad(node.declare_parameter<double>("prior_roll_deg", 0.0)),
    deg2rad(node.declare_parameter<double>("prior_pitch_deg", 0.0)),
    deg2rad(node.declare_parameter<double>("prior_yaw_deg", 0.0)));
  return makeIsometry(xyz, rpy);
}

FilterConfig declareFilterConfig(rclcpp::Node & node)
{
  FilterConfig c;
  c.alpha = node.declare_parameter<double>("filter.alpha", c.alpha);
  c.init_samples = static_cast<std::size_t>(std::max<int64_t>(
      1, node.declare_parameter<int64_t>("filter.init_samples", c.init_samples)));
  c.max_init_rotation_deg =
    node.declare_parameter<double>("filter.max_init_rotation_deg", c.max_init_rotation_deg);
  c.max_init_translation =
    node.declare_parameter<double>("filter.max_init_translation", c.max_init_translation);
  c.max_step_rotation_deg =
    node.declare_parameter<double>("filter.max_step_rotation_deg", c.max_step_rotation_deg);
  c.max_step_translation =
    node.declare_parameter<double>("filter.max_step_translation", c.max_step_translation);
  c.reinit_after = static_cast<std::size_t>(std::max<int64_t>(
      0, node.declare_parameter<int64_t>("filter.reinit_after", c.reinit_after)));
  return c;
}

PreprocessConfig declarePreprocessConfig(
  rclcpp::Node & node, const std::string & prefix, const PreprocessConfig & defaults)
{
  PreprocessConfig c;
  c.min_range = std::max(0.0, node.declare_parameter<double>(prefix + ".min_range", defaults.min_range));
  c.max_range = std::max(c.min_range, node.declare_parameter<double>(prefix + ".max_range", defaults.max_range));
  c.voxel_size = std::max(0.0, node.declare_parameter<double>(prefix + ".voxel_size", defaults.voxel_size));
  return c;
}

RegistrationConfig declareRegistrationConfig(rclcpp::Node & node, const RegistrationConfig & defaults)
{
  RegistrationConfig c;
  c.correspondence_distances = node.declare_parameter<std::vector<double>>(
    "registration.correspondence_distances", defaults.correspondence_distances);
  c.max_iterations = static_cast<int>(std::max<int64_t>(
      1, node.declare_parameter<int64_t>("registration.max_iterations", defaults.max_iterations)));
  c.inlier_distance = node.declare_parameter<double>("registration.inlier_distance", defaults.inlier_distance);
  c.yaw_search_step_deg =
    node.declare_parameter<double>("registration.yaw_search_step_deg", defaults.yaw_search_step_deg);
  c.search_voxel_size =
    node.declare_parameter<double>("registration.search_voxel_size", defaults.search_voxel_size);
  c.max_search_offset =
    node.declare_parameter<double>("registration.max_search_offset", defaults.max_search_offset);
  return c;
}

rclcpp::QoS declareInputQoS(rclcpp::Node & node)
{
  if (node.declare_parameter<bool>("reliable_input", true)) {
    return rclcpp::QoS(2).reliable();
  }
  return rclcpp::SensorDataQoS();
}

std::string declareOutputPath(rclcpp::Node & node)
{
  const std::string dir = node.declare_parameter<std::string>("output_dir", "~/.go2_calib");
  return dir + "/" + node.get_name() + ".yaml";
}

}  // namespace go2_calib
