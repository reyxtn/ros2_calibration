#pragma once

#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "go2_calib/cloud_preprocessor.hpp"
#include "go2_calib/cloud_registrar.hpp"
#include "go2_calib/cloud_types.hpp"
#include "go2_calib/extrinsic_filter.hpp"

namespace go2_calib
{

geometry_msgs::msg::Transform toTransformMsg(const Eigen::Isometry3d & transform);
Eigen::Isometry3d fromTransformMsg(const geometry_msgs::msg::Transform & msg);
Eigen::Isometry3d fromPoseMsg(const geometry_msgs::msg::Pose & msg);

/**
 * Converts a PointCloud2 after checking that its layout is sane.
 *
 * Args:
 *   msg: incoming cloud with float x, y and z fields.
 * Returns:
 *   cloud: the points, or nullptr when the message is malformed.
 */
Cloud::Ptr toCloud(const sensor_msgs::msg::PointCloud2 & msg);

/**
 * Formats a transform for logs as position in meters and roll, pitch, yaw in degrees.
 */
std::string describe(const Eigen::Isometry3d & transform);

/**
 * Declares prior_x, prior_y, prior_z in meters and prior_roll_deg, prior_pitch_deg, prior_yaw_deg.
 *
 * Returns:
 *   prior: the parent from child starting guess.
 */
Eigen::Isometry3d declarePrior(rclcpp::Node & node);

/** Declares the filter.* parameters. */
FilterConfig declareFilterConfig(rclcpp::Node & node);

/** Declares <prefix>.min_range, <prefix>.max_range and <prefix>.voxel_size. */
PreprocessConfig declarePreprocessConfig(
  rclcpp::Node & node, const std::string & prefix, const PreprocessConfig & defaults);

/** Declares the registration.* parameters. */
RegistrationConfig declareRegistrationConfig(rclcpp::Node & node, const RegistrationConfig & defaults);

/**
 * Declares reliable_input. Reliable keeps large clouds whole in a busy process; best effort suits lossy links.
 *
 * Returns:
 *   qos: subscription QoS for clouds and images.
 */
rclcpp::QoS declareInputQoS(rclcpp::Node & node);

/** Declares output_dir and returns the result file for this node. */
std::string declareOutputPath(rclcpp::Node & node);

}  // namespace go2_calib
