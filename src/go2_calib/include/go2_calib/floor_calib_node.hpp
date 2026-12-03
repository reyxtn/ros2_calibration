#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "go2_calib/cloud_accumulator.hpp"
#include "go2_calib/cloud_preprocessor.hpp"
#include "go2_calib/extrinsic_filter.hpp"
#include "go2_calib/extrinsic_publisher.hpp"
#include "go2_calib/plane_fitter.hpp"
#include "go2_calib/stationary_gate.hpp"

namespace go2_calib
{

/**
 * Calibrates the roll, pitch and height of a LiDAR against base_link from the floor plane.
 * Heading and horizontal position come from the walking calibration when it runs, else from the prior.
 */
class FloorCalibNode : public rclcpp::Node
{
public:
  explicit FloorCalibNode(const rclcpp::NodeOptions & options);

private:
  void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onTimer();
  void onPlanar(geometry_msgs::msg::TransformStamped::ConstSharedPtr msg);
  Cloud::Ptr cropNearFloor(const Cloud & cloud, const Eigen::Isometry3d & base_from_sensor) const;

  std::string parent_frame_;
  std::string child_frame_;
  double base_height_ = 0.32;
  double floor_band_ = 0.2;
  std::size_t min_scans_ = 3;
  Eigen::Isometry3d prior_ = Eigen::Isometry3d::Identity();
  double prior_yaw_ = 0.0;
  std::mutex planar_mutex_;
  double planar_yaw_ = 0.0;
  Eigen::Vector2d planar_xy_ = Eigen::Vector2d::Zero();
  bool from_walking_ = false;

  std::unique_ptr<CloudPreprocessor> preprocessor_;
  std::unique_ptr<PlaneFitter> fitter_;
  std::unique_ptr<ExtrinsicFilter> filter_;
  std::unique_ptr<ExtrinsicPublisher> publisher_;
  std::unique_ptr<StationaryGate> gate_;

  std::mutex mutex_;
  CloudAccumulator accumulator_{3};

  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr planar_sub_;
};

}  // namespace go2_calib
