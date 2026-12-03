#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "go2_calib/cloud_accumulator.hpp"
#include "go2_calib/cloud_preprocessor.hpp"
#include "go2_calib/compat.hpp"
#include "go2_calib/extrinsic_filter.hpp"
#include "go2_calib/extrinsic_publisher.hpp"
#include "go2_calib/pair_aligner.hpp"
#include "go2_calib/stationary_gate.hpp"

namespace go2_calib
{

/**
 * Calibrates one sensor against another by registering their point clouds.
 */
class CloudPairCalibNode : public rclcpp::Node
{
public:
  explicit CloudPairCalibNode(const rclcpp::NodeOptions & options);

private:
  void onSource(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onTarget(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onTimer();
  void publishLink(const Eigen::Isometry3d & link);
  Cloud::Ptr prepare(
    const sensor_msgs::msg::PointCloud2 & msg, const std::string & expected_frame,
    const CloudPreprocessor & preprocessor);

  std::string parent_frame_;
  std::string child_frame_;
  std::string tf_child_frame_;
  std::size_t source_scans_ = 10;
  std::size_t target_scans_ = 3;
  double min_inlier_ratio_ = 0.3;
  double max_rmse_ = 0.08;
  bool planar_ = false;

  std::unique_ptr<CloudPreprocessor> source_preprocessor_;
  std::unique_ptr<CloudPreprocessor> target_preprocessor_;
  std::unique_ptr<PairAligner> aligner_;
  std::unique_ptr<ExtrinsicFilter> filter_;
  std::unique_ptr<ExtrinsicPublisher> publisher_;
  std::unique_ptr<StationaryGate> gate_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  bool search_heading_ = true;
  std::optional<Eigen::Isometry3d> seed_;

  std::mutex mutex_;
  CloudAccumulator source_clouds_{10};
  CloudAccumulator target_clouds_{3};

  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr source_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr target_sub_;
};

}  // namespace go2_calib
