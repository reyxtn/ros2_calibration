#pragma once

#include <cstddef>
#include <optional>

#include <Eigen/Geometry>

namespace go2_calib
{

struct GyroAlignConfig
{
  double min_rate = 0.1;
  double min_second_axis_rate = 0.05;
  std::size_t min_samples = 1000;
};

struct GyroAlignment
{
  Eigen::Matrix3d base_from_imu = Eigen::Matrix3d::Identity();
  double residual = 0.0;
  double rate_rms = 0.0;
  double second_axis_rate = 0.0;
  std::size_t samples = 0;
};

/**
 * Finds the IMU rotation on the body by matching gyro rates to the body turn rates from odometry.
 */
class GyroAligner
{
public:
  /**
   * Args:
   *   config.min_rate: pairs where the body turns slower than this are skipped, in rad/s.
   *   config.min_second_axis_rate: turning about a second axis must reach this RMS, in rad/s.
   *   config.min_samples: pairs needed before solving.
   */
  explicit GyroAligner(const GyroAlignConfig & config);

  /**
   * Args:
   *   body_rate: body turn rate in the base frame, in rad/s.
   *   imu_rate: gyro rate at the same time in the IMU frame, in rad/s.
   * Returns:
   *   kept: true when the pair was used.
   */
  bool add(const Eigen::Vector3d & body_rate, const Eigen::Vector3d & imu_rate);

  /**
   * Returns:
   *   alignment: the rotation and its RMS rate error in rad/s, once the body turned enough about two axes.
   */
  std::optional<GyroAlignment> solve() const;

  std::size_t samples() const { return count_; }

private:
  GyroAlignConfig config_;
  std::size_t count_ = 0;
  Eigen::Vector3d sum_body_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d sum_imu_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d sum_body_imu_ = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d sum_body_body_ = Eigen::Matrix3d::Zero();
  double sum_imu_sq_ = 0.0;
};

}  // namespace go2_calib
