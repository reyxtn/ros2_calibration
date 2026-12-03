#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace go2_calib
{

struct StationaryConfig
{
  std::size_t window_size = 250;
  double gyro_max = 0.05;
  double accel_norm_tol = 0.5;
  double accel_std_max = 0.3;
};

/**
 * Decides from IMU windows whether the robot is standing still.
 */
class StationaryDetector
{
public:
  /**
   * Args:
   *   config.window_size: samples per window.
   *   config.gyro_max: highest mean gyro norm that still counts as still, in rad/s.
   *   config.accel_norm_tol: allowed gap between the mean accel norm and gravity, in m/s^2.
   *   config.accel_std_max: highest accel spread that still counts as still, in m/s^2.
   */
  explicit StationaryDetector(const StationaryConfig & config);

  /**
   * Adds one sample and judges the window once it is full.
   *
   * Args:
   *   gyro: angular velocity in rad/s.
   *   accel: linear acceleration in m/s^2 or in g.
   * Returns:
   *   done: true when this sample completed a window.
   */
  bool addSample(const Eigen::Vector3d & gyro, const Eigen::Vector3d & accel);

  bool isStationary() const { return stationary_; }

  /** Mean acceleration of the last window, in m/s^2. */
  const Eigen::Vector3d & meanAccel() const { return mean_accel_; }

  /** Factor that turned raw accel into m/s^2 in the last window, or 0 if unknown. */
  double accelScale() const { return accel_scale_; }

private:
  void evaluateWindow();

  StationaryConfig config_;
  std::vector<Eigen::Vector3d> gyro_;
  std::vector<Eigen::Vector3d> accel_;
  bool stationary_ = false;
  Eigen::Vector3d mean_accel_ = Eigen::Vector3d::Zero();
  double accel_scale_ = 0.0;
};

}  // namespace go2_calib
