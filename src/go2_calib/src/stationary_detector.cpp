#include "go2_calib/stationary_detector.hpp"

#include <algorithm>
#include <cmath>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

namespace
{

double unitScale(double raw_norm)
{
  if (raw_norm > 0.5 && raw_norm < 1.5) {
    return kGravity;
  }
  if (raw_norm > 0.5 * kGravity && raw_norm < 1.5 * kGravity) {
    return 1.0;
  }
  return 0.0;
}

}  // namespace

StationaryDetector::StationaryDetector(const StationaryConfig & config)
: config_(config)
{
  config_.window_size = std::max<std::size_t>(config_.window_size, 2);
  gyro_.reserve(config_.window_size);
  accel_.reserve(config_.window_size);
}

bool StationaryDetector::addSample(const Eigen::Vector3d & gyro, const Eigen::Vector3d & accel)
{
  if (!gyro.allFinite() || !accel.allFinite()) {
    return false;
  }
  gyro_.push_back(gyro);
  accel_.push_back(accel);
  if (gyro_.size() < config_.window_size) {
    return false;
  }
  evaluateWindow();
  gyro_.clear();
  accel_.clear();
  return true;
}

void StationaryDetector::evaluateWindow()
{
  const double n = static_cast<double>(accel_.size());

  Eigen::Vector3d raw_mean = Eigen::Vector3d::Zero();
  double gyro_norm_sum = 0.0;
  for (std::size_t i = 0; i < accel_.size(); ++i) {
    raw_mean += accel_[i];
    gyro_norm_sum += gyro_[i].norm();
  }
  raw_mean /= n;

  accel_scale_ = unitScale(raw_mean.norm());
  if (accel_scale_ == 0.0) {
    stationary_ = false;
    mean_accel_.setZero();
    return;
  }
  mean_accel_ = raw_mean * accel_scale_;

  double spread_sum = 0.0;
  for (const auto & a : accel_) {
    spread_sum += (a * accel_scale_ - mean_accel_).squaredNorm();
  }
  const double accel_std = std::sqrt(spread_sum / n);
  const double gyro_mean = gyro_norm_sum / n;

  stationary_ = gyro_mean < config_.gyro_max &&
    std::abs(mean_accel_.norm() - kGravity) < config_.accel_norm_tol &&
    accel_std < config_.accel_std_max;
}

}  // namespace go2_calib
