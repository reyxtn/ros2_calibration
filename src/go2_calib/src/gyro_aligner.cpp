#include "go2_calib/gyro_aligner.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>

namespace go2_calib
{

GyroAligner::GyroAligner(const GyroAlignConfig & config)
: config_(config)
{
  config_.min_samples = std::max<std::size_t>(config_.min_samples, 10);
}

bool GyroAligner::add(const Eigen::Vector3d & body_rate, const Eigen::Vector3d & imu_rate)
{
  if (!body_rate.allFinite() || !imu_rate.allFinite() || body_rate.norm() < config_.min_rate) {
    return false;
  }
  ++count_;
  sum_body_ += body_rate;
  sum_imu_ += imu_rate;
  sum_body_imu_ += body_rate * imu_rate.transpose();
  sum_body_body_ += body_rate * body_rate.transpose();
  sum_imu_sq_ += imu_rate.squaredNorm();
  return true;
}

std::optional<GyroAlignment> GyroAligner::solve() const
{
  if (count_ < config_.min_samples) {
    return std::nullopt;
  }
  // Removing the means cancels a constant gyro bias.
  const double n = static_cast<double>(count_);
  const Eigen::Vector3d mean_body = sum_body_ / n;
  const Eigen::Vector3d mean_imu = sum_imu_ / n;
  const Eigen::Matrix3d cross = sum_body_imu_ - n * mean_body * mean_imu.transpose();
  const Eigen::Matrix3d body_cov = sum_body_body_ - n * mean_body * mean_body.transpose();

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spread(body_cov / n);
  const double second_axis = std::sqrt(std::max(0.0, spread.eigenvalues()(1)));
  if (second_axis < config_.min_second_axis_rate) {
    return std::nullopt;
  }

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(cross, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d d = Eigen::Matrix3d::Identity();
  d(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
  const Eigen::Matrix3d imu_from_base = svd.matrixV() * d * svd.matrixU().transpose();
  if (!imu_from_base.allFinite()) {
    return std::nullopt;
  }

  const double imu_sq = sum_imu_sq_ - n * mean_imu.squaredNorm();
  const double error_sq = imu_sq + body_cov.trace() - 2.0 * (imu_from_base * cross).trace();
  GyroAlignment out;
  out.base_from_imu = imu_from_base.transpose();
  out.residual = std::sqrt(std::max(0.0, error_sq) / n);
  out.rate_rms = std::sqrt(std::max(0.0, body_cov.trace()) / n);
  out.second_axis_rate = second_axis;
  out.samples = count_;
  return out;
}

}  // namespace go2_calib
