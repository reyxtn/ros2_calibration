#include "go2_calib/planar_hand_eye.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

namespace
{

double headingOf(const Eigen::Matrix3d & rotation)
{
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double median(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  const auto mid = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}

}  // namespace

PlanarHandEye::PlanarHandEye(const HandEyeConfig & config)
: config_(config)
{
  config_.min_straight = std::max<std::size_t>(config_.min_straight, 3);
  config_.min_turns = std::max<std::size_t>(config_.min_turns, 3);
  config_.max_samples = std::max(config_.max_samples, config_.min_straight + config_.min_turns);
}

bool PlanarHandEye::wants(const Eigen::Isometry3d & body_motion) const
{
  if (!body_motion.matrix().allFinite()) {
    return false;
  }
  const double turn = std::abs(rad2deg(headingOf(body_motion.linear())));
  const double distance = body_motion.translation().head<2>().norm();
  const bool straight = turn < config_.straight_max_turn_deg && distance > config_.straight_min_distance;
  return straight || turn > config_.turn_min_deg;
}

bool PlanarHandEye::add(const Eigen::Isometry3d & body_motion, const Eigen::Isometry3d & sensor_motion)
{
  if (!wants(body_motion) || !sensor_motion.matrix().allFinite()) {
    return false;
  }
  const double turn = std::abs(rad2deg(headingOf(body_motion.linear())));
  steps_.push_back(Step{body_motion, sensor_motion, turn < config_.straight_max_turn_deg});
  while (steps_.size() > config_.max_samples) {
    steps_.pop_front();
  }
  return true;
}

std::size_t PlanarHandEye::straightCount() const
{
  return static_cast<std::size_t>(std::count_if(
      steps_.begin(), steps_.end(), [](const Step & s) {return s.straight;}));
}

std::size_t PlanarHandEye::turnCount() const
{
  return steps_.size() - straightCount();
}

std::optional<double> PlanarHandEye::solveYaw(double & spread) const
{
  std::vector<double> yaws;
  double sum_sin = 0.0;
  double sum_cos = 0.0;
  for (const auto & step : steps_) {
    const Eigen::Vector2d body = step.body.translation().head<2>();
    const Eigen::Vector2d sensor = step.sensor.translation().head<2>();
    if (!step.straight || sensor.norm() < 0.5 * config_.straight_min_distance) {
      continue;
    }
    const double yaw = wrapAngle(std::atan2(body.y(), body.x()) - std::atan2(sensor.y(), sensor.x()));
    yaws.push_back(yaw);
    sum_sin += std::sin(yaw);
    sum_cos += std::cos(yaw);
  }
  if (yaws.size() < config_.min_straight) {
    return std::nullopt;
  }
  const double mean = std::atan2(sum_sin, sum_cos);
  std::vector<double> offsets;
  for (double yaw : yaws) {
    offsets.push_back(wrapAngle(yaw - mean));
  }
  const double center = median(offsets);
  std::vector<double> deviations;
  for (double offset : offsets) {
    deviations.push_back(std::abs(offset - center));
  }
  spread = 1.4826 * median(deviations);
  return wrapAngle(mean + center);
}

std::optional<PlanarLink> PlanarHandEye::solve() const
{
  PlanarLink link;
  const auto yaw = solveYaw(link.yaw_spread);
  link.straight = straightCount();
  link.turns = turnCount();
  if (!yaw || link.turns < config_.min_turns) {
    return std::nullopt;
  }
  link.yaw = *yaw;
  const Eigen::Matrix3d sensor_rotation = rpyToMatrix(0.0, 0.0, link.yaw);

  // Each step gives (R_body - I) t + s t_body = R_sensor t_sensor in x and y; t is the position, s the odom scale.
  const std::size_t n = steps_.size();
  Eigen::MatrixXd a(2 * n, 3);
  Eigen::VectorXd b(2 * n);
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Matrix3d m = steps_[i].body.linear() - Eigen::Matrix3d::Identity();
    const Eigen::Vector3d v = sensor_rotation * steps_[i].sensor.translation();
    for (int k = 0; k < 2; ++k) {
      a.row(2 * i + k) << m(k, 0), m(k, 1), steps_[i].body.translation()(k);
      b(2 * i + k) = v(k);
    }
  }

  std::vector<bool> keep(n, true);
  Eigen::Vector3d solution = Eigen::Vector3d::Zero();
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<int> rows;
    for (std::size_t i = 0; i < n; ++i) {
      if (keep[i]) {
        rows.push_back(static_cast<int>(2 * i));
        rows.push_back(static_cast<int>(2 * i + 1));
      }
    }
    if (rows.size() < 6) {
      return std::nullopt;
    }
    Eigen::MatrixXd a_kept(rows.size(), 3);
    Eigen::VectorXd b_kept(rows.size());
    for (std::size_t r = 0; r < rows.size(); ++r) {
      a_kept.row(r) = a.row(rows[r]);
      b_kept(r) = b(rows[r]);
    }
    solution = a_kept.colPivHouseholderQr().solve(b_kept);
    if (!solution.allFinite()) {
      return std::nullopt;
    }
    std::vector<double> residuals(n);
    for (std::size_t i = 0; i < n; ++i) {
      residuals[i] = (a.middleRows(2 * i, 2) * solution - b.segment(2 * i, 2)).norm();
    }
    const double limit = std::max(3.0 * median(residuals), 0.02);
    double sum = 0.0;
    std::size_t count = 0;
    for (std::size_t i = 0; i < n; ++i) {
      keep[i] = residuals[i] < limit;
      if (keep[i]) {
        sum += residuals[i] * residuals[i];
        ++count;
      }
    }
    link.rms = count > 0 ? std::sqrt(sum / static_cast<double>(count)) : 0.0;
  }

  link.x = solution.x();
  link.y = solution.y();
  link.odom_scale = solution.z();
  if (link.odom_scale < 0.5 || link.odom_scale > 2.0) {
    return std::nullopt;
  }
  return link;
}

}  // namespace go2_calib
