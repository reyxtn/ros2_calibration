#pragma once

#include <cstddef>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

namespace go2_calib
{

struct HandEyeConfig
{
  double straight_max_turn_deg = 4.0;
  double straight_min_distance = 0.25;
  double turn_min_deg = 8.0;
  std::size_t min_straight = 20;
  std::size_t min_turns = 20;
  std::size_t max_samples = 600;
};

struct PlanarLink
{
  double yaw = 0.0;
  double x = 0.0;
  double y = 0.0;
  double odom_scale = 1.0;
  double yaw_spread = 0.0;
  double rms = 0.0;
  std::size_t straight = 0;
  std::size_t turns = 0;
};

/**
 * Finds the heading and horizontal position of a sensor on the body by comparing how both move while walking.
 */
class PlanarHandEye
{
public:
  /**
   * Args:
   *   config.straight_max_turn_deg: a step that turns less than this counts as straight, in degrees.
   *   config.straight_min_distance: a straight step must travel at least this far, in meters.
   *   config.turn_min_deg: a step that turns more than this counts as a turn, in degrees.
   *   config.min_straight: straight steps needed before the heading is trusted.
   *   config.min_turns: turning steps needed before the position is trusted.
   *   config.max_samples: oldest steps are dropped beyond this count.
   */
  explicit PlanarHandEye(const HandEyeConfig & config);

  /**
   * Args:
   *   body_motion: odom step, the body at the start from the body at the end.
   * Returns:
   *   useful: true when the step is straight enough or turns enough to teach something.
   */
  bool wants(const Eigen::Isometry3d & body_motion) const;

  /**
   * Args:
   *   body_motion: odom step, the body at the start from the body at the end.
   *   sensor_motion: registered step, the sensor at the start from the sensor at the end.
   * Returns:
   *   kept: true when the step was stored.
   */
  bool add(const Eigen::Isometry3d & body_motion, const Eigen::Isometry3d & sensor_motion);

  /**
   * Returns:
   *   link: heading in radians, position in meters and the odom distance scale, once enough steps are in.
   */
  std::optional<PlanarLink> solve() const;

  std::size_t straightCount() const;
  std::size_t turnCount() const;

private:
  struct Step
  {
    Eigen::Isometry3d body;
    Eigen::Isometry3d sensor;
    bool straight;
  };

  std::optional<double> solveYaw(double & spread) const;

  HandEyeConfig config_;
  std::deque<Step> steps_;
};

}  // namespace go2_calib
