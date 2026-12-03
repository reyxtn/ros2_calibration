#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "go2_calib/cloud_registrar.hpp"
#include "go2_calib/cloud_types.hpp"
#include "go2_calib/floor_leveler.hpp"

namespace go2_calib
{

struct PairAlignConfig
{
  RegistrationConfig registration;
  PlaneFitConfig floor;
  double floor_min_depth = 0.1;
  bool level_start = true;
  bool planar = false;
};

struct PairAlignment
{
  Registration registration;
  std::optional<LevelFrames> level;
};

/**
 * Finds the transform between two sensors from their clouds, using the floor where it helps.
 */
class PairAligner
{
public:
  /**
   * Args:
   *   config.registration: registration settings.
   *   config.floor: settings for the floor plane fit.
   *   config.floor_min_depth: floor points must lie at least this far below each sensor, in meters.
   *   config.level_start: level the start of the heading search with the floors.
   *   config.planar: take roll, pitch and height from the floors and only x, y and yaw from registration.
   */
  explicit PairAligner(const PairAlignConfig & config);

  /**
   * Args:
   *   source: cloud in the source frame.
   *   target: cloud in the target frame, whose z axis points roughly up.
   *   guess: current target from source estimate.
   *   search: when true, try several headings instead of trusting the guess.
   * Returns:
   *   alignment: the target from source registration, and the floor frames when found.
   */
  PairAlignment align(
    const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
    const Eigen::Isometry3d & guess, bool search) const;

private:
  PairAlignment alignPlanar(
    const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
    const Eigen::Isometry3d & guess, bool search) const;
  PairAlignment alignFull(
    const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
    const Eigen::Isometry3d & guess, bool search) const;

  PairAlignConfig config_;
  CloudRegistrar registrar_;
  FloorLeveler leveler_;
};

}  // namespace go2_calib
