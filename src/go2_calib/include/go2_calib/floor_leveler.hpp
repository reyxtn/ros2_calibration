#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "go2_calib/cloud_types.hpp"
#include "go2_calib/plane_fitter.hpp"

namespace go2_calib
{

struct LevelFrames
{
  Eigen::Isometry3d level_from_target = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d level_from_source = Eigen::Isometry3d::Identity();
  double target_height = 0.0;
  double source_height = 0.0;
};

/**
 * Uses the floor seen by two sensors to fix their relative roll, pitch and height.
 */
class FloorLeveler
{
public:
  /**
   * Args:
   *   floor: settings for the floor plane fit.
   *   min_depth: floor points must lie at least this far below each sensor, in meters.
   */
  FloorLeveler(const PlaneFitConfig & floor, double min_depth);

  /**
   * Finds a frame with z up, centered on the target sensor, and places both sensors in it.
   *
   * Args:
   *   source: cloud in the source frame.
   *   target: cloud in the target frame, whose z axis points roughly up.
   *   guess: rough target from source transform, used to find the source up direction.
   * Returns:
   *   frames: level from target and level from source transforms, or nothing if a floor is missing.
   *   The source yaw and horizontal position in the frame are left at zero.
   */
  std::optional<LevelFrames> find(
    const Cloud & source, const Cloud & target, const Eigen::Isometry3d & guess) const;

private:
  PlaneFitter fitter_;
  double min_depth_;
};

}  // namespace go2_calib
