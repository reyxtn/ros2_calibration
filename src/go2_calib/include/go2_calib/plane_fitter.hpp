#pragma once

#include <cstddef>
#include <optional>

#include <Eigen/Core>

#include "go2_calib/cloud_types.hpp"

namespace go2_calib
{

struct PlaneFitConfig
{
  double distance_threshold = 0.03;
  double max_tilt_deg = 20.0;
  int max_iterations = 300;
  std::size_t min_inliers = 200;
};

struct Plane
{
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  double offset = 0.0;
  std::size_t inliers = 0;
};

/**
 * Finds the largest flat surface facing a given direction, such as the floor.
 */
class PlaneFitter
{
public:
  /**
   * Args:
   *   config.distance_threshold: largest point distance that still counts as on the plane, in meters.
   *   config.max_tilt_deg: largest angle between the plane normal and the expected up, in degrees.
   *   config.max_iterations: RANSAC iterations.
   *   config.min_inliers: fewest points needed to accept a plane.
   */
  explicit PlaneFitter(const PlaneFitConfig & config);

  /**
   * Fits a plane with RANSAC.
   *
   * Args:
   *   cloud: points in the sensor frame, in meters.
   *   expected_up: rough up direction in the sensor frame.
   * Returns:
   *   plane: normal along expected_up and offset so normal * p + offset = 0, or nothing if no plane fits.
   */
  std::optional<Plane> fit(const Cloud::ConstPtr & cloud, const Eigen::Vector3d & expected_up) const;

  /**
   * Fits the floor using only points well below the sensor, so tables and ceilings are ignored.
   *
   * Args:
   *   cloud: points in the sensor frame, in meters.
   *   expected_up: rough up direction in the sensor frame.
   *   min_depth: points must lie at least this far below the sensor, in meters.
   * Returns:
   *   plane: as in fit, or nothing if no floor fits.
   */
  std::optional<Plane> fitBelow(
    const Cloud & cloud, const Eigen::Vector3d & expected_up, double min_depth) const;

private:
  PlaneFitConfig config_;
};

}  // namespace go2_calib
