#pragma once

#include <vector>

#include <Eigen/Geometry>

#include "go2_calib/cloud_types.hpp"

namespace go2_calib
{

struct RegistrationConfig
{
  std::vector<double> correspondence_distances{1.0, 0.5, 0.2, 0.1};
  int max_iterations = 40;
  double inlier_distance = 0.1;
  double yaw_search_step_deg = 30.0;
  double search_voxel_size = 0.2;
  double max_search_offset = 0.5;
};

struct Registration
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  bool converged = false;
  double inlier_ratio = 0.0;
  double rmse = 0.0;
};

/**
 * Aligns a source cloud onto a target cloud with Generalized ICP.
 */
class CloudRegistrar
{
public:
  /**
   * Args:
   *   config.correspondence_distances: match distance per stage, coarse to fine, in meters.
   *   config.max_iterations: GICP iterations per stage.
   *   config.inlier_distance: a source point within this distance of the target counts as matched, in meters.
   *   config.yaw_search_step_deg: yaw step for the search over start headings, in degrees.
   *   config.search_voxel_size: voxel size of the thinned clouds used by the search, in meters.
   *   config.max_search_offset: search results that move the sensor farther than this are dropped, in meters.
   */
  explicit CloudRegistrar(const RegistrationConfig & config);

  /**
   * Refines a start guess.
   *
   * Args:
   *   source: cloud in the source sensor frame.
   *   target: cloud in the target sensor frame.
   *   initial: start guess of the target from source transform.
   * Returns:
   *   result: target from source transform, the matched share of source points, and their RMS error in meters.
   */
  Registration align(
    const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
    const Eigen::Isometry3d & initial) const;

  /**
   * Runs align from several start headings around the up axis and keeps the best match.
   *
   * Args:
   *   source: cloud in the source sensor frame.
   *   target: cloud in the target sensor frame.
   *   initial: start guess of the target from source transform.
   *   up: up direction in the target frame, the axis the headings turn around.
   * Returns:
   *   result: the best alignment found.
   */
  Registration alignWithYawSearch(
    const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
    const Eigen::Isometry3d & initial, const Eigen::Vector3d & up) const;

  /**
   * Scores a given transform without changing it.
   *
   * Args:
   *   source: cloud in the source sensor frame.
   *   target: cloud in the target sensor frame.
   *   transform: target from source transform to score.
   * Returns:
   *   result: the same transform with its matched share and RMS error.
   */
  Registration evaluate(
    const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
    const Eigen::Isometry3d & transform) const;

private:
  RegistrationConfig config_;
};

}  // namespace go2_calib
