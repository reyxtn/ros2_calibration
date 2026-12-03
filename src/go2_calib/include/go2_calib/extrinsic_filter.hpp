#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Geometry>

namespace go2_calib
{

struct FilterConfig
{
  double alpha = 0.2;
  std::size_t init_samples = 3;
  double max_init_rotation_deg = 45.0;
  double max_init_translation = 0.5;
  double max_step_rotation_deg = 2.0;
  double max_step_translation = 0.05;
  std::size_t reinit_after = 10;
};

enum class FilterResult { kPending, kInitialized, kAccepted, kRejected };

/**
 * Smooths a stream of extrinsic estimates and throws away the ones that jump too far.
 */
class ExtrinsicFilter
{
public:
  /**
   * Args:
   *   config.alpha: weight of each new estimate once initialized, from 0 to 1.
   *   config.init_samples: agreeing estimates needed before the first value is set.
   *   config.max_init_rotation_deg: largest distance from the prior at start, in degrees.
   *   config.max_init_translation: largest distance from the prior at start, in meters.
   *   config.max_step_rotation_deg: largest jump between estimates, in degrees.
   *   config.max_step_translation: largest jump between estimates, in meters.
   *   config.reinit_after: rejections in a row before starting over, 0 never starts over.
   *   prior: the starting guess, used until the first value is set.
   */
  ExtrinsicFilter(const FilterConfig & config, const Eigen::Isometry3d & prior);

  /**
   * Args:
   *   estimate: a new parent from child transform.
   * Returns:
   *   result: whether the estimate was kept, used to initialize, or dropped.
   */
  FilterResult update(const Eigen::Isometry3d & estimate);

  const Eigen::Isometry3d & current() const { return current_; }
  bool initialized() const { return initialized_; }

  /** Rotation change of the last kept update, in radians. */
  double lastStepRotation() const { return last_step_rotation_; }

  /** Translation change of the last kept update, in meters. */
  double lastStepTranslation() const { return last_step_translation_; }

private:
  bool isJump(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b) const;
  void recordStep(const Eigen::Isometry3d & before, const Eigen::Isometry3d & after);

  FilterConfig config_;
  Eigen::Isometry3d prior_;
  Eigen::Isometry3d current_;
  bool initialized_ = false;
  std::vector<Eigen::Isometry3d> pending_;
  std::size_t rejected_in_row_ = 0;
  double last_step_rotation_ = 0.0;
  double last_step_translation_ = 0.0;
};

}  // namespace go2_calib
