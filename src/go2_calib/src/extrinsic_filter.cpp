#include "go2_calib/extrinsic_filter.hpp"

#include <algorithm>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

ExtrinsicFilter::ExtrinsicFilter(const FilterConfig & config, const Eigen::Isometry3d & prior)
: config_(config), prior_(prior), current_(prior)
{
  config_.alpha = std::clamp(config_.alpha, 0.0, 1.0);
  config_.init_samples = std::max<std::size_t>(config_.init_samples, 1);
}

bool ExtrinsicFilter::isJump(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b) const
{
  return rad2deg(rotationAngle(a.linear(), b.linear())) > config_.max_step_rotation_deg ||
         (a.translation() - b.translation()).norm() > config_.max_step_translation;
}

void ExtrinsicFilter::recordStep(const Eigen::Isometry3d & before, const Eigen::Isometry3d & after)
{
  last_step_rotation_ = rotationAngle(before.linear(), after.linear());
  last_step_translation_ = (before.translation() - after.translation()).norm();
}

FilterResult ExtrinsicFilter::update(const Eigen::Isometry3d & estimate)
{
  if (!estimate.matrix().allFinite()) {
    return FilterResult::kRejected;
  }

  if (!initialized_) {
    const bool far_from_prior =
      rad2deg(rotationAngle(prior_.linear(), estimate.linear())) > config_.max_init_rotation_deg ||
      (prior_.translation() - estimate.translation()).norm() > config_.max_init_translation;
    if (far_from_prior) {
      pending_.clear();
      return FilterResult::kRejected;
    }
    if (!pending_.empty() && isJump(pending_.back(), estimate)) {
      pending_.clear();
    }
    pending_.push_back(estimate);
    if (pending_.size() < config_.init_samples) {
      return FilterResult::kPending;
    }
    Eigen::Isometry3d mean = pending_.front();
    for (std::size_t k = 1; k < pending_.size(); ++k) {
      mean = blendIsometry(mean, pending_[k], 1.0 / static_cast<double>(k + 1));
    }
    recordStep(prior_, mean);
    current_ = mean;
    initialized_ = true;
    pending_.clear();
    rejected_in_row_ = 0;
    return FilterResult::kInitialized;
  }

  if (isJump(current_, estimate)) {
    ++rejected_in_row_;
    if (config_.reinit_after > 0 && rejected_in_row_ >= config_.reinit_after) {
      initialized_ = false;
      rejected_in_row_ = 0;
      pending_.assign(1, estimate);
    }
    return FilterResult::kRejected;
  }

  rejected_in_row_ = 0;
  const Eigen::Isometry3d next = blendIsometry(current_, estimate, config_.alpha);
  recordStep(current_, next);
  current_ = next;
  return FilterResult::kAccepted;
}

}  // namespace go2_calib
