#include "go2_calib/floor_leveler.hpp"

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

FloorLeveler::FloorLeveler(const PlaneFitConfig & floor, double min_depth)
: fitter_(floor), min_depth_(min_depth)
{
}

std::optional<LevelFrames> FloorLeveler::find(
  const Cloud & source, const Cloud & target, const Eigen::Isometry3d & guess) const
{
  const auto target_floor = fitter_.fitBelow(target, Eigen::Vector3d::UnitZ(), min_depth_);
  if (!target_floor) {
    return std::nullopt;
  }
  const Eigen::Vector3d source_up = guess.linear().transpose() * target_floor->normal;
  const auto source_floor = fitter_.fitBelow(source, source_up, min_depth_);
  if (!source_floor) {
    return std::nullopt;
  }

  LevelFrames frames;
  frames.level_from_target.linear() = levelRotation(target_floor->normal, 0.0);
  frames.level_from_source.linear() = levelRotation(source_floor->normal, 0.0);
  frames.level_from_source.translation() =
    Eigen::Vector3d(0.0, 0.0, source_floor->offset - target_floor->offset);
  frames.target_height = target_floor->offset;
  frames.source_height = source_floor->offset;
  return frames;
}

}  // namespace go2_calib
