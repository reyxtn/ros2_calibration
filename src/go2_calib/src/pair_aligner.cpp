#include "go2_calib/pair_aligner.hpp"

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

PairAligner::PairAligner(const PairAlignConfig & config)
: config_(config), registrar_(config.registration),
  leveler_(config.floor, config.floor_min_depth)
{
}

PairAlignment PairAligner::align(
  const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
  const Eigen::Isometry3d & guess, bool search) const
{
  if (!source || !target) {
    return PairAlignment{};
  }
  return config_.planar ?
         alignPlanar(source, target, guess, search) :
         alignFull(source, target, guess, search);
}

PairAlignment PairAligner::alignPlanar(
  const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
  const Eigen::Isometry3d & guess, bool search) const
{
  PairAlignment out;
  out.level = leveler_.find(*source, *target, guess);
  if (!out.level) {
    return out;
  }
  const Eigen::Isometry3d & lt = out.level->level_from_target;
  const Eigen::Isometry3d & ls = out.level->level_from_source;
  const Eigen::Isometry3d start = lt.inverse() * planarize(lt * guess * ls.inverse()) * ls;
  const Eigen::Vector3d up = lt.linear().transpose() * Eigen::Vector3d::UnitZ();

  const Registration free = search ?
    registrar_.alignWithYawSearch(source, target, start, up) :
    registrar_.align(source, target, start);
  if (!free.converged) {
    return out;
  }
  const Eigen::Isometry3d locked = lt.inverse() * planarize(lt * free.transform * ls.inverse()) * ls;
  out.registration = registrar_.evaluate(source, target, locked);
  return out;
}

PairAlignment PairAligner::alignFull(
  const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
  const Eigen::Isometry3d & guess, bool search) const
{
  PairAlignment out;
  if (!search) {
    out.registration = registrar_.align(source, target, guess);
    return out;
  }
  Eigen::Isometry3d start = guess;
  Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  if (config_.level_start) {
    out.level = leveler_.find(*source, *target, guess);
  }
  if (out.level) {
    const Eigen::Isometry3d & lt = out.level->level_from_target;
    const Eigen::Isometry3d & ls = out.level->level_from_source;
    start = lt.inverse() * planarize(lt * guess * ls.inverse()) * ls;
    up = lt.linear().transpose() * Eigen::Vector3d::UnitZ();
  }
  out.registration = registrar_.alignWithYawSearch(source, target, start, up);
  return out;
}

}  // namespace go2_calib
