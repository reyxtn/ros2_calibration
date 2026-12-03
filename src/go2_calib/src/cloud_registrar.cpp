#include "go2_calib/cloud_registrar.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

namespace
{

using Engine = pcl::GeneralizedIterativeClosestPoint<Point, Point>;

constexpr std::size_t kMinPoints = 30;

std::unique_ptr<Engine> makeEngine(const RegistrationConfig & config)
{
  auto engine = std::make_unique<Engine>();
  engine->setMaximumIterations(config.max_iterations);
  engine->setTransformationEpsilon(1e-6);
  return engine;
}

Cloud::Ptr thin(const Cloud & cloud, double voxel_size)
{
  Cloud::Ptr out(new Cloud);
  if (voxel_size <= 0.0) {
    *out = cloud;
    return out;
  }
  Cloud::Ptr copy(new Cloud(cloud));
  pcl::VoxelGrid<Point> grid;
  const float leaf = static_cast<float>(voxel_size);
  grid.setLeafSize(leaf, leaf, leaf);
  grid.setInputCloud(copy);
  grid.filter(*out);
  return out;
}

void scoreAlignment(
  const Cloud & source, const pcl::KdTreeFLANN<Point> & target_tree,
  double inlier_distance, Registration & result)
{
  Cloud moved;
  pcl::transformPointCloud(source, moved, result.transform.matrix().cast<float>());

  const double max_sq = inlier_distance * inlier_distance;
  std::vector<int> index(1);
  std::vector<float> dist_sq(1);
  std::size_t inliers = 0;
  double error_sum = 0.0;
  for (const auto & p : moved) {
    if (target_tree.nearestKSearch(p, 1, index, dist_sq) == 1 && dist_sq[0] <= max_sq) {
      ++inliers;
      error_sum += dist_sq[0];
    }
  }
  result.inlier_ratio = moved.empty() ? 0.0 : static_cast<double>(inliers) / moved.size();
  result.rmse = inliers == 0 ? 0.0 : std::sqrt(error_sum / inliers);
}

Registration runStages(
  Engine & engine, const pcl::KdTreeFLANN<Point> & target_tree, const Cloud::ConstPtr & source,
  const Eigen::Isometry3d & initial, double inlier_distance, const std::vector<double> & distances)
{
  Registration result;
  result.transform = initial;
  Cloud aligned;
  for (double distance : distances) {
    engine.setMaxCorrespondenceDistance(distance);
    engine.align(aligned, result.transform.matrix().cast<float>());
    if (!engine.hasConverged()) {
      result.converged = false;
      return result;
    }
    Eigen::Isometry3d next;
    next.matrix() = engine.getFinalTransformation().cast<double>();
    if (!next.matrix().allFinite()) {
      result.converged = false;
      return result;
    }
    result.transform = orthonormalize(next);
    result.converged = true;
  }
  scoreAlignment(*source, target_tree, inlier_distance, result);
  return result;
}

}  // namespace

CloudRegistrar::CloudRegistrar(const RegistrationConfig & config)
: config_(config)
{
  if (config_.correspondence_distances.empty()) {
    config_.correspondence_distances.push_back(0.2);
  }
}

Registration CloudRegistrar::align(
  const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
  const Eigen::Isometry3d & initial) const
{
  if (!source || !target || source->size() < kMinPoints || target->size() < kMinPoints) {
    return Registration{};
  }
  const auto engine = makeEngine(config_);
  engine->setInputSource(source);
  engine->setInputTarget(target);
  pcl::KdTreeFLANN<Point> target_tree;
  target_tree.setInputCloud(target);
  return runStages(
    *engine, target_tree, source, initial, config_.inlier_distance,
    config_.correspondence_distances);
}

Registration CloudRegistrar::alignWithYawSearch(
  const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
  const Eigen::Isometry3d & initial, const Eigen::Vector3d & up) const
{
  if (!source || !target || source->size() < kMinPoints || target->size() < kMinPoints) {
    return Registration{};
  }
  const double step = std::abs(config_.yaw_search_step_deg);
  if (step < 1.0) {
    return align(source, target, initial);
  }

  const Cloud::Ptr coarse_source = thin(*source, config_.search_voxel_size);
  const Cloud::Ptr coarse_target = thin(*target, config_.search_voxel_size);
  if (coarse_source->size() < kMinPoints || coarse_target->size() < kMinPoints) {
    return align(source, target, initial);
  }
  const auto engine = makeEngine(config_);
  engine->setInputSource(coarse_source);
  engine->setInputTarget(coarse_target);
  pcl::KdTreeFLANN<Point> target_tree;
  target_tree.setInputCloud(coarse_target);

  const auto & all = config_.correspondence_distances;
  const std::vector<double> coarse(all.begin(), all.begin() + std::min<std::size_t>(2, all.size()));
  const double coarse_inlier = std::max(config_.inlier_distance, config_.search_voxel_size);
  const Eigen::Vector3d axis = up.norm() < 1e-9 ? Eigen::Vector3d::UnitZ() : up.normalized();

  Registration best;
  const int steps = static_cast<int>(std::floor(360.0 / step + 1e-9));
  for (int i = 0; i < steps; ++i) {
    Eigen::Isometry3d turn = Eigen::Isometry3d::Identity();
    turn.linear() = Eigen::AngleAxisd(deg2rad(i * step), axis).toRotationMatrix();
    const Eigen::Isometry3d start = turn * initial;
    const Registration candidate =
      runStages(*engine, target_tree, coarse_source, start, coarse_inlier, coarse);
    const double moved = (candidate.transform.translation() - start.translation()).norm();
    if (candidate.converged && moved <= config_.max_search_offset &&
      candidate.inlier_ratio > best.inlier_ratio)
    {
      best = candidate;
    }
  }
  if (!best.converged) {
    return best;
  }
  return align(source, target, best.transform);
}

Registration CloudRegistrar::evaluate(
  const Cloud::ConstPtr & source, const Cloud::ConstPtr & target,
  const Eigen::Isometry3d & transform) const
{
  Registration result;
  result.transform = transform;
  if (!source || !target || source->size() < kMinPoints || target->size() < kMinPoints) {
    return result;
  }
  pcl::KdTreeFLANN<Point> target_tree;
  target_tree.setInputCloud(target);
  scoreAlignment(*source, target_tree, config_.inlier_distance, result);
  result.converged = true;
  return result;
}

}  // namespace go2_calib
