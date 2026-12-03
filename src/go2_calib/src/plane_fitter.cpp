#include "go2_calib/plane_fitter.hpp"

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

PlaneFitter::PlaneFitter(const PlaneFitConfig & config)
: config_(config)
{
}

std::optional<Plane> PlaneFitter::fit(
  const Cloud::ConstPtr & cloud, const Eigen::Vector3d & expected_up) const
{
  if (!cloud || cloud->size() < std::max<std::size_t>(config_.min_inliers, 3) ||
    expected_up.norm() < 1e-9)
  {
    return std::nullopt;
  }
  const Eigen::Vector3d up = expected_up.normalized();

  pcl::SACSegmentation<Point> segmentation;
  segmentation.setOptimizeCoefficients(true);
  segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  segmentation.setMethodType(pcl::SAC_RANSAC);
  segmentation.setAxis(up.cast<float>());
  segmentation.setEpsAngle(deg2rad(config_.max_tilt_deg));
  segmentation.setDistanceThreshold(config_.distance_threshold);
  segmentation.setMaxIterations(config_.max_iterations);
  segmentation.setInputCloud(cloud);

  pcl::PointIndices inliers;
  pcl::ModelCoefficients coefficients;
  segmentation.segment(inliers, coefficients);
  if (coefficients.values.size() != 4 || inliers.indices.size() < config_.min_inliers) {
    return std::nullopt;
  }

  Eigen::Vector3d normal(coefficients.values[0], coefficients.values[1], coefficients.values[2]);
  double offset = coefficients.values[3];
  const double length = normal.norm();
  if (!std::isfinite(length) || length < 1e-9 || !std::isfinite(offset)) {
    return std::nullopt;
  }
  normal /= length;
  offset /= length;
  if (normal.dot(up) < 0.0) {
    normal = -normal;
    offset = -offset;
  }
  if (rad2deg(std::acos(std::clamp(normal.dot(up), -1.0, 1.0))) > config_.max_tilt_deg) {
    return std::nullopt;
  }

  Plane plane;
  plane.normal = normal;
  plane.offset = offset;
  plane.inliers = inliers.indices.size();
  return plane;
}

std::optional<Plane> PlaneFitter::fitBelow(
  const Cloud & cloud, const Eigen::Vector3d & expected_up, double min_depth) const
{
  if (expected_up.norm() < 1e-9) {
    return std::nullopt;
  }
  const Eigen::Vector3f up = expected_up.normalized().cast<float>();
  const float limit = -static_cast<float>(min_depth);
  Cloud::Ptr below(new Cloud);
  for (const auto & p : cloud) {
    if (up.dot(p.getVector3fMap()) < limit) {
      below->push_back(p);
    }
  }
  below->width = static_cast<std::uint32_t>(below->size());
  below->height = 1;
  const auto plane = fit(below, expected_up);
  if (!plane || plane->offset <= 0.0) {
    return std::nullopt;
  }
  return plane;
}

}  // namespace go2_calib
