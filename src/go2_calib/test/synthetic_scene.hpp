#pragma once

#include <random>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>

#include "go2_calib/cloud_types.hpp"

namespace go2_calib_test
{

/**
 * Builds a box-shaped room with a floor, walls and a few boxes, with z up.
 *
 * Args:
 *   spacing: distance between sample points, in meters.
 *   noise: standard deviation of point noise, in meters.
 *   seed: random seed.
 * Returns:
 *   cloud: the room in its own frame.
 */
inline go2_calib::Cloud::Ptr makeRoom(double spacing, double noise, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<float> jitter(0.0f, static_cast<float>(noise));
  go2_calib::Cloud::Ptr cloud(new go2_calib::Cloud);
  auto add = [&](double x, double y, double z) {
      cloud->push_back(go2_calib::Point(
        static_cast<float>(x) + jitter(rng), static_cast<float>(y) + jitter(rng),
        static_cast<float>(z) + jitter(rng)));
    };
  const double floor_z = -0.5;
  for (double x = -4.0; x <= 6.0; x += spacing) {
    for (double y = -3.0; y <= 3.0; y += spacing) {
      add(x, y, floor_z);
    }
  }
  for (double z = floor_z; z <= 2.0; z += spacing) {
    for (double y = -3.0; y <= 3.0; y += spacing) {
      add(6.0, y, z);
      add(-4.0, y, z);
    }
    for (double x = -4.0; x <= 6.0; x += spacing) {
      add(x, 3.0, z);
      add(x, -3.0, z);
    }
  }
  auto box = [&](double cx, double cy, double sx, double sy, double h) {
      for (double z = floor_z; z <= floor_z + h; z += spacing) {
        for (double x = cx - sx; x <= cx + sx; x += spacing) {
          add(x, cy - sy, z);
          add(x, cy + sy, z);
        }
        for (double y = cy - sy; y <= cy + sy; y += spacing) {
          add(cx - sx, y, z);
          add(cx + sx, y, z);
        }
      }
    };
  box(2.0, 1.2, 0.4, 0.3, 0.8);
  box(-1.5, -1.8, 0.5, 0.5, 1.2);
  box(3.5, -1.0, 0.3, 0.6, 0.5);
  cloud->width = static_cast<std::uint32_t>(cloud->size());
  cloud->height = 1;
  return cloud;
}

/**
 * Expresses a cloud in another frame.
 *
 * Args:
 *   cloud: points in the old frame.
 *   new_from_old: transform from the old frame into the new frame.
 */
inline go2_calib::Cloud::Ptr moveCloud(const go2_calib::Cloud & cloud, const Eigen::Isometry3d & new_from_old)
{
  go2_calib::Cloud::Ptr out(new go2_calib::Cloud);
  pcl::transformPointCloud(cloud, *out, new_from_old.matrix().cast<float>());
  return out;
}

}  // namespace go2_calib_test
