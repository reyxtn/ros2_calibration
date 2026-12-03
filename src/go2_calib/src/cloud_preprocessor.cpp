#include "go2_calib/cloud_preprocessor.hpp"

#include <cmath>

#include <pcl/filters/voxel_grid.h>

namespace go2_calib
{

CloudPreprocessor::CloudPreprocessor(const PreprocessConfig & config)
: config_(config)
{
}

Cloud::Ptr CloudPreprocessor::process(const Cloud & input) const
{
  const double min_sq = config_.min_range * config_.min_range;
  const double max_sq = config_.max_range * config_.max_range;

  Cloud::Ptr cropped(new Cloud);
  cropped->reserve(input.size());
  for (const auto & p : input) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const double range_sq = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
      static_cast<double>(p.z) * p.z;
    if (range_sq >= min_sq && range_sq <= max_sq) {
      cropped->push_back(p);
    }
  }
  cropped->width = static_cast<std::uint32_t>(cropped->size());
  cropped->height = 1;
  cropped->is_dense = true;

  if (config_.voxel_size <= 0.0 || cropped->empty()) {
    return cropped;
  }
  Cloud::Ptr thinned(new Cloud);
  pcl::VoxelGrid<Point> grid;
  const float leaf = static_cast<float>(config_.voxel_size);
  grid.setLeafSize(leaf, leaf, leaf);
  grid.setInputCloud(cropped);
  grid.filter(*thinned);
  return thinned;
}

}  // namespace go2_calib
