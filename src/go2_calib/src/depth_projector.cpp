#include "go2_calib/depth_projector.hpp"

#include <algorithm>
#include <cmath>

namespace go2_calib
{

DepthProjector::DepthProjector(const DepthProjectorConfig & config)
: config_(config)
{
  config_.stride = std::max(config_.stride, 1);
}

Cloud::Ptr DepthProjector::project(
  const std::vector<float> & depth, int width, int height,
  const CameraIntrinsics & intrinsics) const
{
  Cloud::Ptr cloud(new Cloud);
  const bool valid_size = width > 0 && height > 0 &&
    depth.size() == static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  const bool valid_intrinsics = intrinsics.fx > 0.0 && intrinsics.fy > 0.0 &&
    std::isfinite(intrinsics.cx) && std::isfinite(intrinsics.cy);
  if (!valid_size || !valid_intrinsics) {
    return cloud;
  }

  for (int v = 0; v < height; v += config_.stride) {
    for (int u = 0; u < width; u += config_.stride) {
      const float z = depth[static_cast<std::size_t>(v) * width + u];
      if (!std::isfinite(z) || z < config_.min_depth || z > config_.max_depth) {
        continue;
      }
      Point p;
      p.x = static_cast<float>((u - intrinsics.cx) * z / intrinsics.fx);
      p.y = static_cast<float>((v - intrinsics.cy) * z / intrinsics.fy);
      p.z = z;
      cloud->push_back(p);
    }
  }
  cloud->width = static_cast<std::uint32_t>(cloud->size());
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

}  // namespace go2_calib
