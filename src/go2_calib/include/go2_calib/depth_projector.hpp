#pragma once

#include <vector>

#include "go2_calib/cloud_types.hpp"

namespace go2_calib
{

struct CameraIntrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
};

struct DepthProjectorConfig
{
  double min_depth = 0.3;
  double max_depth = 5.0;
  int stride = 2;
};

/**
 * Turns a depth image into a point cloud in the camera optical frame.
 */
class DepthProjector
{
public:
  /**
   * Args:
   *   config.min_depth: closer pixels are dropped, in meters.
   *   config.max_depth: farther pixels are dropped, in meters.
   *   config.stride: use every n-th pixel in both directions.
   */
  explicit DepthProjector(const DepthProjectorConfig & config);

  /**
   * Args:
   *   depth: row-major depth per pixel in meters, 0 means no reading.
   *   width: image width in pixels.
   *   height: image height in pixels.
   *   intrinsics: pinhole focal lengths and center in pixels.
   * Returns:
   *   cloud: points with z forward, x right and y down, empty when the input is invalid.
   */
  Cloud::Ptr project(
    const std::vector<float> & depth, int width, int height,
    const CameraIntrinsics & intrinsics) const;

private:
  DepthProjectorConfig config_;
};

}  // namespace go2_calib
