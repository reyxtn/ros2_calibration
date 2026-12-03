#pragma once

#include "go2_calib/cloud_types.hpp"

namespace go2_calib
{

struct PreprocessConfig
{
  double min_range = 0.3;
  double max_range = 15.0;
  double voxel_size = 0.05;
};

/**
 * Cleans a raw cloud: drops invalid points, crops by range and thins it on a voxel grid.
 */
class CloudPreprocessor
{
public:
  /**
   * Args:
   *   config.min_range: closer points are dropped, in meters.
   *   config.max_range: farther points are dropped, in meters.
   *   config.voxel_size: voxel edge length in meters, 0 turns thinning off.
   */
  explicit CloudPreprocessor(const PreprocessConfig & config);

  /**
   * Args:
   *   input: raw points in the sensor frame, in meters.
   * Returns:
   *   output: the cleaned cloud.
   */
  Cloud::Ptr process(const Cloud & input) const;

private:
  PreprocessConfig config_;
};

}  // namespace go2_calib
