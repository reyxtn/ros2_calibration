#pragma once

#include <cstddef>
#include <deque>

#include "go2_calib/cloud_types.hpp"

namespace go2_calib
{

/**
 * Keeps the last few scans of a still sensor and merges them into one denser cloud.
 */
class CloudAccumulator
{
public:
  /**
   * Args:
   *   max_clouds: how many scans to keep; older ones are dropped.
   */
  explicit CloudAccumulator(std::size_t max_clouds);

  void add(const Cloud::ConstPtr & cloud);
  void clear();
  std::size_t size() const { return clouds_.size(); }

  /**
   * Returns:
   *   merged: all kept scans in one cloud.
   */
  Cloud::Ptr merged() const;

private:
  std::size_t max_clouds_;
  std::deque<Cloud::ConstPtr> clouds_;
};

}  // namespace go2_calib
