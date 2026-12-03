#include "go2_calib/cloud_accumulator.hpp"

#include <algorithm>

namespace go2_calib
{

CloudAccumulator::CloudAccumulator(std::size_t max_clouds)
: max_clouds_(std::max<std::size_t>(max_clouds, 1))
{
}

void CloudAccumulator::add(const Cloud::ConstPtr & cloud)
{
  if (!cloud || cloud->empty()) {
    return;
  }
  clouds_.push_back(cloud);
  while (clouds_.size() > max_clouds_) {
    clouds_.pop_front();
  }
}

void CloudAccumulator::clear()
{
  clouds_.clear();
}

Cloud::Ptr CloudAccumulator::merged() const
{
  Cloud::Ptr out(new Cloud);
  std::size_t total = 0;
  for (const auto & cloud : clouds_) {
    total += cloud->size();
  }
  out->reserve(total);
  for (const auto & cloud : clouds_) {
    out->insert(out->end(), cloud->begin(), cloud->end());
  }
  out->width = static_cast<std::uint32_t>(out->size());
  out->height = 1;
  out->is_dense = true;
  return out;
}

}  // namespace go2_calib
