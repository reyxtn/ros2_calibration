#include <gtest/gtest.h>

#include "go2_calib/extrinsic_filter.hpp"
#include "go2_calib/math_utils.hpp"

using go2_calib::deg2rad;
using go2_calib::FilterResult;

namespace
{

Eigen::Isometry3d pose(double x, double yaw_deg)
{
  return go2_calib::makeIsometry(Eigen::Vector3d(x, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, deg2rad(yaw_deg)));
}

}  // namespace

TEST(ExtrinsicFilter, NeedsAgreeingSamplesToInitialize)
{
  go2_calib::FilterConfig config;
  config.init_samples = 3;
  go2_calib::ExtrinsicFilter filter(config, pose(0.0, 0.0));
  EXPECT_EQ(filter.update(pose(0.10, 5.0)), FilterResult::kPending);
  EXPECT_EQ(filter.update(pose(0.30, 5.0)), FilterResult::kPending);
  EXPECT_EQ(filter.update(pose(0.30, 5.5)), FilterResult::kPending);
  EXPECT_EQ(filter.update(pose(0.31, 5.0)), FilterResult::kInitialized);
  EXPECT_TRUE(filter.initialized());
  EXPECT_NEAR(filter.current().translation().x(), 0.303, 1e-3);
}

TEST(ExtrinsicFilter, RejectsFarFromPriorAndJumps)
{
  go2_calib::FilterConfig config;
  config.init_samples = 1;
  config.reinit_after = 0;
  go2_calib::ExtrinsicFilter filter(config, pose(0.0, 0.0));
  EXPECT_EQ(filter.update(pose(0.0, 90.0)), FilterResult::kRejected);
  EXPECT_EQ(filter.update(pose(0.1, 1.0)), FilterResult::kInitialized);
  EXPECT_EQ(filter.update(pose(0.1, 10.0)), FilterResult::kRejected);
  EXPECT_EQ(filter.update(pose(0.12, 1.0)), FilterResult::kAccepted);
  EXPECT_NEAR(filter.current().translation().x(), 0.104, 1e-9);
}

TEST(ExtrinsicFilter, StartsOverAfterManyRejections)
{
  go2_calib::FilterConfig config;
  config.init_samples = 2;
  config.reinit_after = 3;
  go2_calib::ExtrinsicFilter filter(config, pose(0.0, 0.0));
  filter.update(pose(0.0, 0.0));
  ASSERT_EQ(filter.update(pose(0.0, 0.0)), FilterResult::kInitialized);
  EXPECT_EQ(filter.update(pose(0.0, 10.0)), FilterResult::kRejected);
  EXPECT_EQ(filter.update(pose(0.0, 10.0)), FilterResult::kRejected);
  EXPECT_EQ(filter.update(pose(0.0, 10.0)), FilterResult::kRejected);
  EXPECT_FALSE(filter.initialized());
  EXPECT_EQ(filter.update(pose(0.0, 10.0)), FilterResult::kInitialized);
  EXPECT_NEAR(go2_calib::rad2deg(go2_calib::matrixToRpy(filter.current().linear()).z()), 10.0, 1e-9);
}

TEST(ExtrinsicFilter, IgnoresNan)
{
  go2_calib::ExtrinsicFilter filter(go2_calib::FilterConfig{}, pose(0.0, 0.0));
  Eigen::Isometry3d bad = pose(0.0, 0.0);
  bad.translation().x() = std::nan("");
  EXPECT_EQ(filter.update(bad), FilterResult::kRejected);
  EXPECT_TRUE(filter.current().matrix().allFinite());
}
