#include <gtest/gtest.h>

#include "go2_calib/depth_projector.hpp"

TEST(DepthProjector, FlatWallAtTwoMeters)
{
  go2_calib::DepthProjectorConfig config;
  config.stride = 1;
  go2_calib::DepthProjector projector(config);
  go2_calib::CameraIntrinsics k{200.0, 200.0, 50.0, 40.0};
  std::vector<float> depth(100 * 80, 2.0f);
  depth[0] = 0.0f;

  const auto cloud = projector.project(depth, 100, 80, k);
  ASSERT_EQ(cloud->size(), depth.size() - 1);
  for (const auto & p : *cloud) {
    EXPECT_FLOAT_EQ(p.z, 2.0f);
  }
  const auto & corner = cloud->points.back();
  EXPECT_NEAR(corner.x, (99 - 50.0) * 2.0 / 200.0, 1e-5);
  EXPECT_NEAR(corner.y, (79 - 40.0) * 2.0 / 200.0, 1e-5);
}

TEST(DepthProjector, RejectsBadInput)
{
  go2_calib::DepthProjector projector(go2_calib::DepthProjectorConfig{});
  go2_calib::CameraIntrinsics good{200.0, 200.0, 50.0, 40.0};
  go2_calib::CameraIntrinsics zero_focal{0.0, 200.0, 50.0, 40.0};
  std::vector<float> depth(100 * 80, 2.0f);
  EXPECT_TRUE(projector.project(depth, 100, 81, good)->empty());
  EXPECT_TRUE(projector.project(depth, 100, 80, zero_focal)->empty());
}
