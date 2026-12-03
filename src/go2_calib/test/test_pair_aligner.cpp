#include <gtest/gtest.h>

#include "go2_calib/cloud_preprocessor.hpp"
#include "go2_calib/math_utils.hpp"
#include "go2_calib/pair_aligner.hpp"
#include "synthetic_scene.hpp"

using go2_calib::deg2rad;
using go2_calib::rad2deg;

namespace
{

go2_calib::Cloud::Ptr thinned(const go2_calib::Cloud & cloud)
{
  go2_calib::PreprocessConfig config;
  config.voxel_size = 0.08;
  config.max_range = 12.0;
  return go2_calib::CloudPreprocessor(config).process(cloud);
}

}  // namespace

TEST(PairAligner, PlanarRecoversUpsideDownSensorWithUnknownHeading)
{
  const Eigen::Isometry3d truth = go2_calib::makeIsometry(
    Eigen::Vector3d(0.28, -0.04, -0.12), Eigen::Vector3d(deg2rad(-168.0), deg2rad(-9.0), deg2rad(-155.0)));
  const auto target = thinned(*go2_calib_test::makeRoom(0.04, 0.005, 21));
  const auto source = thinned(*go2_calib_test::moveCloud(*go2_calib_test::makeRoom(0.04, 0.005, 22), truth.inverse()));

  go2_calib::PairAlignConfig config;
  config.planar = true;
  config.floor.max_tilt_deg = 30.0;
  go2_calib::PairAligner aligner(config);
  const Eigen::Isometry3d prior = go2_calib::makeIsometry(
    Eigen::Vector3d(0.0, 0.0, -0.06), Eigen::Vector3d(deg2rad(180.0), 0.0, 0.0));

  const auto result = aligner.align(source, target, prior, true);
  ASSERT_TRUE(result.level.has_value());
  ASSERT_TRUE(result.registration.converged);
  EXPECT_LT((result.registration.transform.translation() - truth.translation()).norm(), 0.02);
  EXPECT_LT(rad2deg(go2_calib::rotationAngle(result.registration.transform.linear(), truth.linear())), 0.3);
}

TEST(PairAligner, PlanarNeedsBothFloors)
{
  go2_calib::Cloud::Ptr wall(new go2_calib::Cloud);
  for (int i = 0; i < 2000; ++i) {
    wall->push_back(go2_calib::Point(2.0f, 0.001f * i, 0.0005f * i));
  }
  go2_calib::PairAlignConfig config;
  config.planar = true;
  go2_calib::PairAligner aligner(config);
  const auto result = aligner.align(wall, wall, Eigen::Isometry3d::Identity(), true);
  EXPECT_FALSE(result.level.has_value());
  EXPECT_FALSE(result.registration.converged);
}
