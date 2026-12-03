#include <gtest/gtest.h>

#include "go2_calib/cloud_preprocessor.hpp"
#include "go2_calib/cloud_registrar.hpp"
#include "go2_calib/math_utils.hpp"
#include "synthetic_scene.hpp"

using go2_calib::deg2rad;
using go2_calib::rad2deg;

namespace
{

struct Pair
{
  go2_calib::Cloud::Ptr source;
  go2_calib::Cloud::Ptr target;
  Eigen::Isometry3d target_from_source;
};

Pair makePair(const Eigen::Isometry3d & target_from_source)
{
  go2_calib::PreprocessConfig config;
  config.max_range = 12.0;
  config.voxel_size = 0.08;
  go2_calib::CloudPreprocessor preprocessor(config);
  const auto room_a = go2_calib_test::makeRoom(0.04, 0.005, 11);
  const auto room_b = go2_calib_test::makeRoom(0.04, 0.005, 12);
  Pair pair;
  pair.target = preprocessor.process(*room_a);
  pair.source = preprocessor.process(*go2_calib_test::moveCloud(*room_b, target_from_source.inverse()));
  pair.target_from_source = target_from_source;
  return pair;
}

}  // namespace

TEST(CloudRegistrar, RefinesCloseGuess)
{
  const Eigen::Isometry3d truth = go2_calib::makeIsometry(
    Eigen::Vector3d(0.30, -0.05, -0.06), Eigen::Vector3d(deg2rad(178.0), deg2rad(4.0), deg2rad(-3.0)));
  const Pair pair = makePair(truth);
  const Eigen::Isometry3d guess = go2_calib::makeIsometry(
    Eigen::Vector3d(0.20, 0.05, 0.0), Eigen::Vector3d(deg2rad(180.0), 0.0, 0.0));

  go2_calib::CloudRegistrar registrar(go2_calib::RegistrationConfig{});
  const auto result = registrar.align(pair.source, pair.target, guess);
  ASSERT_TRUE(result.converged);
  EXPECT_GT(result.inlier_ratio, 0.8);
  EXPECT_LT((result.transform.translation() - truth.translation()).norm(), 0.01);
  EXPECT_LT(rad2deg(go2_calib::rotationAngle(result.transform.linear(), truth.linear())), 0.2);
}

TEST(CloudRegistrar, YawSearchFindsUnknownHeading)
{
  const Eigen::Isometry3d truth = go2_calib::makeIsometry(
    Eigen::Vector3d(0.25, 0.0, -0.05), Eigen::Vector3d(deg2rad(180.0), 0.0, deg2rad(95.0)));
  const Pair pair = makePair(truth);
  const Eigen::Isometry3d guess = go2_calib::makeIsometry(
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(deg2rad(180.0), 0.0, 0.0));

  go2_calib::RegistrationConfig config;
  config.yaw_search_step_deg = 30.0;
  go2_calib::CloudRegistrar registrar(config);
  const auto result = registrar.alignWithYawSearch(pair.source, pair.target, guess, Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(result.converged);
  EXPECT_LT((result.transform.translation() - truth.translation()).norm(), 0.02);
  EXPECT_LT(rad2deg(go2_calib::rotationAngle(result.transform.linear(), truth.linear())), 0.5);
}

TEST(CloudRegistrar, TooFewPointsFails)
{
  go2_calib::Cloud::Ptr tiny(new go2_calib::Cloud);
  tiny->push_back(go2_calib::Point(1.0f, 0.0f, 0.0f));
  go2_calib::CloudRegistrar registrar(go2_calib::RegistrationConfig{});
  EXPECT_FALSE(registrar.align(tiny, tiny, Eigen::Isometry3d::Identity()).converged);
}
