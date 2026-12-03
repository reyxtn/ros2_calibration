#include <gtest/gtest.h>

#include "go2_calib/math_utils.hpp"

using go2_calib::deg2rad;
using go2_calib::rad2deg;

TEST(MathUtils, RpyRoundTrip)
{
  const Eigen::Vector3d rpy(deg2rad(10.0), deg2rad(-20.0), deg2rad(30.0));
  const Eigen::Vector3d back = go2_calib::matrixToRpy(go2_calib::rpyToMatrix(rpy.x(), rpy.y(), rpy.z()));
  EXPECT_NEAR((rpy - back).norm(), 0.0, 1e-12);
}

TEST(MathUtils, LevelRotationMapsUpOntoZ)
{
  const Eigen::Vector3d up = Eigen::Vector3d(0.2, -0.3, 0.9).normalized();
  const Eigen::Matrix3d rotation = go2_calib::levelRotation(up, deg2rad(25.0));
  EXPECT_NEAR((rotation * up - Eigen::Vector3d::UnitZ()).norm(), 0.0, 1e-12);
  EXPECT_NEAR(rad2deg(go2_calib::matrixToRpy(rotation).z()), 25.0, 1e-9);
}

TEST(MathUtils, LevelRotationHandlesUpsideDown)
{
  const Eigen::Vector3d up(0.0, 0.05, -1.0);
  const Eigen::Matrix3d rotation = go2_calib::levelRotation(up, 0.0);
  EXPECT_NEAR((rotation * up.normalized() - Eigen::Vector3d::UnitZ()).norm(), 0.0, 1e-12);
  EXPECT_GT(std::abs(rad2deg(go2_calib::matrixToRpy(rotation).x())), 170.0);
}

TEST(MathUtils, BlendHalfway)
{
  const Eigen::Isometry3d a = go2_calib::makeIsometry(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  const Eigen::Isometry3d b = go2_calib::makeIsometry(
    Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, deg2rad(40.0)));
  const Eigen::Isometry3d mid = go2_calib::blendIsometry(a, b, 0.5);
  EXPECT_NEAR(mid.translation().x(), 0.5, 1e-12);
  EXPECT_NEAR(rad2deg(go2_calib::matrixToRpy(mid.linear()).z()), 20.0, 1e-9);
}
