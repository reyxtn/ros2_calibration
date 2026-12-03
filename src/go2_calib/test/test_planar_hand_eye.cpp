#include <random>

#include <gtest/gtest.h>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/planar_hand_eye.hpp"

using go2_calib::deg2rad;
using go2_calib::rad2deg;

namespace
{

Eigen::Isometry3d step(double forward, double turn_deg)
{
  return go2_calib::makeIsometry(Eigen::Vector3d(forward, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, deg2rad(turn_deg)));
}

/** Feeds walking steps seen by a sensor at link, with odometry that reports distances divided by scale. */
void walk(go2_calib::PlanarHandEye & solver, const Eigen::Isometry3d & link, double scale, double noise)
{
  std::mt19937 rng(7);
  std::normal_distribution<double> jitter(0.0, noise);
  for (int i = 0; i < 40; ++i) {
    const Eigen::Isometry3d body = step(0.4, (i % 2) ? 1.0 : -1.0);
    Eigen::Isometry3d sensor = link.inverse() * body * link;
    sensor.translation() += Eigen::Vector3d(jitter(rng), jitter(rng), 0.0);
    Eigen::Isometry3d odom = body;
    odom.translation() /= scale;
    solver.add(odom, sensor);
  }
  for (int i = 0; i < 40; ++i) {
    const Eigen::Isometry3d body = step(0.05 * (i % 3), (i % 2) ? 30.0 : -25.0);
    Eigen::Isometry3d sensor = link.inverse() * body * link;
    sensor.translation() += Eigen::Vector3d(jitter(rng), jitter(rng), 0.0);
    Eigen::Isometry3d odom = body;
    odom.translation() /= scale;
    solver.add(odom, sensor);
  }
}

}  // namespace

TEST(PlanarHandEye, RecoversHeadingPositionAndOdomScale)
{
  const Eigen::Isometry3d link = go2_calib::makeIsometry(
    Eigen::Vector3d(0.16, -0.01, 0.17), Eigen::Vector3d(0.0, 0.0, deg2rad(90.0)));
  go2_calib::PlanarHandEye solver(go2_calib::HandEyeConfig{});
  walk(solver, link, 1.2, 0.005);

  const auto result = solver.solve();
  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(rad2deg(result->yaw), 90.0, 1.0);
  EXPECT_NEAR(result->x, 0.16, 0.01);
  EXPECT_NEAR(result->y, -0.01, 0.01);
  EXPECT_NEAR(result->odom_scale, 1.2, 0.02);
  EXPECT_EQ(result->straight, 40u);
  EXPECT_EQ(result->turns, 40u);
}

TEST(PlanarHandEye, IgnoresBadRegistrations)
{
  const Eigen::Isometry3d link = go2_calib::makeIsometry(
    Eigen::Vector3d(0.2, 0.05, 0.0), Eigen::Vector3d(0.0, 0.0, deg2rad(-45.0)));
  go2_calib::PlanarHandEye solver(go2_calib::HandEyeConfig{});
  walk(solver, link, 1.0, 0.003);
  for (int i = 0; i < 8; ++i) {
    solver.add(step(0.0, 20.0), step(1.5, 0.0));
  }
  const auto result = solver.solve();
  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(rad2deg(result->yaw), -45.0, 1.0);
  EXPECT_NEAR(result->x, 0.2, 0.015);
  EXPECT_NEAR(result->y, 0.05, 0.015);
}

TEST(PlanarHandEye, WaitsForBothKindsOfSteps)
{
  go2_calib::PlanarHandEye solver(go2_calib::HandEyeConfig{});
  for (int i = 0; i < 30; ++i) {
    solver.add(step(0.4, 0.0), step(0.4, 0.0));
  }
  EXPECT_FALSE(solver.solve().has_value());
  EXPECT_FALSE(solver.wants(step(0.1, 2.0)));
  EXPECT_TRUE(solver.wants(step(0.0, 15.0)));
  EXPECT_FALSE(solver.add(step(0.1, 2.0), step(0.1, 0.0)));
}
