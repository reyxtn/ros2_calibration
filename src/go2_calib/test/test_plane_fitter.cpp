#include <gtest/gtest.h>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/plane_fitter.hpp"
#include "synthetic_scene.hpp"

using go2_calib::deg2rad;

TEST(PlaneFitter, FindsTiltedFloor)
{
  const auto room = go2_calib_test::makeRoom(0.05, 0.005, 3);
  const Eigen::Isometry3d sensor_from_room =
    go2_calib::makeIsometry(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(deg2rad(3.0), deg2rad(-2.0), 0.0));
  const auto cloud = go2_calib_test::moveCloud(*room, sensor_from_room);

  go2_calib::PlaneFitter fitter(go2_calib::PlaneFitConfig{});
  const auto plane = fitter.fit(cloud, Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(plane.has_value());

  const Eigen::Vector3d true_up = sensor_from_room.linear() * Eigen::Vector3d::UnitZ();
  EXPECT_LT(go2_calib::rad2deg(std::acos(std::min(1.0, plane->normal.dot(true_up)))), 0.1);
  EXPECT_NEAR(plane->offset, 0.5, 0.01);
}

TEST(PlaneFitter, RejectsEmptyInput)
{
  go2_calib::PlaneFitter fitter(go2_calib::PlaneFitConfig{});
  go2_calib::Cloud::Ptr empty(new go2_calib::Cloud);
  EXPECT_FALSE(fitter.fit(empty, Eigen::Vector3d::UnitZ()).has_value());
  EXPECT_FALSE(fitter.fit(nullptr, Eigen::Vector3d::UnitZ()).has_value());
}
