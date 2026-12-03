#include <cmath>
#include <random>

#include <gtest/gtest.h>

#include "go2_calib/gyro_aligner.hpp"
#include "go2_calib/math_utils.hpp"

using go2_calib::deg2rad;
using go2_calib::rad2deg;

namespace
{

/**
 * Feeds walking turn rates through an IMU mounted at base_from_imu, with gyro bias and noise.
 *
 * Args:
 *   aligner: the aligner to fill.
 *   base_from_imu: true IMU rotation on the body.
 *   sway: roll and pitch rate amplitude while walking, in rad/s.
 */
void walk(go2_calib::GyroAligner & aligner, const Eigen::Matrix3d & base_from_imu, double sway)
{
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.02);
  const Eigen::Vector3d bias(0.02, -0.01, 0.025);
  for (int i = 0; i < 6000; ++i) {
    const double t = i / 150.0;
    const Eigen::Vector3d body(
      sway * std::sin(2.0 * go2_calib::kPi * 2.0 * t), sway * std::cos(2.0 * go2_calib::kPi * 1.7 * t),
      0.6 * std::sin(0.3 * t));
    const Eigen::Vector3d imu = base_from_imu.transpose() * body + bias +
      Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    aligner.add(body, imu);
  }
}

}  // namespace

TEST(GyroAligner, RecoversUpsideDownTiltedMount)
{
  const Eigen::Matrix3d truth = go2_calib::rpyToMatrix(deg2rad(-167.6), deg2rad(-7.6), deg2rad(-58.2));
  go2_calib::GyroAligner aligner(go2_calib::GyroAlignConfig{});
  walk(aligner, truth, 0.3);

  const auto result = aligner.solve();
  ASSERT_TRUE(result.has_value());
  EXPECT_LT(rad2deg(go2_calib::rotationAngle(result->base_from_imu, truth)), 0.5);
  EXPECT_NEAR(result->residual, 0.02 * std::sqrt(3.0), 0.01);
}

TEST(GyroAligner, NeedsTurningAboutTwoAxes)
{
  go2_calib::GyroAligner aligner(go2_calib::GyroAlignConfig{});
  walk(aligner, Eigen::Matrix3d::Identity(), 0.0);
  EXPECT_GT(aligner.samples(), 1000u);
  EXPECT_FALSE(aligner.solve().has_value());
}

TEST(GyroAligner, SkipsStillAndInvalidPairs)
{
  go2_calib::GyroAligner aligner(go2_calib::GyroAlignConfig{});
  EXPECT_FALSE(aligner.add(Eigen::Vector3d(0.01, 0.0, 0.0), Eigen::Vector3d(0.01, 0.0, 0.0)));
  EXPECT_FALSE(aligner.add(Eigen::Vector3d(NAN, 0.5, 0.0), Eigen::Vector3d(0.5, 0.0, 0.0)));
  EXPECT_TRUE(aligner.add(Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d(0.5, 0.0, 0.0)));
  EXPECT_FALSE(aligner.solve().has_value());
}
