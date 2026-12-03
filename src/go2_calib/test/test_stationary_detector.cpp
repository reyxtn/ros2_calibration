#include <cmath>
#include <random>

#include <gtest/gtest.h>

#include "go2_calib/math_utils.hpp"
#include "go2_calib/stationary_detector.hpp"

namespace
{

go2_calib::StationaryConfig smallWindow()
{
  go2_calib::StationaryConfig config;
  config.window_size = 100;
  return config;
}

}  // namespace

TEST(StationaryDetector, StillInMetersPerSecondSquared)
{
  go2_calib::StationaryDetector detector(smallWindow());
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.05);
  bool done = false;
  for (int i = 0; i < 100; ++i) {
    done = detector.addSample(
      Eigen::Vector3d(noise(rng), noise(rng), noise(rng)) * 0.1,
      Eigen::Vector3d(noise(rng), noise(rng), go2_calib::kGravity + noise(rng)));
  }
  ASSERT_TRUE(done);
  EXPECT_TRUE(detector.isStationary());
  EXPECT_DOUBLE_EQ(detector.accelScale(), 1.0);
}

TEST(StationaryDetector, StillInG)
{
  go2_calib::StationaryDetector detector(smallWindow());
  for (int i = 0; i < 100; ++i) {
    detector.addSample(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, 1.0));
  }
  EXPECT_TRUE(detector.isStationary());
  EXPECT_DOUBLE_EQ(detector.accelScale(), go2_calib::kGravity);
  EXPECT_NEAR(detector.meanAccel().z(), go2_calib::kGravity, 1e-9);
}

TEST(StationaryDetector, WalkingIsRejected)
{
  go2_calib::StationaryDetector detector(smallWindow());
  for (int i = 0; i < 100; ++i) {
    const double t = i / 250.0;
    detector.addSample(
      Eigen::Vector3d(0.3 * std::sin(12.0 * t), 0.2, 0.1),
      Eigen::Vector3d(2.0 * std::sin(15.0 * t), 1.0, go2_calib::kGravity + 3.0 * std::sin(10.0 * t)));
  }
  EXPECT_FALSE(detector.isStationary());
}

TEST(StationaryDetector, NanSamplesAreSkipped)
{
  go2_calib::StationaryDetector detector(smallWindow());
  const double nan = std::nan("");
  EXPECT_FALSE(detector.addSample(Eigen::Vector3d(nan, 0, 0), Eigen::Vector3d(0, 0, 9.8)));
  for (int i = 0; i < 99; ++i) {
    EXPECT_FALSE(detector.addSample(Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 9.8)));
  }
  EXPECT_TRUE(detector.addSample(Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 9.8)));
}
