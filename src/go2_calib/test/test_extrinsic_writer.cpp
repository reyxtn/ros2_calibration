#include <filesystem>
#include <fstream>
#include <sstream>

#include <gtest/gtest.h>

#include "go2_calib/extrinsic_writer.hpp"
#include "go2_calib/math_utils.hpp"

TEST(ExtrinsicWriter, WritesParameterFile)
{
  const auto dir = std::filesystem::temp_directory_path() / "go2_calib_writer_test";
  std::filesystem::remove_all(dir);
  const std::string path = (dir / "imu_calib.yaml").string();

  go2_calib::ExtrinsicWriter writer(path);
  const Eigen::Isometry3d link = go2_calib::makeIsometry(
    Eigen::Vector3d(0.1, -0.2, 0.3), Eigen::Vector3d(go2_calib::deg2rad(1.5), go2_calib::deg2rad(-2.5), 0.0));
  ASSERT_TRUE(writer.write("imu_calib", "base_link", "utlidar_imu", link, "test"));

  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  const std::string content = text.str();
  EXPECT_NE(content.find("imu_calib:\n  ros__parameters:"), std::string::npos);
  EXPECT_NE(content.find("prior_roll_deg: 1.500000"), std::string::npos);
  EXPECT_NE(content.find("prior_pitch_deg: -2.500000"), std::string::npos);
  EXPECT_NE(content.find("prior_z: 0.300000"), std::string::npos);
  EXPECT_NE(content.find("--frame-id base_link --child-frame-id utlidar_imu"), std::string::npos);
  EXPECT_FALSE(std::filesystem::exists(path + ".tmp"));
  std::filesystem::remove_all(dir);
}

TEST(ExtrinsicWriter, RefusesNan)
{
  go2_calib::ExtrinsicWriter writer((std::filesystem::temp_directory_path() / "go2_nan.yaml").string());
  Eigen::Isometry3d bad = Eigen::Isometry3d::Identity();
  bad.translation().x() = std::nan("");
  EXPECT_FALSE(writer.write("n", "a", "b", bad, "x"));
}
