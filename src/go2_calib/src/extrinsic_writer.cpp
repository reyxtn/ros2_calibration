#include "go2_calib/extrinsic_writer.hpp"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "go2_calib/math_utils.hpp"

namespace go2_calib
{

namespace
{

std::string expandHome(const std::string & path)
{
  if (path.empty() || path[0] != '~') {
    return path;
  }
  const char * home = std::getenv("HOME");
  return home ? std::string(home) + path.substr(1) : path;
}

}  // namespace

ExtrinsicWriter::ExtrinsicWriter(const std::string & path)
: path_(expandHome(path))
{
}

bool ExtrinsicWriter::write(
  const std::string & node_name, const std::string & parent_frame,
  const std::string & child_frame, const Eigen::Isometry3d & transform,
  const std::string & note) const
{
  if (path_.empty() || node_name.empty() || !transform.matrix().allFinite()) {
    return false;
  }
  const Eigen::Vector3d t = transform.translation();
  const Eigen::Vector3d rpy = matrixToRpy(transform.linear());
  const Eigen::Quaterniond q = Eigen::Quaterniond(transform.linear()).normalized();

  std::ostringstream text;
  text << std::fixed << std::setprecision(6);
  text << "# go2_calib result: " << parent_frame << " -> " << child_frame << "\n";
  text << "# " << note << "\n";
  text << "# rpy deg: " << rad2deg(rpy.x()) << " " << rad2deg(rpy.y()) << " " <<
    rad2deg(rpy.z()) << "\n";
  text << "# quaternion xyzw: " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
  text << "# Kilted: ros2 run tf2_ros static_transform_publisher --x " << t.x() << " --y " <<
    t.y() << " --z " << t.z() << " --qx " << q.x() << " --qy " << q.y() << " --qz " << q.z() <<
    " --qw " << q.w() << " --frame-id " << parent_frame << " --child-frame-id " << child_frame <<
    "\n";
  text << "# Foxy: ros2 run tf2_ros static_transform_publisher " << t.x() << " " << t.y() <<
    " " << t.z() << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << " " <<
    parent_frame << " " << child_frame << "\n";
  text << node_name << ":\n";
  text << "  ros__parameters:\n";
  text << "    prior_x: " << t.x() << "\n";
  text << "    prior_y: " << t.y() << "\n";
  text << "    prior_z: " << t.z() << "\n";
  text << "    prior_roll_deg: " << rad2deg(rpy.x()) << "\n";
  text << "    prior_pitch_deg: " << rad2deg(rpy.y()) << "\n";
  text << "    prior_yaw_deg: " << rad2deg(rpy.z()) << "\n";

  std::error_code error;
  const std::filesystem::path target(path_);
  if (target.has_parent_path()) {
    std::filesystem::create_directories(target.parent_path(), error);
    if (error) {
      return false;
    }
  }
  const std::string temp = path_ + ".tmp";
  {
    std::ofstream file(temp, std::ios::trunc);
    if (!file) {
      return false;
    }
    file << text.str();
    if (!file.good()) {
      return false;
    }
  }
  return std::rename(temp.c_str(), path_.c_str()) == 0;
}

}  // namespace go2_calib
