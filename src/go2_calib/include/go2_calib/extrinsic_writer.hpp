#pragma once

#include <string>

#include <Eigen/Geometry>

namespace go2_calib
{

/**
 * Saves a calibrated link as a ROS parameter file that can seed the next run.
 */
class ExtrinsicWriter
{
public:
  /**
   * Args:
   *   path: output file, a leading ~ means the home folder.
   */
  explicit ExtrinsicWriter(const std::string & path);

  /**
   * Writes the file in one step, so a crash never leaves half a file.
   *
   * Args:
   *   node_name: node whose parameters the file sets.
   *   parent_frame: parent of the link.
   *   child_frame: child of the link.
   *   transform: parent from child transform.
   *   note: one line about how the value was found.
   * Returns:
   *   ok: true when the file was written.
   */
  bool write(
    const std::string & node_name, const std::string & parent_frame,
    const std::string & child_frame, const Eigen::Isometry3d & transform,
    const std::string & note) const;

  const std::string & path() const { return path_; }

private:
  std::string path_;
};

}  // namespace go2_calib
