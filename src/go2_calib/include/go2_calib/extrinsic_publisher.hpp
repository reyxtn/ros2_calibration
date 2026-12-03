#pragma once

#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#include "go2_calib/compat.hpp"
#include "go2_calib/extrinsic_writer.hpp"

namespace go2_calib
{

/**
 * Shares a calibrated link as a static TF and saves it to a file.
 */
class ExtrinsicPublisher
{
public:
  /**
   * Args:
   *   node: the node that owns the TF broadcaster.
   *   parent_frame: parent of the link.
   *   child_frame: child of the link, as saved in the file.
   *   publish_tf: when false, nothing goes to TF.
   *   output_path: result file, a leading ~ means the home folder.
   */
  ExtrinsicPublisher(
    rclcpp::Node & node, const std::string & parent_frame, const std::string & child_frame,
    bool publish_tf, const std::string & output_path);

  /**
   * Args:
   *   parent_from_frame: transform from the given frame into the parent frame.
   *   frame: child frame for the TF, usually the calibrated child frame.
   */
  void sendTf(const Eigen::Isometry3d & parent_from_frame, const std::string & frame);

  /**
   * Args:
   *   parent_from_child: the calibrated link.
   *   note: one line about how the value was found.
   * Returns:
   *   ok: true when the file was written.
   */
  bool save(const Eigen::Isometry3d & parent_from_child, const std::string & note);

  const std::string & path() const { return writer_.path(); }

private:
  rclcpp::Node & node_;
  std::string parent_frame_;
  std::string child_frame_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  ExtrinsicWriter writer_;
};

}  // namespace go2_calib
