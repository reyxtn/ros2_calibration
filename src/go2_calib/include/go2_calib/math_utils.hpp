#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

namespace go2_calib
{

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;

inline double deg2rad(double deg) { return deg * kPi / 180.0; }
inline double rad2deg(double rad) { return rad * 180.0 / kPi; }

/**
 * Builds a rotation from roll, pitch and yaw, applied in yaw-pitch-roll order.
 *
 * Args:
 *   roll: rotation about x in radians.
 *   pitch: rotation about y in radians.
 *   yaw: rotation about z in radians.
 * Returns:
 *   rotation: the 3x3 rotation matrix.
 */
inline Eigen::Matrix3d rpyToMatrix(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

/**
 * Splits a rotation into roll, pitch and yaw, the inverse of rpyToMatrix.
 *
 * Args:
 *   rotation: the 3x3 rotation matrix.
 * Returns:
 *   rpy: roll, pitch and yaw in radians.
 */
inline Eigen::Vector3d matrixToRpy(const Eigen::Matrix3d & rotation)
{
  const double sin_pitch = std::clamp(-rotation(2, 0), -1.0, 1.0);
  return Eigen::Vector3d(
    std::atan2(rotation(2, 1), rotation(2, 2)),
    std::asin(sin_pitch),
    std::atan2(rotation(1, 0), rotation(0, 0)));
}

/**
 * Finds the rotation that turns a sensor so its up vector points along +Z.
 *
 * Args:
 *   up: the up direction seen in the sensor frame, any length above zero.
 *   yaw: heading to keep in radians, since gravity cannot observe it.
 * Returns:
 *   rotation: parent from sensor rotation.
 */
inline Eigen::Matrix3d levelRotation(const Eigen::Vector3d & up, double yaw)
{
  const double roll = std::atan2(up.y(), up.z());
  const double pitch = std::atan2(-up.x(), std::hypot(up.y(), up.z()));
  return rpyToMatrix(roll, pitch, yaw);
}

/**
 * Builds a transform from a position and roll, pitch and yaw.
 *
 * Args:
 *   xyz: translation in meters.
 *   rpy: roll, pitch and yaw in radians.
 * Returns:
 *   transform: the rigid transform.
 */
inline Eigen::Isometry3d makeIsometry(const Eigen::Vector3d & xyz, const Eigen::Vector3d & rpy)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = rpyToMatrix(rpy.x(), rpy.y(), rpy.z());
  transform.translation() = xyz;
  return transform;
}

/**
 * Measures the angle between two rotations.
 *
 * Args:
 *   a: first rotation.
 *   b: second rotation.
 * Returns:
 *   angle: the rotation needed to go from a to b, in radians.
 */
inline double rotationAngle(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  const double cos_angle = std::clamp(((a.transpose() * b).trace() - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(cos_angle);
}

/**
 * Moves one transform part of the way toward another.
 *
 * Args:
 *   from: the current transform.
 *   to: the new transform.
 *   alpha: how far to move, from 0 to 1.
 * Returns:
 *   transform: the blended transform.
 */
inline Eigen::Isometry3d blendIsometry(
  const Eigen::Isometry3d & from, const Eigen::Isometry3d & to, double alpha)
{
  const double t = std::clamp(alpha, 0.0, 1.0);
  const Eigen::Quaterniond q_from(from.linear());
  const Eigen::Quaterniond q_to(to.linear());
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = q_from.slerp(t, q_to).normalized().toRotationMatrix();
  out.translation() = (1.0 - t) * from.translation() + t * to.translation();
  return out;
}

/**
 * Removes small numeric drift so the rotation part stays orthonormal.
 *
 * Args:
 *   transform: a transform that may have drifted.
 * Returns:
 *   transform: the same transform with a clean rotation.
 */
inline Eigen::Isometry3d orthonormalize(const Eigen::Isometry3d & transform)
{
  Eigen::Isometry3d out = transform;
  out.linear() = Eigen::Quaterniond(transform.linear()).normalized().toRotationMatrix();
  return out;
}

/**
 * Keeps only the parts of a transform that move along the floor.
 *
 * Args:
 *   transform: any rigid transform between z-up frames.
 * Returns:
 *   transform: the same x, y and yaw, with roll, pitch and z set to zero.
 */
inline Eigen::Isometry3d planarize(const Eigen::Isometry3d & transform)
{
  const double yaw = matrixToRpy(transform.linear()).z();
  return makeIsometry(
    Eigen::Vector3d(transform.translation().x(), transform.translation().y(), 0.0),
    Eigen::Vector3d(0.0, 0.0, yaw));
}

}  // namespace go2_calib
