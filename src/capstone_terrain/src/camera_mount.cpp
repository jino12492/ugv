// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include "capstone_terrain/camera_mount.hpp"

#include <cmath>

namespace capstone_terrain
{

namespace
{
constexpr double kDeg2Rad = M_PI / 180.0;

/// Maps a forward-looking optical frame onto REP-103 body axes.
Eigen::Matrix3d opticalForwardToBody()
{
  Eigen::Matrix3d r;
  // columns are the optical x, y, z axes expressed in the body frame
  r.col(0) = Eigen::Vector3d(0.0, -1.0, 0.0);   // optical x (image right) -> body -y
  r.col(1) = Eigen::Vector3d(0.0, 0.0, -1.0);   // optical y (image down)  -> body -z
  r.col(2) = Eigen::Vector3d(1.0, 0.0, 0.0);    // optical z (view axis)   -> body +x
  return r;
}
}  // namespace

Eigen::Matrix3d bodyFromOpticalRotation(double down_angle_deg)
{
  const double pitch_rad = down_angle_deg * kDeg2Rad;
  const Eigen::Matrix3d pitch_down =
    Eigen::AngleAxisd(pitch_rad, Eigen::Vector3d::UnitY()).toRotationMatrix();
  return pitch_down * opticalForwardToBody();
}

Eigen::Isometry3d bodyFromOptical(const CameraMount & mount)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = bodyFromOpticalRotation(mount.down_angle_deg);
  t.translation() = mount.body_translation;
  return t;
}

Eigen::Isometry3d groundFromOptical(const CameraMount & mount)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = bodyFromOpticalRotation(mount.down_angle_deg);
  t.translation() = Eigen::Vector3d(0.0, 0.0, mount.lens_height_above_ground_m);
  return t;
}

double centreRayGroundRange(const CameraMount & mount)
{
  const double pitch_rad = mount.down_angle_deg * kDeg2Rad;
  const double s = std::sin(pitch_rad);
  if (s <= 1e-9) {
    return -1.0;  // never intersects a floor below
  }
  return mount.lens_height_above_ground_m / std::tan(pitch_rad);
}

}  // namespace capstone_terrain
