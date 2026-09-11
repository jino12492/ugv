// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#ifndef CAPSTONE_TERRAIN__CAMERA_MOUNT_HPP_
#define CAPSTONE_TERRAIN__CAMERA_MOUNT_HPP_

#include <Eigen/Geometry>

namespace capstone_terrain
{

/// Description of how the floor-facing RGB-D camera is mounted.
///
/// IMPORTANT unit/semantic separation (see docs/interfaces.md):
///  * `down_angle_deg` is the USER-FACING physical quantity: how many degrees
///    below the horizon the camera centre ray points. The user's "-30 degrees"
///    means 30 degrees DOWN, which is `down_angle_deg = 30.0`.
///  * `lens_height_above_ground_m` is measured from the FLOOR to the lens
///    centre. It is NOT the same number as the camera z in the robot body
///    frame, because base_link is not guaranteed to sit on the ground.
///  * `body_translation` is the camera position expressed in the robot body
///    frame (base_link). It must come from URDF/TF or a physical measurement.
struct CameraMount
{
  double down_angle_deg{30.0};
  double lens_height_above_ground_m{0.20};
  Eigen::Vector3d body_translation{Eigen::Vector3d::Zero()};
  bool body_translation_calibrated{false};
};

/// Rotation taking a vector expressed in the camera OPTICAL frame
/// (REP-103: x right, y down, z forward along the view axis) into a
/// REP-103 body frame (x forward, y left, z up), for a camera that looks
/// straight ahead and is then pitched `down_angle_deg` below the horizon.
///
/// Derivation (not a guessed sign):
///   R = Ry(+down_rad) * R_body_opticalForward
/// where R_body_opticalForward maps x_opt->-y_body, y_opt->-z_body,
/// z_opt->+x_body, and a POSITIVE rotation about +y tilts +x down toward -z.
Eigen::Matrix3d bodyFromOpticalRotation(double down_angle_deg);

/// Full body<-optical transform using `body_translation`.
Eigen::Isometry3d bodyFromOptical(const CameraMount & mount);

/// Ground-test transform: a frame whose origin is on the floor directly under
/// the lens, x forward / y left / z up, with the lens at
/// (0, 0, lens_height_above_ground_m). Used by the 20 cm / 30 deg unit test and
/// by the synthetic generator. This is NOT a claim about base_link.
Eigen::Isometry3d groundFromOptical(const CameraMount & mount);

/// Distance from the point directly below the lens to where the CENTRE ray
/// hits a flat floor at z = 0. Returns a negative value if the camera does not
/// point downward (parallel to or above the horizon), which never intersects.
double centreRayGroundRange(const CameraMount & mount);

}  // namespace capstone_terrain

#endif  // CAPSTONE_TERRAIN__CAMERA_MOUNT_HPP_
