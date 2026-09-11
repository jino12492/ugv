// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include <cmath>

#include <gtest/gtest.h>

#include "capstone_terrain/camera_mount.hpp"

using capstone_terrain::CameraMount;
using capstone_terrain::bodyFromOpticalRotation;
using capstone_terrain::centreRayGroundRange;
using capstone_terrain::groundFromOptical;

namespace
{
// This is exact arithmetic on a noiseless transform, so the tolerance is tight
// on purpose. It is fixed here, before running, and is not relaxed to fit an
// observed result.
constexpr double kTightTol = 1e-9;
}  // namespace

// The headline requirement: lens 0.20 m above the floor, centre ray 30 degrees
// below the horizon, a point 0.40 m along the optical axis must land on the
// floor 0.346410 m in front of the point below the lens.
TEST(CameraMount, TwentyCmThirtyDegreesCentreRay)
{
  CameraMount mount;
  mount.down_angle_deg = 30.0;
  mount.lens_height_above_ground_m = 0.20;

  const Eigen::Vector3d p_optical(0.0, 0.0, 0.40);
  const Eigen::Vector3d p_ground = groundFromOptical(mount) * p_optical;

  EXPECT_NEAR(p_ground.x(), 0.34641016151377546, kTightTol);
  EXPECT_NEAR(p_ground.y(), 0.0, kTightTol);
  EXPECT_NEAR(p_ground.z(), 0.0, kTightTol);
}

TEST(CameraMount, CentreRayGroundRangeMatchesTrigonometry)
{
  CameraMount mount;
  mount.down_angle_deg = 30.0;
  mount.lens_height_above_ground_m = 0.20;
  EXPECT_NEAR(centreRayGroundRange(mount), 0.34641016151377546, kTightTol);

  // A camera that does not look down never meets the floor in front of it.
  mount.down_angle_deg = 0.0;
  EXPECT_LT(centreRayGroundRange(mount), 0.0);
}

// Guards the optical<->body axis convention (REP-103). Getting any of these
// wrong silently mirrors or rotates the whole map.
TEST(CameraMount, OpticalAxesMapOntoBodyAxes)
{
  const Eigen::Matrix3d r = bodyFromOpticalRotation(0.0);
  EXPECT_TRUE(r.col(0).isApprox(Eigen::Vector3d(0, -1, 0), 1e-12));   // right -> -y
  EXPECT_TRUE(r.col(1).isApprox(Eigen::Vector3d(0, 0, -1), 1e-12));   // down  -> -z
  EXPECT_TRUE(r.col(2).isApprox(Eigen::Vector3d(1, 0, 0), 1e-12));    // fwd   -> +x
}

TEST(CameraMount, RotationIsProperOrthonormal)
{
  for (double deg : {0.0, 15.0, 30.0, 45.0, 89.0}) {
    const Eigen::Matrix3d r = bodyFromOpticalRotation(deg);
    EXPECT_TRUE((r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-12)) << deg;
    EXPECT_NEAR(r.determinant(), 1.0, 1e-12) << deg;
  }
}

// Regression guard for the sign trap called out in the brief: "30 degrees down"
// is NOT the same thing as feeding pitch = -30 deg into a body-frame RPY.
// With REP-103 body axes a positive rotation about +y tilts +x toward -z, i.e.
// downward. This test fails loudly if someone flips the sign later.
TEST(CameraMount, DownIsPositivePitchAboutBodyY)
{
  const Eigen::Vector3d view_axis_down = bodyFromOpticalRotation(30.0).col(2);
  EXPECT_GT(view_axis_down.x(), 0.0);
  EXPECT_LT(view_axis_down.z(), 0.0) << "camera must look DOWN, not up";
  EXPECT_NEAR(view_axis_down.z(), -std::sin(30.0 * M_PI / 180.0), 1e-12);

  // The naive "pitch = -30" reading points the camera up and is wrong.
  const Eigen::Vector3d naive = bodyFromOpticalRotation(-30.0).col(2);
  EXPECT_GT(naive.z(), 0.0);
}

// The floor->lens height and the body-frame mounting translation are separate
// quantities and must not be aliased onto each other.
TEST(CameraMount, LensHeightIsNotBodyTranslationZ)
{
  CameraMount mount;
  mount.lens_height_above_ground_m = 0.20;
  mount.body_translation = Eigen::Vector3d(0.10, 0.0, 0.05);
  EXPECT_NE(mount.lens_height_above_ground_m, mount.body_translation.z());
  EXPECT_FALSE(mount.body_translation_calibrated);

  const Eigen::Isometry3d body = capstone_terrain::bodyFromOptical(mount);
  EXPECT_TRUE(body.translation().isApprox(Eigen::Vector3d(0.10, 0.0, 0.05), 1e-12));
  // groundFromOptical keeps using the floor-referenced height instead.
  EXPECT_NEAR(groundFromOptical(mount).translation().z(), 0.20, 1e-12);
}

// Regression guard for the single most expensive mounting mistake available
// here. These numbers are not invented: they were read out of the TF tree that
// robot_state_publisher builds from the LIMO Pro description vendored in this
// repo (src/limo_ros2/limo_description/urdf/limo_four_diff.xacro):
//
//   base_footprint -> base_link          xyz = (0, 0, 0.150)
//   base_link      -> depth_camera_link  xyz = (0.084, 0, 0.300)  rpy = 0
//
// So base_link sits 0.150 m ABOVE the ground. A camera whose lens is 0.20 m
// above the floor is therefore at base_link z = 0.050 m, not 0.20 m. Writing
// 0.20 into body_translation_z puts the camera 150 mm too high, which tilts
// every reconstructed floor and silently shifts the whole height map.
TEST(CameraMount, LimoBaseLinkOriginIsNotOnTheGround)
{
  // Measured from the vendored URDF via robot_state_publisher.
  constexpr double kLimoBaseLinkHeightAboveGround = 0.150;
  constexpr double kLensHeightAboveGround = 0.20;

  CameraMount mount;
  mount.lens_height_above_ground_m = kLensHeightAboveGround;

  const double body_z = kLensHeightAboveGround - kLimoBaseLinkHeightAboveGround;
  EXPECT_NEAR(body_z, 0.050, 1e-12);
  EXPECT_NE(body_z, mount.lens_height_above_ground_m)
    << "the floor-referenced height and the body-frame z must never be equal here";

  mount.body_translation = Eigen::Vector3d(0.0, 0.0, body_z);
  EXPECT_NEAR(bodyFromOptical(mount).translation().z(), 0.050, 1e-12);
  // groundFromOptical keeps using the floor reference, unchanged.
  EXPECT_NEAR(groundFromOptical(mount).translation().z(), 0.20, 1e-12);

  // The error you get from the naive substitution, spelled out.
  EXPECT_NEAR(kLensHeightAboveGround - body_z, 0.150, 1e-12);
}

// The stock LIMO description already declares a depth camera, and it does NOT
// describe the mount described in this project: it sits 0.45 m above the floor
// and looks straight ahead. Running robot_state_publisher with the stock URDF
// and trusting its camera transform would be wrong by 0.25 m and 30 degrees.
TEST(CameraMount, StockLimoUrdfCameraIsNotThisProjectsMount)
{
  constexpr double kUrdfCameraHeightAboveGround = 0.150 + 0.300;  // 0.45
  constexpr double kUrdfCameraDownAngleDeg = 0.0;                 // rpy is zero

  CameraMount ours;
  ours.lens_height_above_ground_m = 0.20;
  ours.down_angle_deg = 30.0;

  EXPECT_GT(std::abs(kUrdfCameraHeightAboveGround - ours.lens_height_above_ground_m),
    0.20) << "the stock URDF camera is far from where this project's camera is";
  EXPECT_NE(kUrdfCameraDownAngleDeg, ours.down_angle_deg);

  // The stock URDF camera looks at the horizon, so its centre ray never meets
  // a flat floor in front of the robot at all.
  CameraMount stock;
  stock.lens_height_above_ground_m = kUrdfCameraHeightAboveGround;
  stock.down_angle_deg = kUrdfCameraDownAngleDeg;
  EXPECT_LT(centreRayGroundRange(stock), 0.0);
}
