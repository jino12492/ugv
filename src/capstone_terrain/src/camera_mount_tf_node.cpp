// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
//
// Publishes the STATIC transform for the floor-facing camera mount, derived
// from the user-facing physical quantities (how far below the horizon the
// camera looks, and where the lens sits) rather than from a guessed RPY sign.
//
// Disabled by default in the live launch: on the real robot the URDF +
// robot_state_publisher already own this transform, and publishing it twice
// would corrupt TF.

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "capstone_terrain/camera_mount.hpp"

namespace capstone_terrain
{

class CameraMountTfNode : public rclcpp::Node
{
public:
  CameraMountTfNode()
  : rclcpp::Node("camera_mount_tf")
  {
    const std::string parent = declare_parameter<std::string>("parent_frame", "base_link");
    const std::string child =
      declare_parameter<std::string>("child_frame", "floor_camera_depth_optical_frame");

    CameraMount mount;
    // The user-facing value: 30 means "the centre ray points 30 degrees below
    // the horizon". It is NOT a ROS roll/pitch/yaw triple.
    mount.down_angle_deg = declare_parameter<double>("mount_down_angle_deg", 30.0);
    // Floor -> lens centre. Kept separate from the body-frame z on purpose.
    mount.lens_height_above_ground_m =
      declare_parameter<double>("lens_height_above_ground_m", 0.20);

    const double bx = declare_parameter<double>("body_translation_x", 0.0);
    const double by = declare_parameter<double>("body_translation_y", 0.0);
    const double bz = declare_parameter<double>("body_translation_z", 0.0);
    const bool calibrated = declare_parameter<bool>("body_translation_calibrated", false);
    mount.body_translation = Eigen::Vector3d(bx, by, bz);
    mount.body_translation_calibrated = calibrated;

    const Eigen::Isometry3d t = bodyFromOptical(mount);
    auto msg = tf2::eigenToTransform(t);
    msg.header.stamp = now();
    msg.header.frame_id = parent;
    msg.child_frame_id = child;

    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    broadcaster_->sendTransform(msg);

    const Eigen::Quaterniond q(t.linear());
    RCLCPP_INFO(
      get_logger(),
      "static TF %s -> %s : xyz=(%.4f, %.4f, %.4f) "
      "quat=(x=%.6f, y=%.6f, z=%.6f, w=%.6f) from down_angle=%.2f deg",
      parent.c_str(), child.c_str(), bx, by, bz, q.x(), q.y(), q.z(), q.w(),
      mount.down_angle_deg);
    RCLCPP_INFO(
      get_logger(),
      "centre ray meets a flat floor %.4f m ahead of the point below the lens "
      "(lens height %.3f m). This is the CENTRE ray only, not the observed area.",
      centreRayGroundRange(mount), mount.lens_height_above_ground_m);

    if (!calibrated) {
      RCLCPP_WARN(
        get_logger(),
        "body_translation_calibrated:=false -> the camera position in the robot "
        "body frame is UNCALIBRATED and must be measured on the real robot.");
    }
  }

private:
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

}  // namespace capstone_terrain

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<capstone_terrain::CameraMountTfNode>());
  rclcpp::shutdown();
  return 0;
}
