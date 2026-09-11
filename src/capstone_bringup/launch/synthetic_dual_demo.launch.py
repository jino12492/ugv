# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Two-camera synthetic demo: a floor camera and a forward person camera.

Both cameras feed ONE shared elevation map, which is the point: the floor
camera covers the near band and the forward camera covers further out, and
where their coverage overlaps a relative extrinsic error shows up as a fake
step in the map. That overlap is the calibration signal.

    ros2 launch capstone_bringup synthetic_dual_demo.launch.py rviz:=true

    # mimic a real sensor's 0.6 m minimum measuring distance
    ros2 launch capstone_bringup synthetic_dual_demo.launch.py min_depth_m:=0.6

    # inject a deliberate mounting error into the person camera to see what a
    # miscalibrated pair looks like
    ros2 launch capstone_bringup synthetic_dual_demo.launch.py \
        person_z_error_m:=0.03

No robot, no camera, no motion command.
"""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context, *_args, **_kwargs):
    terrain_share = get_package_share_directory('capstone_terrain')
    device_yaml = os.path.join(
        terrain_share, 'config', 'device_synthetic_dual.yaml')
    algorithm_yaml = os.path.join(
        terrain_share, 'config', 'terrain_algorithm.yaml')

    lc = LaunchConfiguration
    scene = lc('scene').perform(context)
    encoding = lc('depth_encoding').perform(context)
    noise = float(lc('depth_noise_std_m').perform(context))
    holes = float(lc('hole_fraction').perform(context))
    frames = int(lc('frames').perform(context))
    min_depth = float(lc('min_depth_m').perform(context))
    person_z_error = float(lc('person_z_error_m').perform(context))
    person_pitch_error = float(lc('person_pitch_error_deg').perform(context))
    enable_person_cam = lc('enable_person_camera').perform(context).lower() == 'true'

    nodes = []

    # --- mount transforms, one static publisher per camera ---
    nodes.append(
        Node(
            package='capstone_terrain', executable='camera_mount_tf',
            name='floor_camera_mount_tf', output='screen',
            parameters=[device_yaml],
        ))
    if enable_person_cam:
        # Two transforms for the person camera:
        #   *_true_optical_frame  - where the camera PHYSICALLY is. The scene
        #                           generator renders from this one.
        #   *_optical_frame       - where we BELIEVE it is. Stamped on the
        #                           published messages, so the mapper uses it.
        # Equal by default. person_z_error_m offsets the believed pose only,
        # which is precisely a mount MEASUREMENT error - the class of error the
        # overlap between the two cameras is supposed to reveal.
        nodes.append(
            Node(
                package='capstone_terrain', executable='camera_mount_tf',
                name='person_camera_true_mount_tf', output='screen',
                parameters=[
                    device_yaml,
                    {
                        'child_frame': 'person_camera_true_optical_frame',
                        'body_translation_z': 0.30,
                    },
                ],
                remappings=[],
            ))
        nodes.append(
            Node(
                package='capstone_terrain', executable='camera_mount_tf',
                name='person_camera_mount_tf', output='screen',
                parameters=[
                    device_yaml,
                    {
                        'body_translation_z': 0.30 + person_z_error,
                        'mount_down_angle_deg': 0.0 + person_pitch_error,
                    },
                ],
            ))

    # --- synthetic sources ---
    common = {
        'scene': scene,
        'depth_encoding': encoding,
        'depth_noise_std_m': noise,
        'hole_fraction': holes,
        'frames': frames,
    }
    nodes.append(
        Node(
            package='capstone_terrain', executable='synthetic_scene_publisher.py',
            name='floor_scene_publisher', output='screen',
            parameters=[dict(
                common,
                optical_frame='floor_camera_depth_optical_frame',
                depth_topic='/floor_camera/depth/image_raw',
                camera_info_topic='/floor_camera/depth/camera_info',
                pointcloud_topic='/floor_camera/depth/points',
                # Exactly one publisher for odom -> base_link.
                publish_odom_tf=True,
            )],
        ))
    if enable_person_cam:
        nodes.append(
            Node(
                package='capstone_terrain', executable='synthetic_scene_publisher.py',
                name='person_scene_publisher', output='screen',
                parameters=[dict(
                    common,
                    optical_frame='person_camera_depth_optical_frame',
                    depth_topic='/person_camera/depth/image_raw',
                    camera_info_topic='/person_camera/depth/camera_info',
                    pointcloud_topic='/person_camera/depth/points',
                    publish_odom_tf=False,
                    # Render from the TRUE pose, stamp with the BELIEVED frame.
                    render_frame='person_camera_true_optical_frame',
                    # A forward-looking camera needs to see further out.
                    max_render_range_m=5.0,
                )],
            ))

    # --- the shared map ---
    # The overrides go into a params file keyed by the NODE NAME, matching the
    # device config. launch_ros writes a plain dict under `/**` instead, and a
    # `/**` entry always loses to a node-name entry regardless of file order --
    # so a dict override of anything the device config already sets is silently
    # ignored. Writing our own file with the same key makes ordering decide,
    # and the later file wins.
    overrides = {
        'terrain_mapper': {
            'ros__parameters': {
                'floor.min_depth_m': min_depth,
                'person.min_depth_m': min_depth,
                'person.enabled': enable_person_cam,
            },
        },
    }
    fd, override_path = tempfile.mkstemp(
        prefix='capstone_dual_overrides_', suffix='.yaml')
    with os.fdopen(fd, 'w') as handle:
        yaml.safe_dump(overrides, handle)

    nodes.append(
        Node(
            package='capstone_terrain', executable='terrain_mapper',
            name='terrain_mapper', output='screen',
            parameters=[algorithm_yaml, device_yaml, override_path],
        ))

    nodes.append(
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=[
                '-d',
                os.path.join(
                    get_package_share_directory('capstone_bringup'),
                    'rviz', 'terrain.rviz')],
            condition=IfCondition(lc('rviz')),
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='step_up'),
        DeclareLaunchArgument('depth_encoding', default_value='32FC1'),
        DeclareLaunchArgument('depth_noise_std_m', default_value='0.0'),
        DeclareLaunchArgument('hole_fraction', default_value='0.0'),
        DeclareLaunchArgument('frames', default_value='0'),
        DeclareLaunchArgument(
            'min_depth_m', default_value='0.10',
            description='Raise to ~0.6 to mimic a real Astra-class minimum range.'),
        DeclareLaunchArgument(
            'person_pitch_error_deg', default_value='0.0',
            description='Injected mounting-ANGLE measurement error for the '
                        'person camera, in degrees below the horizon.'),
        DeclareLaunchArgument(
            'person_z_error_m', default_value='0.0',
            description='Injected mounting-measurement error for the person '
                        'camera, in metres. Used to demonstrate what a '
                        'miscalibrated pair looks like in the overlap.'),
        DeclareLaunchArgument('enable_person_camera', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
