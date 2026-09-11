# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Terrain mapping from the LIMO Pro's real Astra RGB-D camera.

Scope guard: this launch NEVER starts the robot base, the LiDAR, the EKF, or
any teleop, and it publishes no motion command. At most it starts the camera
driver, and even that is opt-in.

Typical use on the robot (two steps, so the camera can be verified alone):

    # 1) camera only, then check it
    ros2 launch astra_camera dabai.launch.py
    ros2 run capstone_bringup limo_camera_check.py

    # 2) terrain mapping against the already-running camera
    ros2 launch capstone_bringup limo_astra_terrain.launch.py

Or start the camera from here as well:

    ros2 launch capstone_bringup limo_astra_terrain.launch.py start_camera:=true

The camera mount TF is OFF by default. Turn it on only if nothing else
publishes base_link -> <depth optical frame>; two publishers on one TF edge
corrupts the tree. The vendored Astra params ship `publish_tf: False`, so on a
bare camera bringup you will probably need `publish_mount_tf:=true`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    terrain_share = get_package_share_directory('capstone_terrain')
    bringup_share = get_package_share_directory('capstone_bringup')

    args = [
        DeclareLaunchArgument(
            'device_config',
            default_value=os.path.join(
                terrain_share, 'config', 'device_limo_astra.yaml'),
            description='Astra device config. Values come from the vendored '
                        'driver source and are still UNVERIFIED on hardware.'),
        DeclareLaunchArgument(
            'start_camera', default_value='false',
            description='Also start the Astra driver from this launch.'),
        DeclareLaunchArgument(
            'camera_launch', default_value='dabai.launch.py',
            description='Which astra_camera launch matches YOUR unit: '
                        'dabai.launch.py | dabai_pro.launch.py | '
                        'dabai_dcw.launch.py | dabai_dw.launch.py | '
                        'astra_mini.launch.py. The LIMO Pro model is UNKNOWN '
                        'here - pick the one for the camera you actually have.'),
        DeclareLaunchArgument(
            'publish_mount_tf', default_value='false',
            description='Publish base_link -> depth optical frame ourselves. '
                        'Leave false if robot_state_publisher already does.'),
        DeclareLaunchArgument('accumulate', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('astra_camera'), 'launch']),
            '/', LaunchConfiguration('camera_launch'),
        ]),
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    mapper = Node(
        package='capstone_terrain', executable='terrain_mapper',
        name='terrain_mapper', output='screen',
        parameters=[
            os.path.join(terrain_share, 'config', 'terrain_algorithm.yaml'),
            LaunchConfiguration('device_config'),
            {'accumulate': ParameterValue(
                LaunchConfiguration('accumulate'), value_type=bool)},
        ],
    )

    mount_tf = Node(
        package='capstone_terrain', executable='camera_mount_tf',
        name='camera_mount_tf', output='screen',
        parameters=[LaunchConfiguration('device_config')],
        condition=IfCondition(LaunchConfiguration('publish_mount_tf')),
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', os.path.join(bringup_share, 'rviz', 'terrain.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    banner = LogInfo(msg=(
        'terrain mapping from a REAL camera. The mount calibration and the '
        'robot footprint are NOT validated, so /terrain/traversability is a '
        'development-grade geometric result, not a safety decision. '
        'Run limo_camera_check.py first if you have not.'))

    return LaunchDescription(args + [banner, camera, mount_tf, mapper, rviz])
