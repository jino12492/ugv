# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Subscribe to sensor topics that are ALREADY running, and map the floor.

This launch starts NOTHING except our own mapper. It does not start the camera
driver, the LiDAR, the EKF, or the robot base, and it publishes no TF of its own
by default, because on a real robot the URDF/robot_state_publisher already owns
the camera mount transform.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    terrain_share = get_package_share_directory('capstone_terrain')
    bringup_share = get_package_share_directory('capstone_bringup')

    args = [
        DeclareLaunchArgument(
            'device_config',
            default_value=os.path.join(terrain_share, 'config', 'device_limo.yaml'),
            description='Device config with the REAL topics, frames and calibration. '
                        'The shipped default is a template full of UNKNOWN values.'),
        DeclareLaunchArgument('input_mode', default_value='depth',
                              description='depth | pointcloud'),
        DeclareLaunchArgument('accumulate', default_value='false'),
        DeclareLaunchArgument(
            'publish_mount_tf', default_value='false',
            description='Leave FALSE whenever robot_state_publisher already '
                        'publishes the camera mount transform. Two publishers '
                        'for the same TF edge corrupts the tree.'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    mapper = Node(
        package='capstone_terrain', executable='terrain_mapper',
        name='terrain_mapper', output='screen',
        parameters=[
            os.path.join(terrain_share, 'config', 'terrain_algorithm.yaml'),
            LaunchConfiguration('device_config'),
            {
                'input_mode': ParameterValue(
                    LaunchConfiguration('input_mode'), value_type=str),
                'accumulate': ParameterValue(
                    LaunchConfiguration('accumulate'), value_type=bool),
            },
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

    return LaunchDescription(args + [mapper, mount_tf, rviz])
