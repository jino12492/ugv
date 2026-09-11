# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Replay a recorded bag through the terrain pipeline with a consistent clock.

`use_sim_time` is forced on for our node so that TF lookups use the bag clock.
Play the bag yourself with `--clock`, e.g.

    ros2 bag play <bag> --clock

Looping a bag makes time jump backwards; terrain_mapper detects that and clears
the map rather than mixing two passes together.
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
            default_value=os.path.join(terrain_share, 'config', 'device_limo.yaml')),
        DeclareLaunchArgument('input_mode', default_value='depth'),
        DeclareLaunchArgument('accumulate', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    mapper = Node(
        package='capstone_terrain', executable='terrain_mapper',
        name='terrain_mapper', output='screen',
        parameters=[
            os.path.join(terrain_share, 'config', 'terrain_algorithm.yaml'),
            LaunchConfiguration('device_config'),
            {
                'use_sim_time': True,
                'input_mode': ParameterValue(
                    LaunchConfiguration('input_mode'), value_type=str),
                'accumulate': ParameterValue(
                    LaunchConfiguration('accumulate'), value_type=bool),
            },
        ],
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', os.path.join(bringup_share, 'rviz', 'terrain.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [mapper, rviz])
