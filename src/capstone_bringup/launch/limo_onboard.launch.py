# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""On-robot terrain mapping. NOT RUN IN THIS MILESTONE.

This is the shape the on-robot launch is expected to take. It is intentionally
identical to live_topics except that it refuses to start until the device config
has been filled in, because the shipped LIMO template is all UNKNOWN.

It starts ONLY the mapper. Bringing up the chassis, the camera driver, the LiDAR
and the EKF stays the operator's explicit, separate decision.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *_args, **_kwargs):
    device_config = LaunchConfiguration('device_config').perform(context)
    terrain_share = get_package_share_directory('capstone_terrain')

    try:
        with open(device_config, 'r') as handle:
            body = handle.read()
    except OSError as exc:
        return [LogInfo(msg=f'ABORT: cannot read device_config {device_config}: {exc}')]

    if 'UNKNOWN_SET_ME' in body:
        return [LogInfo(msg=(
            f'ABORT: {device_config} still contains UNKNOWN_SET_ME placeholders. '
            'Measure the real topics, frames and camera mount on the robot first '
            '(see docs/limo_deployment.md). Refusing to run against guessed values.'))]

    return [
        Node(
            package='capstone_terrain', executable='terrain_mapper',
            name='terrain_mapper', output='screen',
            parameters=[
                os.path.join(terrain_share, 'config', 'terrain_algorithm.yaml'),
                device_config,
                {'accumulate': ParameterValue(
                    LaunchConfiguration('accumulate'), value_type=bool)},
            ],
        ),
    ]


def generate_launch_description():
    terrain_share = get_package_share_directory('capstone_terrain')
    return LaunchDescription([
        DeclareLaunchArgument(
            'device_config',
            default_value=os.path.join(terrain_share, 'config', 'device_limo.yaml')),
        DeclareLaunchArgument('accumulate', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
