# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Floor terrain mapping plus the OPTIONAL person module, in one launch.

The two halves are deliberately independent: the person module is off by
default, and turning it on (or having it fail) never stops the floor pipeline.
Nothing here starts the robot base or publishes a motion command.

    # synthetic source, floor pipeline only (default)
    ros2 launch capstone_bringup full_system.launch.py

    # real Astra camera, with the person module enabled too
    ros2 launch capstone_bringup full_system.launch.py \
        source:=astra enable_person_detection:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    bringup_share = get_package_share_directory('capstone_bringup')
    people_share = get_package_share_directory('capstone_people')

    args = [
        DeclareLaunchArgument(
            'source', default_value='synthetic',
            description='synthetic | astra | live'),
        DeclareLaunchArgument('scene', default_value='step_up',
                              description='synthetic source only'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('accumulate', default_value='false'),
        DeclareLaunchArgument(
            'enable_person_detection', default_value='false',
            description='Off by default: no camera and no weights are assumed.'),
        DeclareLaunchArgument('person_image_topic',
                              default_value='/person_camera/image_raw'),
    ]

    def _floor(name, condition_value, extra):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', name)),
            launch_arguments=[
                ('rviz', LaunchConfiguration('rviz')),
                ('accumulate', LaunchConfiguration('accumulate')),
            ] + extra,
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('source'), "' == '", condition_value, "'"])),
        )

    floor_synthetic = _floor(
        'synthetic_demo.launch.py', 'synthetic',
        [('scene', LaunchConfiguration('scene'))])
    floor_astra = _floor('limo_astra_terrain.launch.py', 'astra', [])
    floor_live = _floor('live_topics.launch.py', 'live', [])

    person = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(people_share, 'launch', 'person_detection.launch.py')),
        launch_arguments=[
            ('enable_person_detection',
             LaunchConfiguration('enable_person_detection')),
            ('image_topic', LaunchConfiguration('person_image_topic')),
        ],
    )

    return LaunchDescription(
        args + [floor_synthetic, floor_astra, floor_live, person])
