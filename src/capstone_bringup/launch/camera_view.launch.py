# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Just look at the cameras: RGB image, depth image and depth point cloud.

No mapping, no terrain analysis, no motion command. Use this to answer
"is the camera actually producing data, and does it look sane?" before
touching the terrain pipeline.

    # against a camera driver you already started
    ros2 launch capstone_bringup camera_view.launch.py

    # start the driver from here too (pick the launch for YOUR unit)
    ros2 launch capstone_bringup camera_view.launch.py \
        start_camera:=true camera_launch:=dabai.launch.py

If the panels stay empty, the cause is almost always one of:
  * the driver is not running, or the topic namespace differs
  * QoS: the driver publishes BEST_EFFORT (this config already matches)
  * fixed_frame does not exist in TF, which blanks the 3D view only
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = get_package_share_directory('capstone_bringup')

    args = [
        DeclareLaunchArgument('start_camera', default_value='false'),
        DeclareLaunchArgument(
            'camera_launch', default_value='dabai.launch.py',
            description='dabai.launch.py | dabai_pro.launch.py | '
                        'dabai_dcw.launch.py | dabai_dw.launch.py | '
                        'astra_mini.launch.py'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(bringup_share, 'rviz', 'cameras.rviz')),
    ]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('astra_camera'), 'launch']),
            '/', LaunchConfiguration('camera_launch'),
        ]),
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
    )

    return LaunchDescription(args + [camera, rviz])
