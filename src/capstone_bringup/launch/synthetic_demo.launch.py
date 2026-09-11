# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Laptop-only demo: synthetic depth -> TF -> elevation map -> traversability.

No robot, no camera and no motion command is involved. This launch deliberately
starts the ``camera_mount_tf`` node, which is correct HERE because nothing else
publishes that transform in the synthetic world.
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

    algorithm_yaml = os.path.join(terrain_share, 'config', 'terrain_algorithm.yaml')
    device_yaml = os.path.join(terrain_share, 'config', 'device_synthetic.yaml')
    rviz_config = os.path.join(bringup_share, 'rviz', 'terrain.rviz')

    args = [
        DeclareLaunchArgument(
            'scene', default_value='step_up',
            description='flat | ramp | step_up | drop_off | post | occluded'),
        DeclareLaunchArgument('depth_encoding', default_value='32FC1',
                              description='32FC1 (metres) or 16UC1 (millimetres)'),
        DeclareLaunchArgument('depth_noise_std_m', default_value='0.0'),
        DeclareLaunchArgument('hole_fraction', default_value='0.0'),
        DeclareLaunchArgument('accumulate', default_value='false'),
        DeclareLaunchArgument(
            'motion', default_value='static',
            description='static | forward (fake odometry, synthetic only)'),
        DeclareLaunchArgument('forward_speed_mps', default_value='0.0'),
        DeclareLaunchArgument('frames', default_value='0',
                              description='0 = run forever'),
        DeclareLaunchArgument(
            'input_mode', default_value='depth',
            description='depth | pointcloud - which mapper input path to exercise'),
        DeclareLaunchArgument(
            'publish_pointcloud', default_value='false',
            description='Also publish the scene as /camera/depth/points. '
                        'Required when input_mode:=pointcloud.'),
        DeclareLaunchArgument(
            'step_height_m', default_value='0.06',
            description='step_up / feature size, for characterisation sweeps'),
        DeclareLaunchArgument('ramp_slope_deg', default_value='15.0'),
        DeclareLaunchArgument('drop_depth_m', default_value='0.10'),
        DeclareLaunchArgument('post_height_m', default_value='0.12'),
        DeclareLaunchArgument('post_width_m', default_value='0.06'),
        DeclareLaunchArgument(
            'map_resolution', default_value='0.05',
            description='metres per cell; smaller resolves finer features but '
                        'gives each cell fewer points'),
        DeclareLaunchArgument('min_depth_m', default_value='0.10'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    mount_tf = Node(
        package='capstone_terrain', executable='camera_mount_tf',
        name='camera_mount_tf', output='screen',
        parameters=[device_yaml],
    )

    scene_pub = Node(
        package='capstone_terrain', executable='synthetic_scene_publisher.py',
        name='synthetic_scene_publisher', output='screen',
        parameters=[{
            # Explicit value_type everywhere: a bare LaunchConfiguration is
            # YAML-parsed, which silently turns '0' into an int and 'null' into
            # None and then fails deep inside the node.
            'scene': ParameterValue(LaunchConfiguration('scene'), value_type=str),
            'depth_encoding': ParameterValue(
                LaunchConfiguration('depth_encoding'), value_type=str),
            'depth_noise_std_m': ParameterValue(
                LaunchConfiguration('depth_noise_std_m'), value_type=float),
            'hole_fraction': ParameterValue(
                LaunchConfiguration('hole_fraction'), value_type=float),
            'motion': ParameterValue(LaunchConfiguration('motion'), value_type=str),
            'forward_speed_mps': ParameterValue(
                LaunchConfiguration('forward_speed_mps'), value_type=float),
            'frames': ParameterValue(LaunchConfiguration('frames'), value_type=int),
            'publish_pointcloud': ParameterValue(
                LaunchConfiguration('publish_pointcloud'), value_type=bool),
            'step_height_m': ParameterValue(
                LaunchConfiguration('step_height_m'), value_type=float),
            'ramp_slope_deg': ParameterValue(
                LaunchConfiguration('ramp_slope_deg'), value_type=float),
            'drop_depth_m': ParameterValue(
                LaunchConfiguration('drop_depth_m'), value_type=float),
            'post_height_m': ParameterValue(
                LaunchConfiguration('post_height_m'), value_type=float),
            'post_width_m': ParameterValue(
                LaunchConfiguration('post_width_m'), value_type=float),
        }],
    )

    mapper = Node(
        package='capstone_terrain', executable='terrain_mapper',
        name='terrain_mapper', output='screen',
        parameters=[
            algorithm_yaml,
            device_yaml,
            {
                'accumulate': ParameterValue(
                    LaunchConfiguration('accumulate'), value_type=bool),
                'input_mode': ParameterValue(
                    LaunchConfiguration('input_mode'), value_type=str),
                'map.resolution': ParameterValue(
                    LaunchConfiguration('map_resolution'), value_type=float),
                'min_depth_m': ParameterValue(
                    LaunchConfiguration('min_depth_m'), value_type=float),
            },
        ],
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [mount_tf, scene_pub, mapper, rviz])
