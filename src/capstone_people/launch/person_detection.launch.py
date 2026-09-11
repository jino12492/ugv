# Copyright 2026 wlsgur0317
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Standalone launch file for the optional person_detector node.

This launches ONLY the person_detector node. It does not launch any
camera driver, and by default detection is disabled -- the node will
start, stay alive, and publish DISABLED diagnostics with no camera
connected.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    enable_person_detection_arg = DeclareLaunchArgument(
        'enable_person_detection',
        default_value='false',
        description='Enable RGB person detection (default disabled).',
    )
    enable_person_range_arg = DeclareLaunchArgument(
        'enable_person_range',
        default_value='false',
        description='Estimate a 3D person position from an aligned depth '
                    'stream. Requires an RGB-D person camera. The result is '
                    'RANGE_NOT_VALIDATED until checked on real hardware.')
    depth_topic_arg = DeclareLaunchArgument(
        'depth_topic',
        default_value='/person_camera/depth/image_raw')
    depth_info_topic_arg = DeclareLaunchArgument(
        'depth_camera_info_topic',
        default_value='/person_camera/depth/camera_info')
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/person_camera/image_raw',
        description='sensor_msgs/Image topic to subscribe to.',
    )
    backend_arg = DeclareLaunchArgument(
        'backend',
        default_value='null',
        description="Detector backend: 'null' or 'onnx'.",
    )
    weights_path_arg = DeclareLaunchArgument(
        'weights_path',
        default_value='',
        description='Path to ONNX weights (only used by the onnx backend).',
    )
    score_threshold_arg = DeclareLaunchArgument(
        'score_threshold',
        default_value='0.5',
        description='Minimum detection score to publish.',
    )
    input_qos_arg = DeclareLaunchArgument(
        'input_qos',
        default_value='sensor',
        description="Input image QoS: 'sensor' or 'reliable'.",
    )

    person_detector_node = Node(
        package='capstone_people',
        executable='person_detector',
        name='person_detector',
        output='screen',
        parameters=[{
            'enable_person_detection': ParameterValue(
                LaunchConfiguration('enable_person_detection'),
                value_type=bool),
            'image_topic': ParameterValue(
                LaunchConfiguration('image_topic'), value_type=str),
            'enable_person_range': ParameterValue(
                LaunchConfiguration('enable_person_range'), value_type=bool),
            'depth_topic': ParameterValue(
                LaunchConfiguration('depth_topic'), value_type=str),
            'depth_camera_info_topic': ParameterValue(
                LaunchConfiguration('depth_camera_info_topic'), value_type=str),
            'backend': ParameterValue(
                LaunchConfiguration('backend'), value_type=str),
            'weights_path': ParameterValue(
                LaunchConfiguration('weights_path'), value_type=str),
            'score_threshold': ParameterValue(
                LaunchConfiguration('score_threshold'), value_type=float),
            'input_qos': ParameterValue(
                LaunchConfiguration('input_qos'), value_type=str),
        }],
    )

    return LaunchDescription([
        enable_person_detection_arg,
        image_topic_arg,
        enable_person_range_arg,
        depth_topic_arg,
        depth_info_topic_arg,
        backend_arg,
        weights_path_arg,
        score_threshold_arg,
        input_qos_arg,
        person_detector_node,
    ])
