import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('limo_capstone'),
        'config',
        'sim.yaml' # For real hardware, rename or adjust parameters in real.yaml
    )

    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('wego'), 'launch', 'teleop_launch.py')]),
    )

    perception_node = Node(
        package='limo_capstone',
        executable='limo_perception',
        name='limo_perception',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    follower_node = Node(
        package='limo_capstone',
        executable='limo_follower',
        name='limo_follower',
        output='screen',
        parameters=[config, {'use_sim_time': False}]
    )

    obstacle_node = Node(
        package='limo_capstone',
        executable='limo_obstacle_avoidance',
        name='limo_obstacle_avoidance',
        output='screen',
        parameters=[config, {'use_sim_time': False}]
    )

    adapter_node = Node(
        package='limo_capstone',
        executable='mock_route_adapter',
        name='mock_route_adapter',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    return LaunchDescription([
        hardware_launch,
        perception_node,
        follower_node,
        obstacle_node,
        adapter_node
    ])
