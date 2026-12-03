"""출발지 복귀 주행 묶음. mission_manager 가 지도 저장 직후에 실행한다.

    ros2 launch limo_capstone return_nav.launch.py map:=<저장한 지도 yaml>

하는 일
  1. 저장한 지도 파일을 다시 읽어 /saved_map 으로 내보낸다 (nav2 map_server).
  2. Nav2 경로 계획·주행 제어를 켠다. 전역 경로는 /saved_map 만 보고 짠다.
위치 추정은 따로 켜지 않는다. 계속 돌고 있는 Cartographer 의 map -> odom 을 쓴다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('limo_capstone')
    nav2_params = PathJoinSubstitution([pkg, 'config', LaunchConfiguration('params')])
    map_yaml = LaunchConfiguration('map')

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='saved_map_server', output='screen',
        parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml,
                     'topic_name': 'saved_map', 'frame_id': 'map'}])
    map_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_saved_map', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['saved_map_server']}])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': nav2_params}.items())

    return LaunchDescription([
        DeclareLaunchArgument('map', description='저장한 지도 yaml 경로'),
        DeclareLaunchArgument('params', default_value='nav2_return.yaml',
                              description='config/ 안의 Nav2 설정 파일 이름'),
        map_server, map_lifecycle, navigation,
    ])
