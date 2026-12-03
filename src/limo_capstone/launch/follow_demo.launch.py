"""시뮬레이션 시연: 사람 추종 -> 지도 작성 -> 지도 저장 -> 저장한 지도로 출발지 복귀.

    ros2 launch limo_capstone follow_demo.launch.py

주요 인자
    gui:=true|false           Gazebo 화면
    rviz:=true|false          RViz 화면
    perception:=gt|rgbd       사람 위치를 어디서 얻나 (gt: Gazebo 실제 위치, rgbd: 카메라 인식)
    follower:=trail|direct    trail: 사람이 지나간 길을 따라감(limo_trail_follower)
                              direct: 사람 쪽으로 곧장 감(기존 limo_follower, 모퉁이에서 장애물에 부딪힘)
    auto_return:=true|false   사람이 멈추면 자동으로 복귀할지. false 면 아래 명령을 기다린다.
                              ros2 topic pub --once /mission/command std_msgs/msg/String "data: return"
    output_dir:=<폴더>        지도·영상·기록이 저장될 곳
    camera_pitch:=<rad>       카메라를 위로 든 각도
    world:=follow_demo|follow_demo_terrain|follow_course   평지 방 / 낮은 언덕 방 / 4x16 m 복도 + 오르막 + 고원
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from limo_capstone.sim_compat import cartographer_config_dir, cartographer_node_package


def generate_launch_description():
    pkg = get_package_share_directory('limo_capstone')
    world = PathJoinSubstitution([pkg, 'worlds', [LaunchConfiguration('world'), '.world']])
    xacro_file = os.path.join(pkg, 'urdf', 'limo_follow_sim.xacro')
    params = os.path.join(pkg, 'config', 'follow_demo.yaml')
    carto_dir = cartographer_config_dir(os.path.join(pkg, 'config'))
    sim = {'use_sim_time': True}

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    record = LaunchConfiguration('record')
    output_dir = LaunchConfiguration('output_dir')
    camera_pitch = LaunchConfiguration('camera_pitch')

    args = [
        DeclareLaunchArgument('world', default_value='follow_demo',
                              choices=['follow_demo', 'follow_demo_terrain', 'follow_course']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('perception', default_value='gt', choices=['gt', 'rgbd']),
        DeclareLaunchArgument('follower', default_value='trail', choices=['trail', 'direct']),
        DeclareLaunchArgument('auto_return', default_value='true'),
        # 카메라를 조금 들어야 1.5 m 거리에서 사람 상체가 화면에 들어온다
        DeclareLaunchArgument('camera_pitch', default_value='0.2'),
        DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/limo_mission')),
    ]

    robot_desc = ParameterValue(
        Command(['xacro ', xacro_file, ' camera_pitch:=', camera_pitch]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world, 'gui': gui}.items())

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_desc}, sim]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-topic', 'robot_description', '-entity', 'limo',
                        '-x', '0.0', '-y', '0.0', '-z', '0.05', '-Y', '0.0']),

        # --- 지도 작성 (팀의 Cartographer 설정 그대로) ---
        Node(package=cartographer_node_package(), executable='cartographer_node',
             name='cartographer_node', output='screen', parameters=[sim],
             remappings=[('odom', '/odometry'), ('imu', '/imu/data')],
             arguments=['-configuration_directory', carto_dir,
                        '-configuration_basename', PythonExpression([
                            "'limo_slam_course.lua' if '", LaunchConfiguration('world'),
                            "' == 'follow_course' else 'limo_slam_sim.lua'"])]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen', parameters=[sim],
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']),

        # --- 사람 위치: 둘 중 하나 ---
        Node(package='limo_capstone', executable='person_perception_gt', output='screen',
             parameters=[params, sim],
             condition=LaunchConfigurationEquals('perception', 'gt')),
        Node(package='limo_capstone', executable='person_perception_rgbd', output='screen',
             parameters=[params, sim, {'camera_pitch': ParameterValue(camera_pitch, value_type=float)}],
             condition=LaunchConfigurationEquals('perception', 'rgbd')),

        # --- 추종 제어(둘 중 하나)와 비상 정지 ---
        Node(package='limo_capstone', executable='limo_follower', name='limo_follower',
             output='screen', parameters=[params, sim],
             condition=LaunchConfigurationEquals('follower', 'direct')),
        Node(package='limo_capstone', executable='limo_trail_follower', name='limo_trail_follower',
             output='screen', parameters=[params, sim],
             condition=LaunchConfigurationEquals('follower', 'trail')),
        Node(package='limo_capstone', executable='limo_obstacle_avoidance',
             name='limo_obstacle_avoidance', output='screen', parameters=[params, sim]),

        # --- 임무 상태 관리: 추종 -> 지도 저장 -> 복귀 ---
        Node(package='limo_capstone', executable='mission_manager', output='screen',
             parameters=[params, sim, {
                 'output_dir': output_dir,
                 'return_params': PythonExpression([
                     "'nav2_return_course.yaml' if '", LaunchConfiguration('world'),
                     "' == 'follow_course' else 'nav2_return.yaml'"]),
                 'auto_return': ParameterValue(LaunchConfiguration('auto_return'), value_type=bool)}]),

        # 영상 오른쪽 아래 칸: rgbd 면 검출 상자가 그려진 영상, gt 면 카메라 원본
        Node(package='limo_capstone', executable='demo_recorder', output='screen',
             parameters=[params, sim, {'output_dir': output_dir,
                                       'camera_topic': '/m1/person_debug'}],
             condition=IfCondition(PythonExpression([
                 "'", record, "' == 'true' and '", LaunchConfiguration('perception'), "' == 'rgbd'"]))),
        Node(package='limo_capstone', executable='demo_recorder', output='screen',
             parameters=[params, sim, {'output_dir': output_dir}],
             condition=IfCondition(PythonExpression([
                 "'", record, "' == 'true' and '", LaunchConfiguration('perception'), "' == 'gt'"]))),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(pkg, 'rviz', 'follow_demo.rviz')],
             parameters=[sim], condition=IfCondition(rviz)),
    ]
    return LaunchDescription(args + [gazebo] + nodes)
