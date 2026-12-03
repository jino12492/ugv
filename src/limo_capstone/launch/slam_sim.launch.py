import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from limo_capstone.sim_compat import cartographer_config_dir, cartographer_node_package

def generate_launch_description():
    pkg_capstone = get_package_share_directory('limo_capstone')
    pkg_limo_car = get_package_share_directory('limo_car')
    pkg_limo_desc = get_package_share_directory('limo_description')

    world_file = os.path.join(pkg_limo_car, 'worlds', 'slam_test.world')
    # conda 환경에서는 기본 설정 파일을 함께 모은 폴더로 바뀐다(sim_compat 참고)
    carto_config_dir = cartographer_config_dir(os.path.join(pkg_capstone, 'config'))
    rviz_config = os.path.join(pkg_limo_car, 'rviz', 'slam.rviz')

    # --- Robot State Publisher (URDF) ---
    import xacro
    xacro_file = os.path.join(pkg_limo_desc, 'urdf', 'limo_four_diff.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }]
    )

    # --- Gazebo (headless, with world) ---
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
        launch_arguments={
            'world': world_file,
            'gui': 'false'
        }.items()
    )

    # --- Spawn Robot ---
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'limo',
                   '-x', '0.0', '-y', '0.0', '-z', '0.05', '-Y', '0.0'],
        output='screen'
    )

    # --- Cartographer SLAM ---
    cartographer_node = Node(
        package=cartographer_node_package(),
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        # IMU 플러그인은 /imu/data 로 내보낸다. 이 연결이 없으면 Cartographer 가
        # 'Queue waiting for data: (0, imu)' 에서 멈춰 지도가 만들어지지 않는다.
        remappings=[('odom', '/odometry'), ('imu', '/imu/data')],
        arguments=[
            '-configuration_directory', carto_config_dir,
            '-configuration_basename', 'limo_slam_sim.lua'
        ]
    )

    # --- Occupancy Grid (map visualization) ---
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    # --- RViz2 ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        robot_state_pub,
        gazebo,
        spawn_entity,
        cartographer_node,
        occupancy_grid_node,
        rviz_node,
    ])
