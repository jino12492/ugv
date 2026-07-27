import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('limo_person_following')
    follower_params = os.path.join(pkg_share, 'config', 'follower.yaml')
    topics_params = os.path.join(pkg_share, 'config', 'topics.yaml')

    return LaunchDescription([
        Node(
            package='limo_person_following',
            executable='person_follow_node',
            name='person_follow_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                follower_params,
                topics_params,
                {'dry_run': True},
                {'enable_motion': False}
            ]
        )
    ])
