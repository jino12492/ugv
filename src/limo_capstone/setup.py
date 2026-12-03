import os
from glob import glob
from setuptools import setup

package_name = 'limo_capstone'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.lua')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@todo.todo',
    description='LIMO Pro Capstone Project - M1 Nodes',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'limo_perception = limo_capstone.limo_perception:main',
            'limo_follower = limo_capstone.limo_follower:main',
            'limo_obstacle_avoidance = limo_capstone.limo_obstacle_avoidance:main',
            'mock_route_adapter = limo_capstone.mock_route_adapter:main',
            'limo_trail_follower = limo_capstone.limo_trail_follower:main',
            'person_perception_gt = limo_capstone.person_perception_gt:main',
            'person_perception_rgbd = limo_capstone.person_perception_rgbd:main',
            'mission_manager = limo_capstone.mission_manager:main',
            'demo_recorder = limo_capstone.demo_recorder:main',
        ],
    },
)
