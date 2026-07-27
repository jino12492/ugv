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
        ],
    },
)
