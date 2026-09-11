from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'capstone_people'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wlsgur0317',
    maintainer_email='wlsgur0317@chungbuk.ac.kr',
    description=(
        'Optional, independently-launchable RGB person-detection module. '
        'Never required by the terrain/floor pipeline. Unvalidated by '
        'default (no camera or model weights available).'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'person_detector = capstone_people.person_detector:main',
            'synthetic_image_publisher = capstone_people.synthetic_image_publisher:main',
        ],
    },
)
