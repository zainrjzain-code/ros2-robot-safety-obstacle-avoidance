import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_safety_system'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zain',
    maintainer_email='zainrjzain@users.noreply.github.com',
    description='Direction-aware ROS 2 Humble robot safety and LiDAR obstacle avoidance nodes',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_detector = robot_safety_system.obstacle_detector:main',
            'safety_controller = robot_safety_system.safety_controller:main',
            'safety_status_reporter = robot_safety_system.safety_status_reporter:main',
            'arrow_teleop = robot_safety_system.arrow_teleop:main',
        ],
    },
)
