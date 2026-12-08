"""Launch all three ROS 2 Robot Safety System nodes with shared YAML parameters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('robot_safety_system')
    default_params_file = os.path.join(pkg_share, 'config', 'safety_params.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to the YAML parameter file for the safety system nodes',
    )

    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        params_file_arg,
        Node(
            package='robot_safety_system',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='robot_safety_system',
            executable='safety_controller',
            name='safety_controller',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='robot_safety_system',
            executable='safety_status_reporter',
            name='safety_status_reporter',
            output='screen',
        ),
    ])
