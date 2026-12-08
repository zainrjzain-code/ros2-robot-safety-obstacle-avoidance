"""Launch file for the three core ROS 2 robot safety nodes."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_safety_system',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
        ),
        Node(
            package='robot_safety_system',
            executable='safety_controller',
            name='safety_controller',
            output='screen',
        ),
        Node(
            package='robot_safety_system',
            executable='safety_status_reporter',
            name='safety_status_reporter',
            output='screen',
        ),
    ])
