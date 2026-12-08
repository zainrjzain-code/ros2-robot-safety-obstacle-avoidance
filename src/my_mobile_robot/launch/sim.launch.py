import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('my_mobile_robot')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(pkg_share, 'worlds', 'practice_road.world')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')

    # Launch arguments
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Full path to the existing Gazebo Classic road world file'
    )
    spawn_x_arg = DeclareLaunchArgument('x', default_value='-10.0', description='Spawn X (m)')
    spawn_y_arg = DeclareLaunchArgument('y', default_value='-1.75', description='Spawn Y (m)')
    spawn_z_arg = DeclareLaunchArgument('z', default_value='0.15',  description='Spawn Z (m)')
    spawn_yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn Yaw (rad)')
    enable_depth_arg = DeclareLaunchArgument(
        'enable_depth_camera',
        default_value='false',
        description='Set to true to enable the optional depth camera sensor'
    )

    # Process Xacro -> URDF string
    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' enable_depth_camera:=', LaunchConfiguration('enable_depth_camera')
        ]),
        value_type=str
    )

    # 1. Start Gazebo Classic with the existing road world (loads gazebo_ros factory/init plugins)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'false',
        }.items()
    )

    # 2. Publish robot kinematic TF tree from URDF + /joint_states
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }]
    )

    # 3. Spawn the robot into Gazebo Classic from /robot_description
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_my_mobile_robot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'my_mobile_robot',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ]
    )

    return LaunchDescription([
        world_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        enable_depth_arg,
        gazebo,
        robot_state_publisher,
        spawn_entity,
    ])
