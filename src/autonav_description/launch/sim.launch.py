"""Start Gazebo with the warehouse world, spawn the AutoNav robot and bridge its topics to ROS 2.

    ros2 launch autonav_description sim.launch.py                  # Gazebo GUI + RViz
    ros2 launch autonav_description sim.launch.py headless:=true   # server only (tests, CI)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _gazebo(context):
    world = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    # -r: start running immediately. Headless still needs rendering for the GPU LiDAR.
    gz_args = f'-r -s --headless-rendering {world}' if headless else f'-r {world}'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )]


def generate_launch_description():
    pkg = get_package_share_directory('autonav_description')
    xacro_file = os.path.join(pkg, 'urdf', 'autonav_robot.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file,
                 ' wheel_separation_error:=', LaunchConfiguration('wheel_separation_error')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'warehouse.sdf')),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run the Gazebo server without the GUI'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='1.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('wheel_separation_error', default_value='0.04',
                              description='Odometry calibration error (fraction of wheel base)'),

        # Gazebo and RViz are Qt apps; XWayland is more reliable than native Wayland for both.
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),

        OpaqueFunction(function=_gazebo),

        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen'),

        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', 'autonav', '-topic', 'robot_description',
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                       '-z', '0.01', '-Y', LaunchConfiguration('yaw')]),

        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml'),
                         'use_sim_time': True}]),

        Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(pkg, 'rviz', 'sim.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
