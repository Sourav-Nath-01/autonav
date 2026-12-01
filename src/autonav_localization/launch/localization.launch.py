"""Bring up the localization stack: map server, EKF and MCL.

    ros2 launch autonav_localization localization.launch.py
    ros2 launch autonav_localization localization.launch.py global_localization:=true

Expects a simulation (or a robot) already publishing /wheel/odom, /imu and /scan, so the
usual order is:

    bash scripts/run_sim.sh                                  # terminal 1
    ros2 launch autonav_localization localization.launch.py   # terminal 2

The TF chain this produces is  map -> odom -> base_footprint -> {lidar_link, imu_link}:
mcl owns the first hop, ekf_node the second, robot_state_publisher the rest.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('autonav_localization')
    default_map = os.path.join(
        get_package_share_directory('autonav_description'), 'maps', 'warehouse.yaml')
    tracking_params = os.path.join(pkg, 'params', 'localization.yaml')
    global_params = os.path.join(pkg, 'params', 'global_localization.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    global_localization = LaunchConfiguration('global_localization')

    # Global localization needs a much larger particle ceiling than pose tracking, so the
    # two cases ship as separate parameter files and the flag picks one. Passing
    # params_file:= explicitly still overrides this.
    default_params = PythonExpression(
        ["'", global_params, "' if '", global_localization, "'.lower() == 'true' else '",
         tracking_params, "'"])

    # One switch flips MCL between pose tracking and the kidnapped-robot demo.
    # The substitution resolves to a string, so declare the type or the bool parameter
    # is rejected at launch time.
    set_initial_pose = ParameterValue(
        PythonExpression(
            ["'false' if '", global_localization, "'.lower() == 'true' else 'true'"]),
        value_type=bool)

    common = [params_file, {'use_sim_time': use_sim_time}]

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Occupancy map YAML to localize against'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameter file for all three nodes'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Set false when running on real hardware'),
        DeclareLaunchArgument('global_localization', default_value='false',
                              description='Seed particles over all free space instead of '
                                          'around the configured initial pose'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='Set false to let raw wheel odometry own '
                                          'odom->base_footprint (the drift baseline)'),

        Node(
            package='autonav_localization', executable='map_server_node', name='map_server',
            parameters=common + [{'map_yaml': LaunchConfiguration('map')}],
            output='screen'),

        Node(
            package='autonav_localization', executable='ekf_node', name='ekf_localization',
            parameters=common,
            condition=IfCondition(LaunchConfiguration('ekf')),
            output='screen'),

        # Baseline for the comparison in docs/localization.md. With ekf:=false the same
        # node runs with the gyro effectively muted and the wheel rate fully trusted, so
        # the odom transform reproduces raw wheel-odometry drift -- including the ~12 %
        # turn error -- which is what the fused result is measured against.
        Node(
            package='autonav_localization', executable='ekf_node', name='ekf_localization',
            parameters=common + [{'gyro_variance': 1.0e6, 'wheel_angular_variance': 1.0e-6}],
            condition=UnlessCondition(LaunchConfiguration('ekf')),
            output='screen'),

        Node(
            package='autonav_localization', executable='mcl_node', name='mcl',
            parameters=common + [{'set_initial_pose': set_initial_pose}],
            output='screen'),
    ])
