"""Start Nav2 with the AutoNav planner and controller plugins.

    ros2 launch autonav_bringup navigation.launch.py

Assumes something is already publishing /scan, /map and the map -> odom -> base_footprint
transform chain -- i.e. the simulation and autonav_localization. Use autonav.launch.py to
bring up everything at once.

Only four Nav2 servers are started. amcl and nav2_map_server are deliberately left out:
localization and the map come from autonav_localization instead.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Lifecycle order matters: the costmaps owned by the planner and controller servers must be
# configured before the BT navigator starts asking them for plans.
NAV2_NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]


def generate_launch_description():
    pkg = get_package_share_directory("autonav_bringup")
    default_params = os.path.join(pkg, "params", "nav2_params.yaml")

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    log_level = LaunchConfiguration("log_level")

    common = {
        "parameters": [params_file, {"use_sim_time": use_sim_time}],
        "arguments": ["--ros-args", "--log-level", log_level],
        "output": "screen",
    }

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="Nav2 parameter file"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="info"),

        Node(package="nav2_controller", executable="controller_server",
             name="controller_server", **common),
        Node(package="nav2_planner", executable="planner_server",
             name="planner_server", **common),
        Node(package="nav2_behaviors", executable="behavior_server",
             name="behavior_server", **common),
        Node(package="nav2_bt_navigator", executable="bt_navigator",
             name="bt_navigator", **common),

        # autostart walks the four servers through configure + activate on launch, so no
        # manual lifecycle transitions are needed.
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_navigation", output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": NAV2_NODES,
                # If a server dies, bring the whole set down rather than leaving a
                # half-active stack that accepts goals it cannot execute.
                "bond_timeout": 10.0,
            }]),
    ])
