"""The whole AutoNav stack in one command: simulation, localization and navigation.

    ros2 launch autonav_bringup autonav.launch.py                   # headless, no RViz
    ros2 launch autonav_bringup autonav.launch.py rviz:=true        # add RViz (~350 MB)
    ros2 launch autonav_bringup autonav.launch.py gui:=true rviz:=true   # full visuals

Then send a goal, either by clicking "2D Goal Pose" in RViz or from the command line:

    ros2 run autonav_bringup measure_navigation.py

The defaults are headless on purpose. This project is developed on a 5.7 GB laptop where
Gazebo's GUI plus an editor overcommits memory and the kernel OOM-kills the editor; see
scripts/run_sim.sh. Gazebo headless plus localization plus Nav2 fits in about 1.7 GB.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("autonav_bringup")
    description = get_package_share_directory("autonav_description")
    localization = get_package_share_directory("autonav_localization")

    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    gui = LaunchConfiguration("gui")

    # sim.launch.py takes `headless`, which is the inverse of this file's `gui`.
    headless = PythonExpression(
        ["'false' if '", gui, "'.lower() == 'true' else 'true'"])

    def include(path, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments=[(k, v) for k, v in arguments.items()])

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("gui", default_value="false",
                              description="Show the Gazebo 3D window (~1.2 GB extra)"),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="Show RViz (~350 MB extra)"),
        DeclareLaunchArgument("global_localization", default_value="false",
                              description="Start MCL with no initial pose guess"),

        include(os.path.join(description, "launch", "sim.launch.py"),
                headless=headless, rviz="false"),

        # The localizers need the simulated clock and a first scan before they are useful,
        # and Nav2's costmaps need the TF chain the localizers publish. Staggering the
        # three groups avoids a burst of start-up warnings on a slow laptop -- and on this
        # one, three heavy process groups starting at once is what triggers swapping.
        TimerAction(period=6.0, actions=[
            include(os.path.join(localization, "launch", "localization.launch.py"),
                    use_sim_time=use_sim_time,
                    global_localization=LaunchConfiguration("global_localization")),
        ]),

        TimerAction(period=14.0, actions=[
            include(os.path.join(bringup, "launch", "navigation.launch.py"),
                    use_sim_time=use_sim_time),
        ]),

        Node(
            package="rviz2", executable="rviz2", name="rviz2", output="log",
            arguments=["-d", os.path.join(bringup, "rviz", "autonav.rviz")],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(rviz)),
    ])
