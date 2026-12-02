"""Static checks on the bringup launch files and Nav2 parameters.

These catch the mistakes that otherwise only surface as a bringup that comes up "healthy"
and then refuses to plan: a renamed plugin, a parameter block keyed to the wrong node name,
or a launch file that no longer builds a LaunchDescription at all.

Nothing here starts a ROS graph, so it runs in CI in under a second.
"""
import importlib.util
import os
import xml.etree.ElementTree as ElementTree

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

BRINGUP = get_package_share_directory("autonav_bringup")
PARAMS_PATH = os.path.join(BRINGUP, "params", "nav2_params.yaml")
LAUNCH_FILES = ["navigation.launch.py", "autonav.launch.py"]

# The nodes navigation.launch.py starts; each needs a matching parameter block, because a
# typo in a node name means the node silently runs on defaults instead of our config.
EXPECTED_PARAM_KEYS = [
    "planner_server",
    "controller_server",
    "behavior_server",
    "bt_navigator",
    "global_costmap",
    "local_costmap",
]


def load_launch_module(name):
    path = os.path.join(BRINGUP, "launch", name)
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def params():
    with open(PARAMS_PATH) as handle:
        return yaml.safe_load(handle)


@pytest.fixture(scope="module")
def declared_plugins():
    """Plugin names declared in autonav_nav2_plugins/plugins.xml."""
    plugins_xml = os.path.join(
        get_package_share_directory("autonav_nav2_plugins"), "plugins.xml")
    root = ElementTree.parse(plugins_xml).getroot()
    return {element.get("name") for element in root.iter("class")}


@pytest.mark.parametrize("launch_file", LAUNCH_FILES)
def test_launch_file_builds_a_description(launch_file):
    module = load_launch_module(launch_file)
    description = module.generate_launch_description()
    assert description is not None
    assert description.entities, f"{launch_file} produced no launch entities"


def test_every_launched_node_has_a_parameter_block(params):
    for key in EXPECTED_PARAM_KEYS:
        assert key in params, f"nav2_params.yaml has no '{key}' block"


def test_planner_and_controller_are_our_plugins(params, declared_plugins):
    planner = params["planner_server"]["ros__parameters"]["GridBased"]["plugin"]
    controller = params["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]

    assert planner == "autonav_nav2_plugins/AStarGlobalPlanner"
    assert controller == "autonav_nav2_plugins/PurePursuitController"
    # The names must match plugins.xml exactly or pluginlib will not find them.
    assert planner in declared_plugins, f"{planner} is not declared in plugins.xml"
    assert controller in declared_plugins, f"{controller} is not declared in plugins.xml"


def test_plugin_names_are_listed_in_their_plugin_lists(params):
    assert params["planner_server"]["ros__parameters"]["planner_plugins"] == ["GridBased"]
    assert params["controller_server"]["ros__parameters"]["controller_plugins"] == ["FollowPath"]


def test_localization_is_not_duplicated_by_nav2(params):
    # amcl and nav2_map_server would fight autonav_localization for map -> odom and /map.
    assert "amcl" not in params
    assert "map_server" not in params


def test_cmd_vel_stays_unstamped(params):
    # The Gazebo bridge maps /cmd_vel as geometry_msgs/Twist; a stamped command would be
    # published onto a topic nothing is listening to and the robot would never move.
    for node in ("controller_server", "behavior_server"):
        assert params[node]["ros__parameters"]["enable_stamped_cmd_vel"] is False


def test_frames_are_consistent_with_the_localization_stack(params):
    # mcl_node owns map -> odom and ekf_node owns odom -> base_footprint, so every consumer
    # must agree on those frame names.
    assert params["global_costmap"]["global_costmap"]["ros__parameters"]["global_frame"] == "map"
    # The local costmap must be anchored in odom so it stays smooth across MCL corrections.
    assert params["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"] == "odom"
    for key in ("global_costmap", "local_costmap"):
        assert params[key][key]["ros__parameters"]["robot_base_frame"] == "base_footprint"
    assert params["bt_navigator"]["ros__parameters"]["robot_base_frame"] == "base_footprint"


def test_bt_navigator_uses_the_filtered_odometry(params):
    # Raw wheel odometry drifts metres per lap; the EKF output is the whole point.
    assert params["bt_navigator"]["ros__parameters"]["odom_topic"] == "/odometry/filtered"


def test_robot_radius_covers_the_actual_footprint(params):
    # Chassis 0.40 x 0.30 offset -0.07 in x, wheels out to +/-0.195 => circumscribed ~0.333 m.
    for key in ("global_costmap", "local_costmap"):
        radius = params[key][key]["ros__parameters"]["robot_radius"]
        assert radius >= 0.333, f"{key} robot_radius {radius} is inside the real footprint"


def test_static_layer_expects_a_latched_map(params):
    # autonav_localization's map_server publishes /map transient-local, once.
    static_layer = params["global_costmap"]["global_costmap"]["ros__parameters"]["static_layer"]
    assert static_layer["map_subscribe_transient_local"] is True


def test_goal_tolerance_is_reachable_by_the_controller(params):
    # If the planner nudges a blocked goal further than the goal checker's tolerance, the
    # action can never report success.
    planner_tolerance = params["planner_server"]["ros__parameters"]["GridBased"]["goal_tolerance"]
    checker = params["controller_server"]["ros__parameters"]["general_goal_checker"]
    assert planner_tolerance < checker["xy_goal_tolerance"], (
        f"planner may nudge the goal {planner_tolerance} m but the goal checker only "
        f"accepts {checker['xy_goal_tolerance']} m, so such goals can never succeed")


def test_obstacle_layer_data_type_is_one_nav2_accepts(params):
    # nav2_costmap_2d::ObstacleLayer throws on anything but these two exact strings, which
    # fails costmap initialisation, then the server's configure transition, then the whole
    # lifecycle bringup -- surfacing only as "Action server is inactive. Rejecting the goal."
    for key in ("global_costmap", "local_costmap"):
        layer = params[key][key]["ros__parameters"]["obstacle_layer"]
        for source in layer["observation_sources"].split():
            data_type = layer[source]["data_type"]
            assert data_type in ("LaserScan", "PointCloud2"), (
                f"{key}.obstacle_layer.{source}.data_type is {data_type!r}; "
                "nav2 only accepts 'LaserScan' or 'PointCloud2'")


def test_every_observation_source_has_a_config_block(params):
    for key in ("global_costmap", "local_costmap"):
        layer = params[key][key]["ros__parameters"]["obstacle_layer"]
        for source in layer["observation_sources"].split():
            assert source in layer, f"{key}.obstacle_layer lists '{source}' but has no block"
            assert "topic" in layer[source]
