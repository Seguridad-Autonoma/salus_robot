"""Launch the minimal autonomous Nav2 stack for the simulated Ackermann robot."""

from math import isfinite
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _direct_settings(params):
    """Keep the normal Smac settings unless the simulation limits the probe."""
    direct = params["GridBased"].copy()
    probe = params.get("DirectCandidate", {})
    if "max_planning_time" in probe:
        budget = probe["max_planning_time"]
        if (type(budget) not in (float, int) or not isfinite(budget)
                or not 0 < budget <= direct["max_planning_time"]):
            raise ValueError("DirectCandidate.max_planning_time must be positive and within GridBased budget")
        direct["max_planning_time"] = float(budget)
    return direct


def _clock_environment(context, simulated, directory=Path("/opt/salus/nav2_sim_clock")):
    """Select only the two private Nav2 cores for the simulated servers."""
    if not simulated:
        return {}
    for library in ("libcontroller_server_core.so", "libnav2_costmap_2d_core.so"):
        if not (directory / library).is_file():
            raise RuntimeError(
                f"Missing {library} in {directory}. Rebuild the SALUS development image."
            )
    inherited = context.environment.get("LD_LIBRARY_PATH", "")
    return {"LD_LIBRARY_PATH": str(directory) + (":" + inherited if inherited else "")}


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_keepout = LaunchConfiguration("use_keepout")
    experimental_collision_hold = LaunchConfiguration("experimental_collision_hold")
    obstacle_detection_required = LaunchConfiguration("obstacle_detection_required")
    config_dir = Path(get_package_share_directory("salus_navigation")) / "config"
    config = LaunchConfiguration("nav2_params_file")
    params = [config, {
        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        "default_nav_to_pose_bt_xml": str(config_dir / "navigation_core.xml"),
        "default_nav_through_poses_bt_xml": str(config_dir / "navigation_through_poses.xml"),
    }]
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    nodes = [
        ("nav2_planner", "planner_server", "planner_server"),
        ("nav2_controller", "controller_server", "controller_server"),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        ("nav2_behaviors", "behavior_server", "behavior_server"),
    ]
    actions = [
        DeclareLaunchArgument(
            "direct_path_probe",
            default_value=EnvironmentVariable("SALUS_DIRECT_PATH_PROBE", default_value="false"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument("maneuver_wait_s", default_value="15.0"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("experimental_collision_hold", default_value="false"),
        DeclareLaunchArgument("use_keepout", default_value="true"),
        DeclareLaunchArgument("obstacle_detection_required", default_value="true"),
        DeclareLaunchArgument(
            "nav2_params_file", default_value=str(config_dir / "nav2_core_sim.yaml"),
            description="Explicit Nav2 parameter file for repeatable evaluation profiles.",
        ),
    ]

    def launch_nav2_nodes(context):
        clock_env = _clock_environment(context, use_sim_time.perform(context).lower() in ("true", "1"))
        tight_turns = LaunchConfiguration("patrol_turn_profile").perform(context) == "r3"
        observe_controller = experimental_collision_hold.perform(context).lower() == "true"
        planner_overrides = {"GridBased.minimum_turning_radius": 3.0} if tight_turns else {}
        clearance = LaunchConfiguration("planner_clearance_enabled").perform(context) == "true"
        if clearance:
            planner_overrides["GridBased.plugin"] = (
                "salus_navigation_costmap::ClearanceAwareSmacPlanner")
        navigator_overrides = {}
        if LaunchConfiguration("direct_path_probe").perform(context) == "true":
            settings = yaml.safe_load(Path(config.perform(context)).read_text())
            direct = _direct_settings(settings["planner_server"]["ros__parameters"])
            if tight_turns:
                direct["minimum_turning_radius"] = 3.0
            direct["analytic_expansion_max_length"] = 45.0
            planner_overrides.update({f"DirectCandidate.{key}": value for key, value in direct.items()})
            # Register the official plugin before the adapter loads its shared
            # library. The BT selects planners explicitly by ID.
            planner_overrides["planner_plugins"] = (
                ["DirectCandidate", "GridBased"] if clearance else ["GridBased", "DirectCandidate"])
            navigator_overrides = {
                "default_nav_to_pose_bt_xml": str(config_dir / "navigation_core_direct.xml"),
                "default_nav_through_poses_bt_xml": str(config_dir / "navigation_through_poses_direct.xml"),
            }
        if clock_env:
            profile = yaml.safe_load(Path(config.perform(context)).read_text())
            plugins = profile.get("bt_navigator", {}).get("ros__parameters", {}).get("plugin_lib_names", [])
            if "nav2_rate_controller_bt_node" in plugins:
                navigator_overrides["plugin_lib_names"] = [
                    "salus_sim_rate_bt_node" if name == "nav2_rate_controller_bt_node" else name
                    for name in plugins
                ]
        return [
            Node(
                package=package, executable=executable, name=name, output="screen",
                additional_env=clock_env if name in ("controller_server", "planner_server") else {},
                parameters=params + (
                    [planner_overrides] if name == "planner_server" and planner_overrides else []
                ) + (
                    [navigator_overrides] if name == "bt_navigator" and navigator_overrides else []
                ) + (
                    [{
                        "FollowPath.plugin": "salus_navigation_bt::ObservedRpp",
                        "general_goal_checker.plugin": "salus_navigation_bt::WaypointGoalChecker",
                    }]
                    if observe_controller and name == "controller_server" else []
                ),
                remappings=remappings + (
                    [("goal_pose", "/nav2/internal_goal_pose")] if name == "bt_navigator" else []
                ),
            )
            for package, executable, name in nodes
        ]

    actions.append(DeclareLaunchArgument(
        "patrol_turn_profile", default_value="standard", choices=["standard", "r3"],
        description="Simulation only: override the GridBased planning radius to 3 m with r3.",
    ))
    actions.append(DeclareLaunchArgument(
        "planner_clearance_enabled",
        default_value=EnvironmentVariable("SALUS_PLANNER_CLEARANCE", default_value="false"),
        choices=["false", "true"],
    ))
    actions.append(OpaqueFunction(function=launch_nav2_nodes))
    actions.append(Node(
        package="salus_navigation", executable="nav_observer", name="nav_observer",
        output="screen",
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    ))
    actions.append(Node(
        package="salus_navigation", executable="path_health", name="path_health",
        output="screen", parameters=[config, {
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            # Costmap publication can briefly stall while Gazebo/keepout
            # reloads.  Five seconds still fails safe, but avoids treating a
            # healthy startup or atomic mask reload as a permanent obstacle.
            "costmap_timeout_s": 5.0,
            "maneuver_wait_s": ParameterValue(
                LaunchConfiguration("maneuver_wait_s"), value_type=float),
            "max_distance_m": 18.0,
            "polo_replan": ParameterValue(
                EnvironmentVariable("SALUS_POLO_CONSOLIDATED", default_value="false"), value_type=bool),
            "experimental_restart_evidence": ParameterValue(
                experimental_collision_hold, value_type=bool),
        }],
    ))
    actions.append(Node(
        package="salus_navigation", executable="navigation_profile_coordinator",
        name="navigation_profile_coordinator", output="screen",
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    ))
    actions.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "autostart": False,
            "node_names": [name for _, _, name in nodes],
        }],
    ))
    actions.append(Node(
        package="salus_navigation", executable="nav2_startup_coordinator",
        name="nav2_startup_coordinator", output="screen", parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "use_keepout": ParameterValue(use_keepout, value_type=bool),
            "obstacle_detection_required": ParameterValue(
                obstacle_detection_required, value_type=bool
            ),
        }],
    ))
    return LaunchDescription(actions)
