"""Launch the software-only real Nav2 core and its causal startup coordinator."""

from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from salus_navigation.direct_planner import direct_settings as _direct_settings


def generate_launch_description() -> LaunchDescription:
    use_keepout = LaunchConfiguration("use_keepout")
    config_dir = Path(get_package_share_directory("salus_navigation")) / "config"
    config = RewrittenYaml(
        source_file=str(config_dir / "nav2_core_real.yaml"),
        param_rewrites={
            "global_costmap.global_costmap.ros__parameters.route_preference_layer.enabled":
                LaunchConfiguration("route_preference"),
            "global_costmap.global_costmap.ros__parameters.route_preference_layer.detour_continuity":
                LaunchConfiguration("detour_continuity"),
        },
        convert_types=True,
    )
    bt_xml = str(config_dir / "navigation_core.xml")
    through_poses_xml = str(config_dir / "navigation_through_poses.xml")
    nodes = [
        ("nav2_planner", "planner_server", "planner_server"),
        ("nav2_controller", "controller_server", "controller_server"),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        ("nav2_behaviors", "behavior_server", "behavior_server"),
    ]
    params = [config, {
        "use_sim_time": False,
        "default_nav_to_pose_bt_xml": bt_xml,
        "default_nav_through_poses_bt_xml": through_poses_xml,
    }]
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    actions = [
        DeclareLaunchArgument("patrol_recovery", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument(
            "direct_path_probe",
            default_value=EnvironmentVariable("SALUS_DIRECT_PATH_PROBE", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument(
            "detour_continuity",
            default_value=EnvironmentVariable("SALUS_DETOUR_CONTINUITY", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument("maneuver_wait_s", default_value="15.0"),
        DeclareLaunchArgument("use_keepout", default_value="true"),
        DeclareLaunchArgument("patrol_turn_profile", default_value="standard",
                              choices=["standard", "r3"]),
        DeclareLaunchArgument("route_preference", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("experimental_collision_hold", default_value="true"),
        DeclareLaunchArgument(
            "experimental_collision_restart",
            default_value=EnvironmentVariable("SALUS_COLLISION_RESTART", default_value="true"),
            choices=["false", "true"],
        ),
    ]

    def launch_nav2_nodes(context):
        tight_turns = LaunchConfiguration("patrol_turn_profile").perform(context) == "r3"
        direct_enabled = LaunchConfiguration("direct_path_probe").perform(context) == "true"
        planner_overrides = {"GridBased.minimum_turning_radius": 3.0} if tight_turns else {}
        clearance = LaunchConfiguration("planner_clearance_enabled").perform(context) == "true"
        if clearance:
            planner_overrides["GridBased.plugin"] = (
                "salus_navigation_costmap::ClearanceAwareSmacPlanner")
        navigator_overrides = {}
        if direct_enabled:
            settings = yaml.safe_load((config_dir / "nav2_core_real.yaml").read_text())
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
        return [
            Node(
                package=package, executable=executable, name=name, output="screen",
                parameters=params + (
                    [{
                        "FollowPath.adaptive_lookahead": ParameterValue(
                            EnvironmentVariable("SALUS_ADAPTIVE_LOOKAHEAD", default_value="false"),
                            value_type=bool,
                        ),
                        "FollowPath.plugin": "salus_navigation_bt::ObservedRpp",
                        "general_goal_checker.plugin": "salus_navigation_bt::WaypointGoalChecker",
                    }]
                    if name == "controller_server" else []
                ) + (
                    [planner_overrides] if name == "planner_server" and planner_overrides else []
                ) + (
                    [navigator_overrides] if name == "bt_navigator" and navigator_overrides else []
                ),
                remappings=remappings + (
                    [("goal_pose", "/nav2/internal_goal_pose")] if name == "bt_navigator" else []
                ),
            )
            for package, executable, name in nodes
        ]

    actions.append(DeclareLaunchArgument(
        "planner_clearance_enabled",
        default_value=EnvironmentVariable("SALUS_PLANNER_CLEARANCE", default_value="false"),
        choices=["false", "true"],
    ))
    actions.append(OpaqueFunction(function=launch_nav2_nodes))
    actions.extend([
        Node(
            package="salus_navigation",
            executable="nav_observer",
            name="nav_observer",
            output="screen",
            parameters=[{"use_sim_time": False}],
        ),
        Node(
            package="salus_navigation",
            executable="path_health",
            name="path_health",
            output="screen",
            parameters=[{"use_sim_time": False, "costmap_timeout_s": 5.0,
                         "maneuver_wait_s": ParameterValue(
                             LaunchConfiguration("maneuver_wait_s"), value_type=float),
                         "polo_replan": ParameterValue(
                             LaunchConfiguration("patrol_recovery"), value_type=bool),
                         "experimental_restart_evidence": ParameterValue(
                             LaunchConfiguration("experimental_collision_restart"), value_type=bool
                         )}],
        ),
        Node(
            package="salus_navigation",
            executable="navigation_profile_coordinator",
            name="navigation_profile_coordinator",
            output="screen",
            parameters=[{"use_sim_time": False}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "autostart": False,
                "node_names": [name for _, _, name in nodes],
            }],
        ),
        Node(
            package="salus_navigation",
            executable="nav2_startup_coordinator",
            name="nav2_startup_coordinator",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "require_clock_progress": False,
                "use_keepout": ParameterValue(use_keepout, value_type=bool),
                "obstacle_detection_required": True,
            }],
        ),
    ])
    return LaunchDescription(actions)
