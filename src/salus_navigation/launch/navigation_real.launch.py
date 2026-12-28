"""Compose the software-only real navigation, safety and arbitration profile."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from salus_navigation.real_dispatch_launch import validate_real_dispatch
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("salus_navigation")
    use_keepout = LaunchConfiguration("use_keepout")
    collision_hold = LaunchConfiguration("experimental_collision_hold")
    zones_runtime_dir = LaunchConfiguration("zones_runtime_dir")
    patrol_runtime_dir = LaunchConfiguration("patrol_runtime_dir")
    patrol_battery_guard_topic = LaunchConfiguration("patrol_battery_guard_topic")
    patrol_battery_state_topic = LaunchConfiguration("patrol_battery_state_topic")
    route_execution_mode = LaunchConfiguration("route_execution_mode")
    adaptive_dense_leg_max_m = LaunchConfiguration("adaptive_dense_leg_max_m")
    adaptive_dense_horizon_m = LaunchConfiguration("adaptive_dense_horizon_m")
    route_progress_pose_max_age_s = LaunchConfiguration(
        "route_progress_pose_max_age_s")
    zones_launch = PathJoinSubstitution([
        package_share, "launch", "navigation_zones_real.launch.py",
    ])
    collision_launch = PathJoinSubstitution([
        package_share, "launch", "collision_monitor_real.launch.py",
    ])
    core_launch = PathJoinSubstitution([
        package_share, "launch", "navigation_core_real.launch.py",
    ])
    route_launch = PathJoinSubstitution([
        package_share, "launch", "route_executor_real.launch.py",
    ])
    patrol_launch = PathJoinSubstitution([
        package_share, "launch", "patrol_mission_real.launch.py",
    ])
    snapshot_launch = PathJoinSubstitution([
        package_share, "launch", "navigation_snapshot_real.launch.py",
    ])
    # Require every guard before enabling the shared recovery profile.
    guards = [
        "patrol_recovery", "route_preference", "early_occupied_bypass",
        "experimental_waypoint_occupancy_evidence", "direct_path_probe",
        "experimental_collision_hold", "experimental_collision_restart",
    ]
    conditions = ["'", LaunchConfiguration("gnss_guard_mode"), "' == 'active'"]
    for guard in guards:
        conditions.extend([" and '", LaunchConfiguration(guard), "' == 'true'"])
    recovery = PythonExpression(["'true' if ", *conditions, " else 'false'"])
    return LaunchDescription([
        DeclareLaunchArgument("real_rolling_horizon", default_value="true",
                              choices=["false", "true"]),
        DeclareLaunchArgument("experimental_path_brake", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("real_hybrid_dispatch",
                              default_value=LaunchConfiguration("real_rolling_horizon"),
                              choices=["false", "true"]),
        DeclareLaunchArgument("patrol_recovery", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("gnss_guard_mode", default_value="off", choices=["off", "shadow", "active"]),
        DeclareLaunchArgument("use_keepout", default_value="true"),
        DeclareLaunchArgument("patrol_turn_profile", default_value="r3",
                              choices=["standard", "r3"]),
        DeclareLaunchArgument("route_preference", default_value="true",
                              choices=["false", "true"]),
        DeclareLaunchArgument(
            "direct_path_probe",
            default_value=EnvironmentVariable("SALUS_DIRECT_PATH_PROBE", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument(
            "early_occupied_bypass",
            default_value=EnvironmentVariable("SALUS_EARLY_OCCUPIED_BYPASS", default_value="true"),
            choices=["false", "true"]),
        DeclareLaunchArgument(
            "experimental_waypoint_occupancy_evidence",
            default_value=EnvironmentVariable("SALUS_WAYPOINT_OCCUPANCY_BYPASS", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument("experimental_collision_hold", default_value="true"),
        DeclareLaunchArgument(
            "experimental_collision_restart",
            default_value=EnvironmentVariable("SALUS_COLLISION_RESTART", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument("zones_runtime_dir", default_value="runtime/zones"),
        DeclareLaunchArgument("patrol_runtime_dir", default_value="runtime/patrol"),
        DeclareLaunchArgument(
            "patrol_battery_guard_topic", default_value="/battery_mission_guard"),
        DeclareLaunchArgument(
            "patrol_battery_state_topic", default_value="/battery_state"),
        DeclareLaunchArgument(
            "route_execution_mode",
            default_value="adaptive_dense",
            choices=["single_checkpoint", "legacy_pair", "adaptive_dense"],
        ),
        DeclareLaunchArgument("adaptive_dense_leg_max_m", default_value="20.0"),
        DeclareLaunchArgument("adaptive_dense_horizon_m", default_value="60.0"),
        DeclareLaunchArgument(
            "route_progress_pose_max_age_s", default_value="0.5"),
        OpaqueFunction(function=validate_real_dispatch),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(zones_launch),
            launch_arguments={
                "use_sim_time": "false",
                "use_keepout": use_keepout,
                "runtime_dir": zones_runtime_dir,
            }.items(),
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(collision_launch)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(core_launch),
            launch_arguments={
                "patrol_recovery": recovery,
                "use_keepout": use_keepout,
                "experimental_collision_hold": collision_hold,
                "direct_path_probe": LaunchConfiguration("direct_path_probe"),
                "experimental_collision_restart": LaunchConfiguration("experimental_collision_restart"),
                "route_preference": LaunchConfiguration("route_preference"),
                "patrol_turn_profile": LaunchConfiguration("patrol_turn_profile"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(route_launch),
            launch_arguments={
                "patrol_recovery": recovery,
                "use_sim_time": "false",
                "real_rolling_horizon": LaunchConfiguration("real_rolling_horizon"),
                "route_execution_mode": route_execution_mode,
                "early_occupied_bypass": LaunchConfiguration("early_occupied_bypass"),
                "require_gnss_route_ready": PythonExpression([
                    "'", LaunchConfiguration("gnss_guard_mode"), "' == 'active'",
                ]),
                "experimental_waypoint_occupancy_evidence": LaunchConfiguration(
                    "experimental_waypoint_occupancy_evidence"),
                "require_route_preference_ack": LaunchConfiguration("route_preference"),
                "preview_patrol_entry": PythonExpression([
                    "'", LaunchConfiguration("patrol_turn_profile"), "' == 'r3'",
                ]),
                "adaptive_dense_leg_max_m": adaptive_dense_leg_max_m,
                "adaptive_dense_horizon_m": adaptive_dense_horizon_m,
                "route_progress_pose_max_age_s": route_progress_pose_max_age_s,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(patrol_launch),
            launch_arguments={
                "use_sim_time": "false",
                "runtime_dir": patrol_runtime_dir,
                "battery_guard_topic": patrol_battery_guard_topic,
                "battery_state_topic": patrol_battery_state_topic,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(snapshot_launch),
            launch_arguments={"use_sim_time": "false"}.items(),
        ),
        Node(
            package="salus_navigation",
            executable=PythonExpression([
                "'nav_command_server_hybrid_real' if '", LaunchConfiguration("real_hybrid_dispatch"),
                "' == 'true' else 'nav_command_server'",
            ]),
            name="nav_command_server",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "real_rolling_horizon": ParameterValue(
                    LaunchConfiguration("real_rolling_horizon"), value_type=bool),
                "optional_prefix_bt": ParameterValue(PythonExpression([
                    repr(package_share + "/config/navigation_optional_prefix.xml"),
                    " if '", LaunchConfiguration("direct_path_probe"), "' == 'true' else ''",
                ]), value_type=str),
                "polo_replan": ParameterValue(recovery, value_type=bool),
                "cmd_vel_safe_topic": "/cmd_vel_safe",
                "cmd_vel_final_topic": "/cmd_vel_final",
                "safety_scan_topic": "/scan_clean",
                "gps_topic": "/salus/gps/fix",
                "obstacle_detection_required": True,
                "experimental_path_brake": ParameterValue(
                    LaunchConfiguration("experimental_path_brake"), value_type=bool),
                "experimental_collision_hold": ParameterValue(collision_hold, value_type=bool),
                "experimental_collision_restart": ParameterValue(
                    LaunchConfiguration("experimental_collision_restart"), value_type=bool
                ),
                "fromll_service": "/fromLL",
            }],
        ),
    ])
