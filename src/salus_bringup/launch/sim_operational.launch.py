"""Canonical full-system simulation profile for remote Cockpit operation."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


def generate_launch_description() -> LaunchDescription:
    headless = LaunchConfiguration("headless")
    runtime_dir = LaunchConfiguration("runtime_dir")
    route_execution_mode = LaunchConfiguration("route_execution_mode")
    adaptive_dense_leg_max_m = LaunchConfiguration("adaptive_dense_leg_max_m")
    adaptive_dense_horizon_m = LaunchConfiguration("adaptive_dense_horizon_m")
    nav_goal_horizon_m = LaunchConfiguration("nav_goal_horizon_m")
    integration = (
        Path(get_package_share_directory("salus_bringup"))
        / "launch"
        / "integration_sim.launch.py"
    )
    server_args = "-r -s"
    if os.environ.get("SALUS_POLO_RENDERER") == "nvidia":
        server_args += " --headless-rendering"
    gz_args = PythonExpression([
        f"'{server_args}' if '", headless, "'.lower() == 'true' else '-r'",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "patrol_turn_profile", default_value="standard", choices=["standard", "r3"],
        ),
        DeclareLaunchArgument("incident_active_queries", default_value="false"),
        DeclareLaunchArgument("incident_hybrid_dispatch", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("incident_recording", default_value="false"),
        DeclareLaunchArgument("incident_costmap_max_hz", default_value="0.5"),
        DeclareLaunchArgument("recordings_config", default_value=""),
        DeclareLaunchArgument(
            "sim_wheel_hz", default_value="10", choices=["10", "20"],
            description="Wheel sampling for legacy Ackermann simulation only.",
        ),
        DeclareLaunchArgument(
            "vehicle_io_profile", default_value="legacy",
            description="Vehicle measurement/odometry profile: legacy or canonical.",
        ),
        DeclareLaunchArgument(
            "compare_legacy_odometry", default_value="false",
            description="Run legacy odometry on isolated shadow topics.",
        ),
        DeclareLaunchArgument(
            "command_input_mode",
            default_value="legacy_cmd_vel",
            description=(
                "Exclusive control input: legacy_cmd_vel or "
                "canonical_vehicle_command."
            ),
        ),
        DeclareLaunchArgument(
            "capability_profile",
            default_value="obstacle_detection",
            choices=["obstacle_detection", "no_obstacle_detection"],
        ),
        DeclareLaunchArgument(
            "imu_source",
            default_value="imu_primary",
            choices=["imu_primary", "imu_secondary"],
        ),
        DeclareLaunchArgument(
            "orientation_source",
            default_value="course_over_ground",
            choices=["course_over_ground", "external_heading"],
        ),
        DeclareLaunchArgument(
            "route_execution_mode",
            default_value="adaptive_dense",
            choices=["single_checkpoint", "legacy_pair", "adaptive_dense"],
        ),
        DeclareLaunchArgument("adaptive_dense_leg_max_m", default_value="20.0"),
        DeclareLaunchArgument("adaptive_dense_horizon_m", default_value="60.0"),
        DeclareLaunchArgument("nav_goal_horizon_m", default_value="120.0"),
        DeclareLaunchArgument(
            "sim_lidar_profile", default_value="light", choices=["light", "rs16"]),
        DeclareLaunchArgument(
            "sim_sensor_profile",
            default_value="clean",
            choices=["clean", "independent_nominal", "degraded"],
            description="Simulation-only sensor profile.",
        ),
        DeclareLaunchArgument(
            "sim_sensor_seed",
            default_value="6400",
            description="Non-negative deterministic simulation sensor seed.",
        ),
        DeclareLaunchArgument(
            "headless", default_value="false",
            description="Run only the Gazebo server when true.",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="false",
            description="Start local RViz diagnostics with guarded 2D goal control.",
        ),
        DeclareLaunchArgument(
            "world",
            default_value=str(
                Path(get_package_share_directory("salus_simulation"))
                / "worlds" / "empty.world"
            ),
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=str(Path(get_package_share_directory("salus_navigation"))
                              / "config" / "nav2_core_sim.yaml"),
        ),
        DeclareLaunchArgument("spawn_x", default_value="0.0"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("datum_lat", default_value="-31.4858037"),
        DeclareLaunchArgument("datum_lon", default_value="-64.2410570"),
        DeclareLaunchArgument("datum_yaw_deg", default_value="0.0"),
        DeclareLaunchArgument("use_keepout", default_value="true"),
        DeclareLaunchArgument(
            "experimental_collision_hold", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("require_fresh_route_start_pose", default_value="false"),
        DeclareLaunchArgument(
            "gnss_guard_mode", default_value="off", choices=["off", "shadow", "active"]),
        DeclareLaunchArgument(
            "require_route_preference_ack", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("launch_web", default_value="true"),
        DeclareLaunchArgument("launch_camera", default_value="true"),
        DeclareLaunchArgument("web_ws_port", default_value="8766"),
        DeclareLaunchArgument("web_telemetry_profile", default_value="compact"),
        DeclareLaunchArgument(
            "runtime_dir", default_value="runtime/sim_operational",
            description="Single writable root for this profile's persistent state.",
        ),
        DeclareLaunchArgument(
            "web_waypoints_file",
            default_value=PathJoinSubstitution([runtime_dir, "web", "waypoints.yaml"]),
            description="Optional persisted Cockpit waypoint file for this simulation.",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(integration)),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "patrol_turn_profile": LaunchConfiguration("patrol_turn_profile"),
                "vehicle_io_profile": LaunchConfiguration("vehicle_io_profile"),
                "sim_wheel_hz": LaunchConfiguration("sim_wheel_hz"),
                "compare_legacy_odometry": LaunchConfiguration("compare_legacy_odometry"),
                "command_input_mode": LaunchConfiguration("command_input_mode"),
                "capability_profile": LaunchConfiguration("capability_profile"),
                "imu_source": LaunchConfiguration("imu_source"),
                "orientation_source": LaunchConfiguration("orientation_source"),
                "gnss_guard_mode": LaunchConfiguration("gnss_guard_mode"),
                "sim_sensor_profile": LaunchConfiguration("sim_sensor_profile"),
                "sim_sensor_seed": LaunchConfiguration("sim_sensor_seed"),
                "route_execution_mode": route_execution_mode,
                "adaptive_dense_leg_max_m": adaptive_dense_leg_max_m,
                "adaptive_dense_horizon_m": adaptive_dense_horizon_m,
                "nav_goal_horizon_m": nav_goal_horizon_m,
                "gz_args": gz_args,
                "sim_lidar_profile": LaunchConfiguration("sim_lidar_profile"),
                "world": LaunchConfiguration("world"),
                "spawn_x": LaunchConfiguration("spawn_x"),
                "spawn_y": LaunchConfiguration("spawn_y"),
                "spawn_yaw": LaunchConfiguration("spawn_yaw"),
                "datum_lat": LaunchConfiguration("datum_lat"),
                "datum_lon": LaunchConfiguration("datum_lon"),
                "datum_yaw_deg": LaunchConfiguration("datum_yaw_deg"),
                "rviz": LaunchConfiguration("rviz"),
                "launch_navigation": "true",
                "use_keepout": LaunchConfiguration("use_keepout"),
                "nav2_params_file": LaunchConfiguration("nav2_params_file"),
                "zones_runtime_dir": PathJoinSubstitution([runtime_dir, "zones"]),
                "experimental_collision_hold": LaunchConfiguration("experimental_collision_hold"),
                "require_fresh_route_start_pose": LaunchConfiguration(
                    "require_fresh_route_start_pose"),
                "require_route_preference_ack": LaunchConfiguration(
                    "require_route_preference_ack"),
                "launch_routes": "true",
                "launch_patrol": "true",
                "patrol_runtime_dir": PathJoinSubstitution([runtime_dir, "patrol"]),
                "launch_web": LaunchConfiguration("launch_web"),
                "launch_camera": LaunchConfiguration("launch_camera"),
                "web_ws_port": LaunchConfiguration("web_ws_port"),
                "web_waypoints_file": LaunchConfiguration("web_waypoints_file"),
                "incident_active_queries": LaunchConfiguration("incident_active_queries"),
                "incident_hybrid_dispatch": LaunchConfiguration("incident_hybrid_dispatch"),
                "incident_recording": LaunchConfiguration("incident_recording"),
                "incident_costmap_max_hz": LaunchConfiguration("incident_costmap_max_hz"),
                "recordings_config": LaunchConfiguration("recordings_config"),
                "incident_root": PathJoinSubstitution([runtime_dir, "incidents"]),
                "web_history_path": PathJoinSubstitution(
                    [runtime_dir, "web", "operational-history.sqlite"]),
                "web_telemetry_profile": LaunchConfiguration("web_telemetry_profile"),
                "camera_presets_file": PathJoinSubstitution([
                    runtime_dir, "camera", "presets.json"
                ]),
            }.items(),
        ),
    ])
