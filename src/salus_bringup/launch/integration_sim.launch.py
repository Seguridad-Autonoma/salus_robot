"""Integrated simulation checkpoint for the subsystems migrated so far."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package: str, launch_file: str, arguments=None, condition=None):
    share = Path(get_package_share_directory(package))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch" / launch_file)),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    experimental_collision_hold = LaunchConfiguration("experimental_collision_hold")
    gz_args = LaunchConfiguration("gz_args")
    world = LaunchConfiguration("world")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    datum_lat = LaunchConfiguration("datum_lat")
    datum_lon = LaunchConfiguration("datum_lon")
    datum_yaw_deg = LaunchConfiguration("datum_yaw_deg")
    rviz = LaunchConfiguration("rviz")
    launch_navigation = LaunchConfiguration("launch_navigation")
    use_keepout = LaunchConfiguration("use_keepout")
    zones_runtime_dir = LaunchConfiguration("zones_runtime_dir")
    patrol_runtime_dir = LaunchConfiguration("patrol_runtime_dir")
    launch_routes = LaunchConfiguration("launch_routes")
    launch_patrol = LaunchConfiguration("launch_patrol")
    launch_web = LaunchConfiguration("launch_web")
    launch_camera = LaunchConfiguration("launch_camera")
    web_ws_port = LaunchConfiguration("web_ws_port")
    web_waypoints_file = LaunchConfiguration("web_waypoints_file")
    web_telemetry_profile = LaunchConfiguration("web_telemetry_profile")
    patrol_battery_guard_topic = LaunchConfiguration("patrol_battery_guard_topic")
    patrol_battery_state_topic = LaunchConfiguration("patrol_battery_state_topic")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    nav2_no_obstacles_params_file = LaunchConfiguration("nav2_no_obstacles_params_file")
    global_ekf_params_file = LaunchConfiguration("global_ekf_params_file")
    vehicle_io_profile = LaunchConfiguration("vehicle_io_profile")
    fast_wheels = PythonExpression([
        "'", vehicle_io_profile, "' == 'legacy' and '", LaunchConfiguration("sim_wheel_hz"),
        "' == '20'",
    ])
    compare_legacy_odometry = LaunchConfiguration("compare_legacy_odometry")
    command_input_mode = LaunchConfiguration("command_input_mode")
    capability_profile = LaunchConfiguration("capability_profile")
    imu_source = LaunchConfiguration("imu_source")
    orientation_source = LaunchConfiguration("orientation_source")
    gnss_guard_mode = LaunchConfiguration("gnss_guard_mode")
    sim_sensor_profile = LaunchConfiguration("sim_sensor_profile")
    sim_sensor_seed = LaunchConfiguration("sim_sensor_seed")
    route_execution_mode = LaunchConfiguration("route_execution_mode")
    adaptive_dense_leg_max_m = LaunchConfiguration("adaptive_dense_leg_max_m")
    adaptive_dense_horizon_m = LaunchConfiguration("adaptive_dense_horizon_m")
    nav_goal_horizon_m = LaunchConfiguration("nav_goal_horizon_m")
    route_progress_pose_max_age_s = LaunchConfiguration(
        "route_progress_pose_max_age_s")
    obstacle_detection_enabled = PythonExpression([
        "'", capability_profile, "' == 'obstacle_detection'",
    ])
    no_obstacle_detection = PythonExpression([
        "'", capability_profile, "' == 'no_obstacle_detection'",
    ])

    common = {"use_sim_time": use_sim_time}
    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_remote_link_monitor", default_value="false"),
            DeclareLaunchArgument("operator_health_url", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "sim_hybrid_dispatch", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("experimental_collision_hold", default_value="false"),
            DeclareLaunchArgument("incident_hybrid_dispatch", default_value="false",
                                  choices=["false", "true"]),
            DeclareLaunchArgument("incident_recording", default_value="false"),
            DeclareLaunchArgument("recordings_config", default_value=""),
            DeclareLaunchArgument("incident_active_queries", default_value="false"),
            DeclareLaunchArgument("incident_root", default_value="runtime/incidents"),
            DeclareLaunchArgument("incident_context_json", default_value=""),
            DeclareLaunchArgument("incident_costmap_max_hz", default_value="0.5"),
            Node(
                package="salus_incident", executable="incident_recorder",
                condition=IfCondition(LaunchConfiguration("incident_recording")),
                output="screen", prefix="ionice -c 3",
                parameters=[{
                    "root": LaunchConfiguration("incident_root"),
                    "hybrid_dispatch": ParameterValue(
                        LaunchConfiguration("incident_hybrid_dispatch"), value_type=bool,
                    ),
                    "active_queries": ParameterValue(
                        LaunchConfiguration("incident_active_queries"), value_type=bool,
                    ),
                    "context_json": LaunchConfiguration("incident_context_json"),
                    "use_sim_time": use_sim_time,
                    "costmap_max_hz": ParameterValue(
                        LaunchConfiguration("incident_costmap_max_hz"), value_type=float,
                    ),
                }],
            ),
            DeclareLaunchArgument(
                "sim_wheel_hz", default_value="10", choices=["10", "20"],
                description="Wheel sampling for legacy Ackermann simulation only.",
            ),
            DeclareLaunchArgument(
                "vehicle_io_profile",
                default_value="legacy",
                description="Vehicle measurement/odometry profile: legacy or canonical.",
            ),
            DeclareLaunchArgument(
                "compare_legacy_odometry",
                default_value="false",
                description="Run legacy odometry on shadow topics under canonical profile.",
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
                description=(
                    "Explicit capability profile. It never changes automatically "
                    "after a sensor failure."
                ),
            ),
            DeclareLaunchArgument(
                "imu_source",
                default_value="imu_primary",
                choices=["imu_primary", "imu_secondary"],
                description="Exclusive local motion IMU source; no automatic fallback.",
            ),
            DeclareLaunchArgument(
                "orientation_source",
                default_value="course_over_ground",
                choices=["course_over_ground", "external_heading"],
                description="Exclusive global orientation source; no automatic fallback.",
            ),
            DeclareLaunchArgument(
                "gnss_guard_mode", default_value="off", choices=["off", "shadow", "active"]),
            DeclareLaunchArgument(
                "sim_lidar_profile", default_value="light", choices=["light", "rs16"]),
            DeclareLaunchArgument(
                "sim_sensor_profile",
                default_value="clean",
                choices=["clean", "independent_nominal", "degraded"],
                description=(
                    "Simulation-only sensor profile; no effect on real launches."
                ),
            ),
            DeclareLaunchArgument(
                "sim_sensor_seed",
                default_value="6400",
                description=(
                    "Non-negative deterministic seed for simulation sensor noise "
                    "and timing; no effect on real launches."
                ),
            ),
            DeclareLaunchArgument(
                "route_execution_mode",
                default_value="adaptive_dense",
                choices=["single_checkpoint", "legacy_pair", "adaptive_dense"],
            ),
            DeclareLaunchArgument("require_route_preference_ack", default_value="false"),
            DeclareLaunchArgument("adaptive_dense_leg_max_m", default_value="20.0"),
            DeclareLaunchArgument("adaptive_dense_horizon_m", default_value="60.0"),
            DeclareLaunchArgument("nav_goal_horizon_m", default_value="120.0"),
            DeclareLaunchArgument(
                "route_progress_pose_max_age_s", default_value="0.5"),
            DeclareLaunchArgument(
                "gz_args",
                default_value="-r -s",
                description="Gazebo arguments; use '-r' for the graphical client.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value=str(
                    Path(get_package_share_directory("salus_simulation"))
                    / "worlds"
                    / "empty.world"
                ),
                description="Gazebo world used by this composed simulation.",
            ),
            DeclareLaunchArgument(
                "spawn_x",
                default_value="0.0",
                description="Simulation-only Gazebo spawn X in map/world metres.",
            ),
            DeclareLaunchArgument(
                "spawn_y",
                default_value="0.0",
                description="Simulation-only Gazebo spawn Y in map/world metres.",
            ),
            DeclareLaunchArgument(
                "spawn_yaw",
                default_value="0.0",
                description="Simulation-only Gazebo spawn yaw in radians.",
            ),
            DeclareLaunchArgument(
                "datum_lat",
                default_value="-31.4858037",
                description="Simulation-only WGS84 map datum latitude in degrees.",
            ),
            DeclareLaunchArgument(
                "datum_lon",
                default_value="-64.2410570",
                description="Simulation-only WGS84 map datum longitude in degrees.",
            ),
            DeclareLaunchArgument(
                "datum_yaw_deg",
                default_value="0.0",
                description="Simulation-only WGS84 map datum yaw in degrees.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Start RViz diagnostics with guarded 2D goal control.",
            ),
            DeclareLaunchArgument(
                "launch_navigation",
                default_value="true",
                description="Start the Nav2 autonomous navigation core.",
            ),
            DeclareLaunchArgument(
                "use_keepout",
                default_value="true",
                description="Enable dynamic GeoJSON keepout costmap filters.",
            ),
            DeclareLaunchArgument(
                "remote_stop_state_file", default_value="runtime/control/sim-remote-stop.state",
            ),
            DeclareLaunchArgument(
                "zones_runtime_dir",
                default_value="runtime/zones",
                description="Runtime directory for the dynamic keepout mask.",
            ),
            DeclareLaunchArgument(
                "patrol_runtime_dir",
                default_value="runtime/patrol",
                description="Runtime directory for structured patrol persistence.",
            ),
            DeclareLaunchArgument(
                "launch_routes", default_value="false",
                description="Start the optional route executor.",
            ),
            DeclareLaunchArgument(
                "launch_patrol", default_value="false",
                description="Start the optional structured patrol/HOME coordinator.",
            ),
            DeclareLaunchArgument(
                "launch_web", default_value="false",
                description="Start Cockpit WebSocket bridge and snapshot service.",
            ),
            DeclareLaunchArgument(
                "launch_camera", default_value="false",
                description="Start the simulated PTZ control service without a video stream.",
            ),
            DeclareLaunchArgument(
                "camera_presets_file",
                default_value="runtime/camera/presets.json",
                description="Writable PTZ preset store for the simulated camera.",
            ),
            DeclareLaunchArgument("web_ws_port", default_value="8766"),
            DeclareLaunchArgument(
                "web_history_path", default_value="runtime/web/operational-history.sqlite"),
            DeclareLaunchArgument(
                "web_waypoints_file", default_value="runtime/web/waypoints.yaml"
            ),
            DeclareLaunchArgument(
                "web_telemetry_profile", default_value="compact",
                description="Cockpit telemetry profile: compact or full.",
            ),
            DeclareLaunchArgument(
                "patrol_battery_guard_topic", default_value="/battery_mission_guard",
                description="Battery guard consumed by structured patrol.",
            ),
            DeclareLaunchArgument(
                "patrol_battery_state_topic", default_value="/battery_state",
                description="SOC fallback consumed by structured patrol.",
            ),
            DeclareLaunchArgument(
                "patrol_turn_profile", default_value="standard", choices=["standard", "r3"],
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=str(
                    Path(get_package_share_directory("salus_navigation"))
                    / "config" / "nav2_core_sim.yaml"
                ),
                description="Nav2 parameter file passed unchanged to navigation_core_sim.",
            ),
            DeclareLaunchArgument(
                "nav2_no_obstacles_params_file",
                default_value=str(
                    Path(get_package_share_directory("salus_navigation"))
                    / "config" / "nav2_core_no_obstacles_sim.yaml"
                ),
                description="Nav2 parameter file for the no-obstacle capability profile.",
            ),
            DeclareLaunchArgument(
                "global_ekf_params_file",
                default_value=str(
                    Path(get_package_share_directory("salus_localization"))
                    / "config" / "localization_global_sim.yaml"
                ),
                description=(
                    "Simulation-only global EKF YAML; defaults to the current baseline."
                ),
            ),
            _include(
                "salus_simulation",
                "motion_sim.launch.py",
                {
                    "use_sim_time": use_sim_time,
                    "gz_args": gz_args,
                    "sim_lidar_profile": LaunchConfiguration("sim_lidar_profile"),
                    "world": world,
                    "spawn_x": spawn_x,
                    "spawn_y": spawn_y,
                    "spawn_yaw": spawn_yaw,
                },
            ),
            _include(
                "salus_control",
                "control_sim.launch.py",
                {
                    **common,
                    "command_input_mode": command_input_mode,
                    "enable_wheel_samples": PythonExpression([
                        "'true' if ", fast_wheels, " else 'false'"]),
                    "remote_stop_state_file": LaunchConfiguration("remote_stop_state_file"),
                    "sim_sensor_profile": sim_sensor_profile,
                    "sim_sensor_seed": sim_sensor_seed,
                },
            ),
            _include(
                "salus_bringup",
                "vehicle_io_sim.launch.py",
                {
                    **common,
                    "sim_sensor_profile": sim_sensor_profile,
                    "sim_sensor_seed": sim_sensor_seed,
                },
                condition=IfCondition(
                    PythonExpression(["'", vehicle_io_profile, "' == 'canonical'"])
                ),
            ),
            _include(
                "salus_localization",
                "localization_sim.launch.py",
                {
                    **common,
                    "odometry_backend": vehicle_io_profile,
                    "wheel_input_topic": PythonExpression([
                        "'/controller/wheel_samples' if ", fast_wheels,
                        " else '/controller/drive_telemetry'"]),
                    "compare_legacy_odometry": compare_legacy_odometry,
                    "imu_source": imu_source,
                    "sim_sensor_profile": sim_sensor_profile,
                    "sim_sensor_seed": sim_sensor_seed,
                },
            ),
            _include(
                "salus_localization",
                "global_localization_sim.launch.py",
                {
                    **common,
                    "orientation_source": orientation_source,
                    "gnss_guard_mode": gnss_guard_mode,
                    "sim_sensor_profile": sim_sensor_profile,
                    "sim_sensor_seed": sim_sensor_seed,
                    "global_ekf_params_file": global_ekf_params_file,
                    "datum_lat": datum_lat,
                    "datum_lon": datum_lon,
                    "datum_yaw_deg": datum_yaw_deg,
                },
            ),
            _include(
                "salus_hardware", "capability_profile.launch.py",
                {
                    "profile": capability_profile,
                    "imu_source": imu_source,
                    "orientation_source": orientation_source,
                },
            ),
            _include(
                "salus_perception", "lidar_sim.launch.py",
                condition=IfCondition(obstacle_detection_enabled),
            ),
            _include(
                "salus_navigation", "safety_arbitration_sim.launch.py",
                {**common, "experimental_collision_hold": experimental_collision_hold,
                 "sim_hybrid_dispatch": LaunchConfiguration("sim_hybrid_dispatch")},
                condition=IfCondition(obstacle_detection_enabled),
            ),
            _include(
                "salus_navigation", "safety_arbitration_no_obstacles_sim.launch.py",
                common,
                condition=IfCondition(no_obstacle_detection),
            ),
            _include(
                "salus_navigation",
                "navigation_zones_sim.launch.py",
                {
                    "use_sim_time": use_sim_time,
                    "use_keepout": use_keepout,
                    "runtime_dir": zones_runtime_dir,
                },
                condition=IfCondition(launch_navigation),
            ),
            _include(
                "salus_navigation",
                "navigation_core_sim.launch.py",
                {"use_sim_time": use_sim_time, "use_keepout": use_keepout,
                 "nav2_params_file": nav2_params_file,
                 "patrol_turn_profile": LaunchConfiguration("patrol_turn_profile"),
                 "experimental_collision_hold": experimental_collision_hold},
                condition=IfCondition(PythonExpression([
                    "'", launch_navigation, "'.lower() == 'true' and ",
                    obstacle_detection_enabled,
                ])),
            ),
            _include(
                "salus_navigation",
                "navigation_core_sim.launch.py",
                {
                    "use_sim_time": use_sim_time,
                    "use_keepout": use_keepout,
                    "obstacle_detection_required": "false",
                    "nav2_params_file": nav2_no_obstacles_params_file,
                    "patrol_turn_profile": LaunchConfiguration("patrol_turn_profile"),
                },
                condition=IfCondition(PythonExpression([
                    "'", launch_navigation, "'.lower() == 'true' and ",
                    no_obstacle_detection,
                ])),
            ),
            _include(
                "salus_navigation", "route_executor_sim.launch.py", {
                    **common,
                    "route_execution_mode": route_execution_mode,
                    "require_route_preference_ack": LaunchConfiguration(
                        "require_route_preference_ack"),
                    "preview_patrol_entry": PythonExpression([
                        "'", LaunchConfiguration("patrol_turn_profile"), "' == 'r3'",
                    ]),
                    "experimental_waypoint_occupancy_evidence": experimental_collision_hold,
                    "adaptive_dense_leg_max_m": adaptive_dense_leg_max_m,
                    "adaptive_dense_horizon_m": adaptive_dense_horizon_m,
                    "nav_goal_horizon_m": nav_goal_horizon_m,
                    "route_progress_pose_max_age_s": route_progress_pose_max_age_s,
                },
                condition=IfCondition(launch_routes),
            ),
            _include(
                "salus_navigation", "patrol_mission_sim.launch.py", {
                    **common,
                    "runtime_dir": patrol_runtime_dir,
                    "battery_guard_topic": patrol_battery_guard_topic,
                    "battery_state_topic": patrol_battery_state_topic,
                },
                condition=IfCondition(launch_patrol),
            ),
            _include(
                "salus_navigation",
                "navigation_snapshot_sim.launch.py",
                common,
                condition=IfCondition(launch_web),
            ),
            Node(
                package="salus_control", executable="remote_link_monitor",
                condition=IfCondition(LaunchConfiguration("enable_remote_link_monitor")),
                parameters=[{"operator_health_url": ParameterValue(
                    LaunchConfiguration("operator_health_url"), value_type=str
                )}],
            ),
            _include(
                "salus_web",
                "web_bridge.launch.py",
                {
                    "ws_port": web_ws_port,
                    "enable_remote_stop": "true",
                    "enable_remote_link_resume": LaunchConfiguration("enable_remote_link_monitor"),
                    "history_path": LaunchConfiguration("web_history_path"),
                    "incident_root": LaunchConfiguration("incident_root"),
                    "incident_recording": LaunchConfiguration("incident_recording"),
                    "recordings_config": LaunchConfiguration("recordings_config"),
                    "waypoints_file": web_waypoints_file,
                    "telemetry_profile": web_telemetry_profile,
                    "heading_odometry_topic": "/odometry/global",
                    "scan_preview_enabled": obstacle_detection_enabled,
                    "require_camera_service": launch_camera,
                },
                condition=IfCondition(launch_web),
            ),
            _include(
                "salus_hardware",
                "camera_sim.launch.py",
                {"camera_presets_file": LaunchConfiguration("camera_presets_file")},
                condition=IfCondition(launch_camera),
            ),
            _include(
                "salus_perception",
                "lidar_diagnostics.launch.py",
                condition=IfCondition(PythonExpression([
                    "'", rviz, "'.lower() == 'true' and ",
                    obstacle_detection_enabled,
                ])),
            ),
        ]
    )
