"""Compose the final production real MVP from existing package owners."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from salus_navigation.real_dispatch_launch import validate_real_dispatch
from launch_ros.parameter_descriptions import ParameterValue


def _include(package: str, launch_file: str, arguments: dict[str, object]):
    share = Path(get_package_share_directory(package))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch" / launch_file)),
        launch_arguments=arguments.items(),
    )


def generate_launch_description() -> LaunchDescription:
    """Compose the final physical stack without adding an orchestrator."""
    fcu_url = LaunchConfiguration("fcu_url")
    ntrip_config_path = LaunchConfiguration("ntrip_config_path")
    ntrip_active_source_id = LaunchConfiguration("ntrip_active_source_id")
    serial_port = LaunchConfiguration("serial_port")
    use_keepout = LaunchConfiguration("use_keepout")
    zones_runtime_dir = LaunchConfiguration("zones_runtime_dir")
    patrol_runtime_dir = LaunchConfiguration("patrol_runtime_dir")
    patrol_battery_guard_topic = LaunchConfiguration("patrol_battery_guard_topic")
    patrol_battery_state_topic = LaunchConfiguration("patrol_battery_state_topic")
    web_gps_fix_topic = LaunchConfiguration("web_gps_fix_topic")
    web_heading_odometry_topic = LaunchConfiguration("web_heading_odometry_topic")
    camera_host = LaunchConfiguration("camera_host")
    camera_port = LaunchConfiguration("camera_port")
    camera_channel = LaunchConfiguration("camera_channel")
    camera_presets_file = LaunchConfiguration("camera_presets_file")

    return LaunchDescription([
        DeclareLaunchArgument("lidar_profile", default_value="legacy",
                              choices=["legacy", "enhanced"]),
        DeclareLaunchArgument("real_rolling_horizon", default_value="true",
                              choices=["false", "true"]),
        DeclareLaunchArgument("experimental_path_brake",
                              default_value=LaunchConfiguration("real_rolling_horizon"),
                              choices=["false", "true"]),
        DeclareLaunchArgument("real_hybrid_dispatch",
                              default_value=LaunchConfiguration("real_rolling_horizon"),
                              choices=["false", "true"]),
        DeclareLaunchArgument("experimental_collision_hold", default_value="true"),
        OpaqueFunction(function=validate_real_dispatch),
        DeclareLaunchArgument("patrol_recovery", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("incident_hybrid_dispatch", default_value="true",
                              choices=["false", "true"]),
        DeclareLaunchArgument("incident_recording", default_value="false"),
        DeclareLaunchArgument("gnss_guard_mode", default_value="off"),
        DeclareLaunchArgument(
            "allow_float_navigation", default_value="auto", choices=["auto", "true", "false"]),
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
                "costmap_max_hz": ParameterValue(
                    LaunchConfiguration("incident_costmap_max_hz"), value_type=float,
                ),
            }],
        ),
        DeclareLaunchArgument("recordings_config", default_value=""),
        DeclareLaunchArgument("detection_fixes_path", default_value=""),
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:921600"),
        DeclareLaunchArgument(
            "ntrip_config_path",
            description="Path to the NTRIP sources configuration; no inline credentials",
        ),
        DeclareLaunchArgument("ntrip_active_source_id", default_value=""),
        DeclareLaunchArgument("serial_port", default_value="auto"),
        DeclareLaunchArgument("battery_backend", default_value="pylontech_us2000"),
        DeclareLaunchArgument("battery_serial_port"),
        DeclareLaunchArgument("battery_baud", default_value="115200"),
        DeclareLaunchArgument("battery_address", default_value="2"),
        DeclareLaunchArgument("use_keepout", default_value="true"),
        DeclareLaunchArgument(
            "patrol_turn_profile",
            default_value=EnvironmentVariable("SALUS_PATROL_TURN_PROFILE", default_value="r3"),
            choices=["standard", "r3"],
        ),
        DeclareLaunchArgument(
            "route_preference",
            default_value=EnvironmentVariable("SALUS_ROUTE_PREFERENCE", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument(
            "early_occupied_bypass",
            default_value=EnvironmentVariable(
                "SALUS_EARLY_OCCUPIED_BYPASS", default_value="true"),
            choices=["false", "true"]),
        DeclareLaunchArgument(
            "experimental_waypoint_occupancy_evidence",
            default_value=EnvironmentVariable(
                "SALUS_WAYPOINT_OCCUPANCY_BYPASS", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument(
            "experimental_collision_restart",
            default_value=EnvironmentVariable("SALUS_COLLISION_RESTART", default_value="true"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument(
            "ota_firmware_revision",
            default_value=EnvironmentVariable("SALUS_OTA_FIRMWARE_REVISION", default_value=""),
        ),
        DeclareLaunchArgument(
            "steering_firmware_revision",
            default_value=EnvironmentVariable(
                "SALUS_STEERING_FIRMWARE_REVISION", default_value=""),
        ),
        DeclareLaunchArgument(
            "steering_maintenance_enabled",
            default_value=EnvironmentVariable("SALUS_STEERING_MAINTENANCE", default_value="false"),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument(
            "allow_steering_friction_trial",
            default_value=EnvironmentVariable(
                "SALUS_ALLOW_STEERING_FRICTION_TRIAL", default_value="false"
            ),
            choices=["false", "true"],
        ),
        DeclareLaunchArgument("enable_uart_remote_stop", default_value="false"),
        DeclareLaunchArgument("enable_remote_link_monitor", default_value="false"),
        DeclareLaunchArgument("operator_health_url", default_value=""),
        DeclareLaunchArgument(
            "remote_stop_state_file",
            default_value="/ros2_ws/state/control/remote-stop.state",
        ),
        DeclareLaunchArgument("zones_runtime_dir", default_value="runtime/zones"),
        DeclareLaunchArgument("patrol_runtime_dir", default_value="runtime/patrol"),
        DeclareLaunchArgument(
            "patrol_battery_guard_topic", default_value="/battery_mission_guard"),
        DeclareLaunchArgument(
            "patrol_battery_state_topic", default_value="/battery_state"),
        DeclareLaunchArgument(
            "web_gps_fix_topic", default_value="/salus/gps/fix"),
        DeclareLaunchArgument(
            "web_heading_odometry_topic",
            default_value="/odometry/global",
            description="Map-aligned odometry heading used for the GPS-backed Cockpit pose",
        ),
        DeclareLaunchArgument(
            "web_history_path", default_value="/ros2_ws/state/web/operational-history.sqlite"),
        DeclareLaunchArgument("web_routes_file", default_value="/ros2_ws/state/web/routes.json"),
        DeclareLaunchArgument("camera_backend", default_value="isapi"),
        DeclareLaunchArgument("camera_host", default_value=""),
        DeclareLaunchArgument("camera_port", default_value="0"),
        DeclareLaunchArgument("camera_channel", default_value="0"),
        DeclareLaunchArgument(
            "camera_presets_file",
            default_value="/ros2_ws/log/runtime/camera/presets.json",
        ),
        Node(
            package="salus_control", executable="remote_link_monitor",
            condition=IfCondition(LaunchConfiguration("enable_remote_link_monitor")),
            parameters=[{"operator_health_url": ParameterValue(
                LaunchConfiguration("operator_health_url"), value_type=str
            )}],
        ),
        _include("salus_description", "description_real.launch.py", {}),
        _include(
            "salus_bringup",
            "real_hardware.launch.py",
            {
                "lidar_profile": LaunchConfiguration("lidar_profile"),
                "fcu_url": fcu_url,
                "ntrip_config_path": ntrip_config_path,
                "ntrip_active_source_id": ntrip_active_source_id,
            },
        ),
        _include(
            "salus_hardware", "battery_real.launch.py",
            {key: LaunchConfiguration(key) for key in (
                "battery_backend", "battery_serial_port", "battery_baud", "battery_address")},
        ),
        _include(
            "salus_control",
            "control_real_uart.launch.py",
            {
                "serial_port": serial_port,
                "enable_wheel_samples": "true",
                "steering_firmware_revision": LaunchConfiguration("steering_firmware_revision"),
                "ota_firmware_revision": LaunchConfiguration("ota_firmware_revision"),
                "steering_maintenance_enabled": LaunchConfiguration(
                    "steering_maintenance_enabled"
                ),
                "allow_steering_friction_trial": LaunchConfiguration(
                    "allow_steering_friction_trial"
                ),
                "experimental_path_brake": LaunchConfiguration("experimental_path_brake"),
                "enable_uart_remote_stop": LaunchConfiguration("enable_uart_remote_stop"),
                "remote_stop_state_file": LaunchConfiguration("remote_stop_state_file"),
            },
        ),
        _include(
            "salus_localization",
            "localization_local_real.launch.py",
            {"wheel_input_topic": "/controller/wheel_samples"},
        ),
        _include(
            "salus_localization",
            "global_localization_real.launch.py",
            {"gnss_guard_mode": LaunchConfiguration("gnss_guard_mode"),
             "allow_float_navigation": LaunchConfiguration("allow_float_navigation")},
        ),
        _include("salus_perception", "perception_real.launch.py",
                 {"lidar_profile": LaunchConfiguration("lidar_profile")}),
        _include(
            "salus_hardware",
            "camera_real.launch.py",
            {
                "camera_backend": LaunchConfiguration("camera_backend"),
                "camera_host": camera_host,
                "camera_port": camera_port,
                "camera_channel": camera_channel,
                "camera_presets_file": camera_presets_file,
            },
        ),
        _include(
            "salus_navigation",
            "navigation_real.launch.py",
            {
                "gnss_guard_mode": LaunchConfiguration("gnss_guard_mode"),
                "experimental_collision_hold": LaunchConfiguration("experimental_collision_hold"),
                "experimental_path_brake": LaunchConfiguration("experimental_path_brake"),
                "real_hybrid_dispatch": LaunchConfiguration("real_hybrid_dispatch"),
                "real_rolling_horizon": LaunchConfiguration("real_rolling_horizon"),
                "patrol_recovery": LaunchConfiguration("patrol_recovery"),
                "early_occupied_bypass": LaunchConfiguration("early_occupied_bypass"),
                "experimental_waypoint_occupancy_evidence": LaunchConfiguration(
                    "experimental_waypoint_occupancy_evidence"),
                "experimental_collision_restart": LaunchConfiguration(
                    "experimental_collision_restart"
                ),
                "route_preference": LaunchConfiguration("route_preference"),
                "patrol_turn_profile": LaunchConfiguration("patrol_turn_profile"),
                "use_keepout": use_keepout,
                "zones_runtime_dir": zones_runtime_dir,
                "patrol_runtime_dir": patrol_runtime_dir,
                "patrol_battery_guard_topic": patrol_battery_guard_topic,
                "patrol_battery_state_topic": patrol_battery_state_topic,
            },
        ),
        _include(
            "salus_web",
            "web_bridge.launch.py",
            {
                "enable_remote_stop": LaunchConfiguration("enable_uart_remote_stop"),
                "enable_remote_link_resume": LaunchConfiguration("enable_remote_link_monitor"),
                "history_path": LaunchConfiguration("web_history_path"),
                "incident_root": LaunchConfiguration("incident_root"),
                "incident_recording": LaunchConfiguration("incident_recording"),
                "routes_file": LaunchConfiguration("web_routes_file"),
                "gps_fix_topic": web_gps_fix_topic,
                "heading_odometry_topic": web_heading_odometry_topic,
                "rtk_sources_config": ntrip_config_path,
                "recordings_config": LaunchConfiguration("recordings_config"),
                "detection_fixes_path": LaunchConfiguration("detection_fixes_path"),
            },
        ),
    ])
