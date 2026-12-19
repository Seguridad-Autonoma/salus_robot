"""Launch the Cockpit-compatible ROS/WebSocket bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("recordings_config", default_value=""),
        DeclareLaunchArgument("detection_fixes_path", default_value=""),
        DeclareLaunchArgument("ws_host", default_value="0.0.0.0"),
        DeclareLaunchArgument("ws_port", default_value="8766"),
        DeclareLaunchArgument("enable_control_lock", default_value="true"),
        DeclareLaunchArgument("enable_remote_stop", default_value="false"),
        DeclareLaunchArgument("enable_remote_link_resume", default_value="false"),
        DeclareLaunchArgument("control_lock_start_locked", default_value="true"),
        DeclareLaunchArgument("control_lock_heartbeat_timeout_s", default_value="2.5"),
        DeclareLaunchArgument("service_timeout_s", default_value="5.0"),
        DeclareLaunchArgument("service_discovery_timeout_s", default_value="5.0"),
        DeclareLaunchArgument("long_service_timeout_s", default_value="20.0"),
        DeclareLaunchArgument(
            "required_service_startup_timeout_s", default_value="20.0"
        ),
        DeclareLaunchArgument("require_camera_service", default_value="false"),
        DeclareLaunchArgument("telemetry_profile", default_value="compact"),
        DeclareLaunchArgument("compact_telemetry_hz", default_value="2.0"),
        DeclareLaunchArgument("heading_odometry_topic", default_value="/odometry/local"),
        DeclareLaunchArgument("gps_fix_topic", default_value="/gps/fix"),
        DeclareLaunchArgument("scan_preview_topic", default_value="/scan_preview"),
        DeclareLaunchArgument("scan_preview_enabled", default_value="true"),
        DeclareLaunchArgument(
            "rtk_sources_config",
            default_value="",
            description="Read-only private NTRIP config; only source id and label reach Cockpit",
        ),
        DeclareLaunchArgument("rtk_rtcm_stale_timeout_s", default_value="10.0"),
        DeclareLaunchArgument("waypoints_file", default_value="runtime/web/waypoints.yaml"),
        DeclareLaunchArgument("history_path", default_value=""),
        DeclareLaunchArgument("incident_recording", default_value="false"),
        DeclareLaunchArgument("incident_root", default_value=""),
        DeclareLaunchArgument("history_robot", default_value="salus"),
        DeclareLaunchArgument("routes_file", default_value="",
                              description="Shared route library; empty uses routes.json beside waypoints_file"),
        Node(
            package="salus_web",
            executable="web_bridge",
            name="salus_web_gateway",
            output="screen",
            parameters=[{
                "ws_host": LaunchConfiguration("ws_host"),
                "ws_port": LaunchConfiguration("ws_port"),
                "enable_control_lock": LaunchConfiguration("enable_control_lock"),
                "enable_remote_stop": LaunchConfiguration("enable_remote_stop"),
                "enable_remote_link_resume": LaunchConfiguration("enable_remote_link_resume"),
                "control_lock_start_locked": LaunchConfiguration(
                    "control_lock_start_locked"
                ),
                "control_lock_heartbeat_timeout_s": LaunchConfiguration(
                    "control_lock_heartbeat_timeout_s"
                ),
                "service_timeout_s": LaunchConfiguration("service_timeout_s"),
                "service_discovery_timeout_s": LaunchConfiguration(
                    "service_discovery_timeout_s"
                ),
                "long_service_timeout_s": LaunchConfiguration(
                    "long_service_timeout_s"
                ),
                "required_service_startup_timeout_s": LaunchConfiguration(
                    "required_service_startup_timeout_s"
                ),
                "require_camera_service": LaunchConfiguration(
                    "require_camera_service"
                ),
                "telemetry_profile": LaunchConfiguration("telemetry_profile"),
                "compact_telemetry_hz": LaunchConfiguration("compact_telemetry_hz"),
                "heading_odometry_topic": LaunchConfiguration("heading_odometry_topic"),
                "gps_fix_topic": LaunchConfiguration("gps_fix_topic"),
                "scan_preview_topic": LaunchConfiguration("scan_preview_topic"),
                "scan_preview_enabled": LaunchConfiguration("scan_preview_enabled"),
                "recordings_config": LaunchConfiguration("recordings_config"),
                "detection_fixes_path": LaunchConfiguration("detection_fixes_path"),
                "rtk_sources_config": LaunchConfiguration("rtk_sources_config"),
                "rtk_rtcm_stale_timeout_s": LaunchConfiguration(
                    "rtk_rtcm_stale_timeout_s"
                ),
                "waypoints_file": LaunchConfiguration("waypoints_file"),
                "history_path": LaunchConfiguration("history_path"),
                "incident_root": LaunchConfiguration("incident_root"),
                "incident_recording": LaunchConfiguration("incident_recording"),
                "history_robot": LaunchConfiguration("history_robot"),
                "routes_file": LaunchConfiguration("routes_file"),
            }],
        ),
    ])
