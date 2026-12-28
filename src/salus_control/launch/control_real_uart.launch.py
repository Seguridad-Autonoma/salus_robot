"""
Single-authority UART controller profile for the physical MVP cutover.

This launch deliberately contains only the controller that consumes the
authoritative legacy ``/cmd_vel_final`` contract and owns the ESP32 UART. It
must never be composed with read-only or shadow profiles.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    serial_port = LaunchConfiguration("serial_port")
    return LaunchDescription(
        [
            DeclareLaunchArgument("steering_firmware_revision", default_value=""),
            DeclareLaunchArgument("ota_firmware_revision", default_value=""),
            DeclareLaunchArgument("allow_steering_friction_trial", default_value="false"),
            DeclareLaunchArgument("steering_maintenance_enabled", default_value="false"),
            DeclareLaunchArgument("serial_port", default_value="auto"),
            DeclareLaunchArgument("enable_wheel_samples", default_value="false"),
            DeclareLaunchArgument("battery_source", default_value="external"),
            DeclareLaunchArgument(
                "experimental_path_brake", default_value="false", choices=["false", "true"]
            ),
            DeclareLaunchArgument("enable_uart_remote_stop", default_value="false"),
            DeclareLaunchArgument("remote_stop_state_file", default_value=""),
            Node(
                package="salus_control",
                executable="controller_server_node",
                name="salus_controller",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "transport_backend": "uart",
                        "enable_wheel_samples": ParameterValue(
                            LaunchConfiguration("enable_wheel_samples"), value_type=bool
                        ),
                        "ota_firmware_revision": ParameterValue(
                            LaunchConfiguration("ota_firmware_revision"), value_type=str
                        ),
                        "steering_firmware_revision": LaunchConfiguration(
                            "steering_firmware_revision"
                        ),
                        "allow_steering_friction_trial": ParameterValue(
                            LaunchConfiguration("allow_steering_friction_trial"), value_type=bool
                        ),
                        "steering_maintenance_enabled": ParameterValue(
                            LaunchConfiguration("steering_maintenance_enabled"), value_type=bool
                        ),
                        "experimental_path_brake": ParameterValue(
                            LaunchConfiguration("experimental_path_brake"), value_type=bool
                        ),
                        "enable_uart_remote_stop": ParameterValue(
                            LaunchConfiguration("enable_uart_remote_stop"), value_type=bool
                        ),
                        "remote_stop_state_file": LaunchConfiguration("remote_stop_state_file"),
                        "battery_source": LaunchConfiguration("battery_source"),
                        "command_input_mode": "legacy_cmd_vel",
                        "serial_port": serial_port,
                        "serial_baud": 115200,
                        "serial_tx_hz": 50.0,
                        "max_reverse_mps": 1.30,
                        "wheelbase_m": 0.94,
                        "steering_limit_rad": 0.5235987756,
                        "operational_steering_limit_rad": 0.3141592654,
                        "manual_operational_steering_limit_rad": 0.5235987756,
                        "vx_deadband_mps": 0.10,
                        "vx_min_effective_mps": 0.75,
                        "invert_steer_from_cmd_vel": True,
                    }
                ],
            ),
        ]
    )
