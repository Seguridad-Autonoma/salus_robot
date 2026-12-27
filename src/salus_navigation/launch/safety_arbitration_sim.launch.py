"""Activate local collision safety and arbitrate commands for simulation."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    config = Path(get_package_share_directory("salus_navigation")) / "config" / "collision_monitor.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("sim_hybrid_dispatch", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("experimental_collision_hold", default_value="false"),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[config, {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_collision_monitor",
            output="screen",
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool), "autostart": True, "node_names": ["collision_monitor"]}],
        ),
        Node(
            package="salus_navigation",
            executable=PythonExpression([
                "'nav_command_server_hybrid_sim' if '", LaunchConfiguration("sim_hybrid_dispatch"),
                "' == 'true' else 'nav_command_server'",
            ]),
            name="nav_command_server",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "forward_cmd_vel_safe_without_goal": True,
                "sim_motion_guard": True,
                "sim_rolling_bt": (
                    str(config.parent / "navigation_rolling.xml")
                    if os.environ.get("SALUS_SIM_ROLLING_HORIZON") == "true" else ""
                ),
                "optional_prefix_bt": (
                    str(config.parent / "navigation_optional_prefix.xml")
                    if os.environ.get("SALUS_DIRECT_PATH_PROBE") == "true" else ""
                ),
                "polo_replan": os.environ.get("SALUS_POLO_CONSOLIDATED") == "true",
                "experimental_collision_hold": ParameterValue(
                    LaunchConfiguration("experimental_collision_hold"), value_type=bool),
            }],
        ),
    ])
