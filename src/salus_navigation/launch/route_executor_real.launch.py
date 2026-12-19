"""Launch the route executor against the already-running real navigation stack."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Expose the existing route API with wall-clock ROS time."""
    use_sim_time = LaunchConfiguration("use_sim_time")
    route_execution_mode = LaunchConfiguration("route_execution_mode")
    adaptive_dense_leg_max_m = LaunchConfiguration("adaptive_dense_leg_max_m")
    adaptive_dense_horizon_m = LaunchConfiguration("adaptive_dense_horizon_m")
    nav_goal_horizon_m = LaunchConfiguration("nav_goal_horizon_m")
    route_progress_pose_max_age_s = LaunchConfiguration(
        "route_progress_pose_max_age_s")
    return LaunchDescription([
        DeclareLaunchArgument("real_rolling_horizon", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("patrol_recovery", default_value="false",
                              choices=["false", "true"]),
        DeclareLaunchArgument("require_gnss_route_ready", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "route_execution_mode",
            default_value="adaptive_dense",
            choices=["single_checkpoint", "legacy_pair", "adaptive_dense"],
        ),
        DeclareLaunchArgument("adaptive_dense_leg_max_m", default_value="20.0"),
        DeclareLaunchArgument("adaptive_dense_horizon_m", default_value="60.0"),
        DeclareLaunchArgument("nav_goal_horizon_m", default_value="120.0"),
        DeclareLaunchArgument(
            "route_progress_pose_max_age_s", default_value="0.5"),
        DeclareLaunchArgument("require_route_preference_ack", default_value="false"),
        DeclareLaunchArgument("preview_patrol_entry", default_value="false"),
        DeclareLaunchArgument(
            "early_occupied_bypass",
            default_value=EnvironmentVariable("SALUS_EARLY_OCCUPIED_BYPASS", default_value="true"),
            choices=["false", "true"]),
        DeclareLaunchArgument(
            "experimental_waypoint_occupancy_evidence", default_value="false", choices=["false", "true"]),
        Node(
            package="salus_navigation",
            executable="route_executor",
            name="route_executor",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "route_execution_mode": route_execution_mode,
                "require_fresh_route_start_pose": True,
                "real_rolling_horizon": ParameterValue(
                    LaunchConfiguration("real_rolling_horizon"), value_type=bool),
                "experimental_successor_probe": ParameterValue(
                    LaunchConfiguration("patrol_recovery"), value_type=bool),
                "experimental_adopt_successor": ParameterValue(
                    LaunchConfiguration("patrol_recovery"), value_type=bool),
                "experimental_keep_validated_successor": ParameterValue(
                    LaunchConfiguration("patrol_recovery"), value_type=bool),
                "short_clearance_retry": ParameterValue(
                    LaunchConfiguration("patrol_recovery"), value_type=bool),
                "require_gnss_route_ready": ParameterValue(
                    LaunchConfiguration("require_gnss_route_ready"), value_type=bool),
                "require_route_preference_ack": ParameterValue(
                    LaunchConfiguration("require_route_preference_ack"), value_type=bool),
                "preview_patrol_entry": ParameterValue(
                    LaunchConfiguration("preview_patrol_entry"), value_type=bool),
                "early_occupied_bypass": ParameterValue(LaunchConfiguration("early_occupied_bypass"), value_type=bool),
                "experimental_waypoint_occupancy_evidence": ParameterValue(
                    LaunchConfiguration("experimental_waypoint_occupancy_evidence"), value_type=bool),
                "adaptive_dense_leg_max_m": ParameterValue(
                    adaptive_dense_leg_max_m, value_type=float),
                "adaptive_dense_horizon_m": ParameterValue(
                    adaptive_dense_horizon_m, value_type=float),
                "nav_goal_horizon_m": ParameterValue(
                    nav_goal_horizon_m, value_type=float),
                "route_progress_pose_max_age_s": ParameterValue(
                    route_progress_pose_max_age_s, value_type=float),
            }],
        ),
    ])
