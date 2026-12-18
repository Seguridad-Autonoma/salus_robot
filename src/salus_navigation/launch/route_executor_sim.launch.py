"""Optional route executor over the already-running navigation stack."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    route_execution_mode = LaunchConfiguration("route_execution_mode")
    adaptive_dense_leg_max_m = LaunchConfiguration("adaptive_dense_leg_max_m")
    adaptive_dense_horizon_m = LaunchConfiguration("adaptive_dense_horizon_m")
    nav_goal_horizon_m = LaunchConfiguration("nav_goal_horizon_m")
    route_progress_pose_max_age_s = LaunchConfiguration(
        "route_progress_pose_max_age_s")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("early_occupied_bypass", default_value="true"),
        DeclareLaunchArgument("experimental_waypoint_occupancy_evidence", default_value="false"),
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
        DeclareLaunchArgument("require_fresh_route_start_pose", default_value="false"),
        DeclareLaunchArgument("preview_patrol_entry", default_value="false"),
        Node(
            package="salus_navigation",
            executable="route_executor",
            name="route_executor",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "route_execution_mode": route_execution_mode,
                "sim_rolling_horizon": ParameterValue(
                    EnvironmentVariable("SALUS_SIM_ROLLING_HORIZON", default_value="false"),
                    value_type=bool),
                "require_fresh_route_start_pose": ParameterValue(
                    LaunchConfiguration("require_fresh_route_start_pose"), value_type=bool),
                "require_route_preference_ack": ParameterValue(
                    LaunchConfiguration("require_route_preference_ack"), value_type=bool),
                "preview_patrol_entry": ParameterValue(
                    LaunchConfiguration("preview_patrol_entry"), value_type=bool),
                "short_clearance_retry": ParameterValue(
                    EnvironmentVariable("SALUS_POLO_CONSOLIDATED", default_value="false"),
                    value_type=bool),
                "experimental_adopt_successor": ParameterValue(
                    EnvironmentVariable("SALUS_SIM_ADOPT_SUCCESSOR", default_value="false"),
                    value_type=bool),
                "experimental_successor_probe": ParameterValue(
                    EnvironmentVariable("SALUS_SIM_SUCCESSOR_PROBE", default_value="false"),
                    value_type=bool),
                "experimental_keep_validated_successor": ParameterValue(
                    EnvironmentVariable("SALUS_SIM_KEEP_SUCCESSOR", default_value="false"),
                    value_type=bool),
                "early_occupied_bypass": ParameterValue(
                    LaunchConfiguration("early_occupied_bypass"), value_type=bool),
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
