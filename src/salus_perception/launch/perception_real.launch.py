"""Real RS16 perception pipeline, without owning the sensor or TF."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    enhanced = ParameterValue(
        EqualsSubstitution(LaunchConfiguration("lidar_profile"), "enhanced"), value_type=bool
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("lidar_profile", default_value="legacy",
                                  choices=["legacy", "enhanced"]),
            Node(
                package="salus_perception",
                executable="scan_ground_filter",
                name="scan_ground_filter",
                output="screen",
                parameters=[
                    {
                        "native_classifier": True,
                        "point_deskew": enhanced,
                        "ring_support": enhanced,
                        "input_topic": "/scan_3d",
                        "output_topic": "/obstacles_cloud",
                        "target_frame": "base_footprint",
                        "vehicle_wheel_base_m": 0.90,
                        "profile": "urban",
                        "global_slope_max_angle_deg": 10.0,
                        "local_slope_max_angle_deg": 13.0,
                        "radial_divider_angle_deg": 1.0,
                        "split_points_distance_tolerance": 0.20,
                        "split_height_distance": 0.20,
                        "use_virtual_ground_point": True,
                        "range_max": 20.0,
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                name="pointcloud_to_laserscan",
                output="screen",
                remappings=[
                    ("cloud_in", "/obstacles_cloud"),
                    ("scan", "/scan"),
                ],
                parameters=[
                    {
                        "target_frame": "base_footprint",
                        "transform_tolerance": 0.1,
                        "min_height": -0.1,
                        "max_height": 1.6,
                        # Nominal RS16 revolution at 10 Hz. Bins are not acquisition order.
                        "scan_time": 0.1,
                        "angle_min": -1.5707963,
                        "angle_max": 1.5707963,
                        "angle_increment": 0.00872665,
                        "range_min": 0.4,
                        "range_max": 20.0,
                        "use_inf": True,
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="salus_perception",
                executable="scan_noise_filter",
                name="scan_noise_filter",
                output="screen",
                parameters=[
                    {
                        "ring_support": enhanced,
                        "input_topic": "/scan",
                        "output_topic": "/scan_clean",
                        "range_min": 0.4,
                        "range_max": 20.0,
                        "speckle_window": 2,
                        "speckle_max_range": 12.0,
                        "max_deviation_m": 0.30,
                        "use_sim_time": False,
                    }
                ],
            ),
        ]
    )
