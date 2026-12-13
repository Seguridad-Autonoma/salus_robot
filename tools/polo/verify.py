import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

rclpy.init()
n = rclpy.create_node("verify_polo")
for name, keys in {
    "planner_server": "GridBased.minimum_turning_radius DirectCandidate.minimum_turning_radius DirectCandidate.analytic_expansion_max_length GridBased.angle_quantization_bins",
    "controller_server": "FollowPath.plugin general_goal_checker.plugin FollowPath.desired_linear_vel",
    "global_costmap/global_costmap": "route_preference_layer.enabled obstacle_layer.scan.obstacle_max_range resolution",
    "route_executor": "require_route_preference_ack preview_patrol_entry require_fresh_route_start_pose experimental_waypoint_occupancy_evidence route_execution_mode",
    "bt_navigator": "default_nav_through_poses_bt_xml",
}.items():
    c = n.create_client(GetParameters, "/" + name + "/get_parameters")
    if not c.wait_for_service(timeout_sec=3):
        print(name, "missing")
        continue
    f = c.call_async(GetParameters.Request(names=keys.split()))
    rclpy.spin_until_future_complete(n, f, timeout_sec=3)
    print(name, [parameter_value_to_python(v) for v in f.result().values])
