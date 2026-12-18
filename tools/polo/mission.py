"""Submit Polo using the same wire defaults as Cockpit."""
from salus_web.protocol import OperatorRequest
from salus_web.ros_gateway import build_ros_request


def polo_request(points):
    waypoints = [
        {"lat": p["x"], "lon": p["y"], "actions": p.get("actions", [])}
        for p in points
    ]
    return build_ros_request(
        OperatorRequest("set_route_ll", None, {"waypoints": waypoints, "loop": True})
    )


def simulated_patrol_request(route):
    """Use the patrol coordinator in directed Gazebo runs starting at HOME."""
    from salus_interfaces.srv import SetPatrolMissionLL

    request = SetPatrolMissionLL.Request()
    request.loop_lats = route.lats
    request.loop_lons = route.lons
    request.loop_yaws_deg = route.yaws_deg
    request.loop_waypoint_action_jsons = route.waypoint_action_jsons
    request.home_lat, request.home_lon = route.lats[0], route.lons[0]
    request.home_yaw_deg = 0.0
    # JOIN_LOOP begins after the entry index. Preserve the fixture indices.
    request.depart_entry_loop_index = len(route.lats) - 1
    request.leg_spacing_m = route.leg_spacing_m
    request.chunk_span_m = route.chunk_span_m
    request.chunk_max_waypoints = route.chunk_max_waypoints
    return request
