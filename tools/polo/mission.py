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
