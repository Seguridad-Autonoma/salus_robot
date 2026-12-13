import json, time
import rclpy
from lifecycle_msgs.srv import GetState
from salus_interfaces.srv import (
    GetPatrolMissionState,
    GetRouteMissionState,
    SetRouteMissionLL,
)

rclpy.init()
node = rclpy.create_node("polo_trial_monitor")


def client(typ, name):
    c = node.create_client(typ, name)
    if not c.wait_for_service(timeout_sec=120):
        raise RuntimeError(f"Servicio no disponible: {name}")
    return c


def call(c, request):
    f = c.call_async(request)
    rclpy.spin_until_future_complete(node, f, timeout_sec=20)
    if not f.done():
        raise TimeoutError(c.srv_name)
    return f.result()


for name in ("planner_server", "bt_navigator", "controller_server"):
    lifecycle = client(GetState, f"/{name}/get_state")
    until = time.monotonic() + 120
    while call(lifecycle, GetState.Request()).current_state.label != "active":
        if time.monotonic() >= until:
            raise TimeoutError(name)
        time.sleep(1)

start = client(SetRouteMissionLL, "/route_executor/set_route_mission_ll")
patrol = client(GetPatrolMissionState, "/route_executor/get_patrol_mission_state")
route = client(GetRouteMissionState, "/route_executor/get_route_mission_state")
if call(route, GetRouteMissionState.Request()).active:
    raise RuntimeError("Ya hay una patrulla activa")
with open("/polo/patrol_mission_private.json") as stream:
    doc = json.load(stream)["PatrullaSencillaPolo"]
points = doc["waypoints"]
req = SetRouteMissionLL.Request()
req.lats = [float(p["x"]) for p in points]
req.lons = [float(p["y"]) for p in points]
req.yaws_deg = [float("nan") for p in points]
req.auto_yaw_policy = "route_tangent"
req.waypoint_action_jsons = [json.dumps(p.get("actions", [])) for p in points]
req.waypoint_roles = ["normal"] * len(points)
req.loop = True
result = call(start, req)
print(
    f"accepted={result.ok} preparation={result.preparation_id} waypoints={result.input_waypoint_count} error={result.error}",
    flush=True,
)
if not result.ok:
    raise SystemExit(1)
last = None
while rclpy.ok():
    p = call(patrol, GetPatrolMissionState.Request())
    r = call(route, GetRouteMissionState.Request())
    state = (
        p.phase,
        p.status,
        r.status,
        r.loop_iteration,
        r.current_checkpoint_index,
        r.reached_checkpoint_count,
        r.input_waypoint_count,
        r.blocked_reason_code,
    )
    if state != last:
        print(time.strftime("%H:%M:%S"), state, flush=True)
        last = state
    time.sleep(2)
