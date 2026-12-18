import json, time
import sys
import rclpy
from mission import polo_request, simulated_patrol_request
from lifecycle_msgs.srv import GetState
from salus_interfaces.srv import (
    GetPatrolMissionState,
    GetRouteMissionState,
    SetRouteMissionLL,
    SetPatrolMissionLL,
)

rclpy.init()
node = rclpy.create_node("polo_trial_monitor")


def client(typ, name):
    c = node.create_client(typ, name)
    if not c.wait_for_service(timeout_sec=120):
        raise RuntimeError(f"Servicio no disponible: {name}")
    return c


def call(c, request, timeout=20):
    f = c.call_async(request)
    rclpy.spin_until_future_complete(node, f, timeout_sec=timeout)
    if not f.done():
        f.cancel()
        raise TimeoutError(c.srv_name)
    return f.result()


def wait_active(name):
    lifecycle = client(GetState, f"/{name}/get_state")
    until = time.monotonic() + 120
    # Only retry read-only lifecycle queries, never mission submission.
    while rclpy.ok():
        remaining = until - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(lifecycle.srv_name)
        try:
            reply = call(lifecycle, GetState.Request(), timeout=min(5., remaining))
            if reply.current_state.label == "active":
                return
        except TimeoutError:
            print(f"Sin respuesta de {lifecycle.srv_name}, se volverá a consultar", flush=True)
        time.sleep(min(1., max(0., until - time.monotonic())))
    raise RuntimeError("ROS se cerró durante la inicialización")


for name in ("planner_server", "bt_navigator", "controller_server"):
    wait_active(name)

coordinated = "--sim-patrol" in sys.argv
start = (client(SetPatrolMissionLL, "/route_executor/set_patrol_mission_ll") if coordinated
         else client(SetRouteMissionLL, "/route_executor/set_route_mission_ll"))
patrol = client(GetPatrolMissionState, "/route_executor/get_patrol_mission_state")
route = client(GetRouteMissionState, "/route_executor/get_route_mission_state")
if (call(route, GetRouteMissionState.Request()).active
        or (coordinated and call(patrol, GetPatrolMissionState.Request()).active)):
    raise RuntimeError("Ya hay una patrulla activa")
with open("/polo/patrol_mission_private.json") as stream:
    doc = json.load(stream)["PatrullaSencillaPolo"]
points = doc["waypoints"]
req = polo_request(points)
if coordinated:
    req = simulated_patrol_request(req)
print(f"spacing={req.leg_spacing_m} span={req.chunk_span_m} max={req.chunk_max_waypoints}", flush=True)
result = call(start, req)
count = result.loop_input_waypoint_count if coordinated else result.input_waypoint_count
print(
    f"accepted={result.ok} preparation={result.preparation_id} waypoints={count} error={result.error}",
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
