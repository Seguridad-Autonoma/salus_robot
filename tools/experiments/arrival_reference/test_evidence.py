"""Run against the simulation overlay with the route executor patch applied."""

from contextlib import nullcontext
from types import SimpleNamespace as NS

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from salus_navigation.route_executor_node import RouteExecutorNode


def test_arrival_evidence_requires_active_plan_and_fresh_matching_pose():
    route = NS(
        _arrival_dispatch_ns=1_000_000_000,
        _arrival_plan_ns=None,
        _arrival_measurement=None,
        _lock=nullcontext(),
        _collision_stop=False,
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_100_000_000)),
        _chunk=NS(waypoints=[NS(map_x=10.0, map_y=0.0, input_index=0)]),
        _mission=NS(mission_id="test", chunk_id=1),
        _event=lambda *args, **kwargs: None,
    )

    def record(kind, plan, stamp=2, **coordinates):
        message = DiagnosticArray()
        message.header.frame_id = "map"
        message.header.stamp.sec = stamp
        message.status = [DiagnosticStatus(name=kind, values=[
            KeyValue(key=key, value=str(value))
            for key, value in {"plan_stamp_ns": plan, **coordinates}.items()
        ])]
        RouteExecutorNode._on_arrival_evidence(route, message)

    coordinates = dict(goal_x=10, goal_y=0, robot_x=8, robot_y=0)
    record("plan_adopted", 900_000_000)
    assert route._arrival_plan_ns is None
    record("plan_adopted", 1_100_000_000)
    record("arrival_confirmed", 1_200_000_000, **coordinates)
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    record("arrival_confirmed", 1_100_000_000, stamp=1, **coordinates)
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    record("arrival_confirmed", 1_100_000_000, **(coordinates | {"goal_x": 11}))
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    record("arrival_confirmed", 1_100_000_000, **(coordinates | {"robot_x": 7.49}))
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    record("arrival_confirmed", 1_100_000_000, **coordinates)
    route._collision_stop = True
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    route._collision_stop = False
    assert RouteExecutorNode._shared_arrival_pose(route) == (8.0, 0.0)
    assert RouteExecutorNode._shared_arrival_pose(route) is None
