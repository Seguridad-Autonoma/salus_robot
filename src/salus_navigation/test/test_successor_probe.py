"""Simulation-only preview. No command interfaces are needed."""
from dataclasses import replace
from math import dist, pi
from builtin_interfaces.msg import Time

import pytest
from salus_interfaces.srv import EvaluatePathHealth
from salus_navigation.route_model import PreparedRoute, RouteChunk, RouteWaypoint
from salus_navigation.successor_probe import detours, preview_target, probe_request


def point(i, x):
    return RouteWaypoint(0., 0., 0., i, map_x=x, map_y=0.)


def test_both_sides_keep_endpoint_and_minimum_radius():
    paths = list(detours((-14., 0.), 0., point(2, 0.), point(3, 90.)))
    assert len(paths) == 2
    for side, radius, points in paths:
        assert radius >= 4.
        assert points[0] == pytest.approx((-14., 0.))
        assert points[-1] == pytest.approx((90., 0.))
        assert min(points, key=lambda xy: abs(xy[0]))[1] == pytest.approx(side * 3.4)
        assert max(dist(a, b) for a, b in zip(points, points[1:])) < .5
        request = probe_request(points, point(3, 90.), Time(sec=5))
        assert request.context == EvaluatePathHealth.Request.PROBE
        assert request.path.header.frame_id == "map"
        assert request.goals[0].pose.position.x == 90.


@pytest.mark.parametrize("x,heading", [(-4., 0.), (-13., pi), (-10., float("nan"))])
def test_no_tight_or_reversed_departure(x, heading):
    assert not list(detours((x, 0.), heading, point(2, 0.), point(3, 90.)))


@pytest.mark.parametrize("changes", [{"role": "hard"}, {"action_json": "{}"},
                                      {"yaw_explicit": True}, {"key": False}])
def test_protected_checkpoint_is_never_a_preview_origin(changes):
    p = replace(point(2, 0.), **changes)
    assert preview_target(*mission(p)) is None


def mission(p):
    q = point(3, 90.)
    route = PreparedRoute((q, p), True, 2, 35., 120., 5)
    chunk = RouteChunk((p,), 1, 1, 0, (0,))
    return route, chunk, ("p", 0, 2), (-14., 0.), 120.


def test_wrap_and_horizon():
    args = mission(point(2, 0.))
    assert preview_target(*args).input_index == 3
    assert preview_target(*args[:-1], 50.) is None
    assert preview_target(*args[:2], ("p", 1, 2), *args[3:]) is None


def test_shadow_query_preserves_goal_and_marks_late_results():
    from concurrent.futures import Future
    from threading import RLock
    from types import SimpleNamespace as Obj
    from unittest.mock import Mock

    from rclpy.time import Time as ClockTime
    from salus_interfaces.msg import PathHealth
    from salus_navigation.route_executor_node import RouteExecutorNode
    from salus_navigation.route_model import RoutePhase

    route, chunk, key, start, horizon = mission(point(2, 0.))
    node = object.__new__(RouteExecutorNode)
    node._lock = RLock()
    node._mission = Obj(phase=RoutePhase.ACTIVE, prepared=route, mission_id="p",
                        parent_patrol_id="patrol")
    node._chunk = chunk
    node._waypoint_bypass = node._transit_visit = node._action = None
    node._goal_request_pending = node._collision_stop = False
    node._reached_occurrences = set()
    node._pose_sample_is_fresh = lambda: True
    node._pose_sample = Obj(x=start[0], y=start[1])
    node._pose_heading_deg = 0.
    node._nav_goal_horizon_m = horizon
    node._steady_now = lambda: 10.
    node._arrival_dispatch_ns = 9_000_000_000
    node._retry_data_block = lambda now: ""
    node._goal_epoch = 3
    node._probed_occurrence = None
    node.get_clock = lambda: Obj(now=lambda: ClockTime(seconds=10))
    log = Mock()
    node.get_logger = lambda: log
    node._successor_probe = Mock()
    left, right = Future(), Future()
    node._successor_probe.call_async.side_effect = [left, right]
    msg = PathHealth(state=PathHealth.REPLAN, reason="far_obstacle_observed", stamp=Time(sec=10))
    node._on_path_health(msg)
    msg.reason = "far_obstacle_persistent"
    msg.stamp = Time(sec=8)
    node._on_path_health(msg)
    node._successor_probe.call_async.assert_not_called()
    msg.stamp = Time(sec=10)
    node._on_path_health(msg)
    node._on_path_health(msg)
    calls = node._successor_probe.call_async.call_args_list
    assert len(calls) == 2
    assert all(c.args[0].context == EvaluatePathHealth.Request.PROBE for c in calls)
    response = Obj(health=PathHealth(state=PathHealth.KEEP_PATH, reason="path_healthy"))
    left.set_result(response)
    assert "current=True" in log.info.call_args.args[0]
    assert node._chunk is chunk and node._goal_epoch == 3
    node._goal_epoch += 1
    right.set_result(response)
    assert "current=False" in log.info.call_args.args[0]
    assert node._waypoint_bypass is None and node._reached_occurrences == set()
