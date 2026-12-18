"""Patrol preview. No command interfaces are needed."""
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


@pytest.mark.parametrize("fault", [
    "", "zero_samples", "stale_map", "stale_result", "cleared", "collision", "old_goal",
    "unknown", "changed_successor", "no_ack", "moved", "stop", "wrong_mission", "paused",
])
def test_adoption_requires_current_evidence_and_blocked_approach(fault):
    from types import SimpleNamespace as Obj
    from unittest.mock import Mock

    from salus_interfaces.msg import PathHealth
    from salus_navigation.route_executor_node import RouteExecutorNode
    from test_restart_clearance import grid

    point_now = point(2, 0.)
    route, chunk, key, start, horizon = mission(point_now)
    goal = route.waypoints[0]
    node = object.__new__(RouteExecutorNode)
    node._mission = Obj(prepared=route, parent_patrol_id="patrol", mission_id="p")
    node._chunk = chunk
    node._pose_sample = Obj(x=start[0], y=start[1])
    node._pose_heading_deg = 0.
    node._nav_goal_horizon_m = horizon
    node._waypoint_bypass = node._transit_visit = None
    node._goal_request_pending = node._collision_stop = False
    node._require_preference_ack = node._early_occupied_bypass = True
    node._reached_occurrences = set()
    node._path_health = PathHealth(state=PathHealth.REPLAN, stamp=Time(sec=10),
                                   reason="far_obstacle_persistent")
    node._retry_data_block = lambda now: ""
    node._steady_now = lambda: 11.
    node.get_clock = lambda: Obj(now=lambda: Obj(nanoseconds=10_200_000_000))
    node._guide_map = (grid((-1., 0., 254)), 10.9)
    node._begin_waypoint_bypass = Mock(return_value=True)
    node.get_logger = Mock()
    node._adopt_successor = True
    health = PathHealth(state=PathHealth.KEEP_PATH, reason="path_healthy",
                        checked_samples=500, stamp=Time(sec=10), costmap_age_s=.2)
    side, radius, points = next(detours(start, 0., point_now, goal))
    if fault == "paused":
        node._localization_paused = True
    elif fault == "zero_samples":
        health.checked_samples = 0
    elif fault == "stale_map":
        node._guide_map = (grid((-1., 0., 254), stamp=9.), 10.9)
    elif fault == "stale_result":
        health.stamp = Time(sec=8)
    elif fault == "cleared":
        node._guide_map = (grid(), 10.9)
    elif fault == "collision":
        node._collision_stop = True
    elif fault == "old_goal":
        node._goal_request_pending = True
    elif fault == "unknown":
        node._guide_map = (grid((-1., 0., 254), (-1., .2, 255)), 10.9)
    elif fault == "changed_successor":
        goal = replace(goal, input_index=4)
    elif fault == "no_ack":
        node._require_preference_ack = False
    elif fault == "moved":
        node._pose_sample.x += 2.
    elif fault == "stop":
        health.state = PathHealth.STOP_AND_WAIT
    elif fault == "wrong_mission":
        node._mission.mission_id = "another"
    node._adopt_probed_successor(key, goal, health, points, 0., side)
    if fault:
        node._begin_waypoint_bypass.assert_not_called()
    else:
        node._begin_waypoint_bypass.assert_called_once()
        assert node._begin_waypoint_bypass.call_args.kwargs["reference"] == tuple(points)


def test_probe_returns_measured_evidence_without_publishing():
    from types import SimpleNamespace as Obj
    from unittest.mock import Mock
    from geometry_msgs.msg import Transform
    from rclpy.time import Time as ClockTime
    from salus_navigation.path_health import PathHealthNode, PathHealthPolicy
    from salus_navigation.maneuver_guard import ManeuverConfig
    from test_restart_clearance import grid

    node = object.__new__(PathHealthNode)
    node._policy = PathHealthPolicy()
    node._maneuver_config = ManeuverConfig()
    node._restart_evidence_enabled = False
    node._costmap_frame = "map"
    node._costmap = grid((0., 0., 45), stamp=9.75)
    node._keepout_revision = None
    node._lookup_robot = lambda *args: Transform()
    node._pub = Mock()
    node.get_clock = lambda: Obj(now=lambda: ClockTime(seconds=10))
    req = probe_request([(0., 0.), (1., 0.)], point(1, 1.), Time(sec=10))
    health = node._on_evaluate(req, EvaluatePathHealth.Response()).health
    assert health.reason == "path_healthy"
    assert health.checked_samples > 0 and health.max_cost == 45
    assert health.stamp == Time(sec=10) and health.costmap_age_s == pytest.approx(.25)
    node._pub.publish.assert_not_called()


@pytest.mark.parametrize("stage", ["hold", "cancel"])
@pytest.mark.parametrize("expired", [False, True])
def test_reference_waits_for_hold_and_exact_preference_ack(stage, expired):
    from types import SimpleNamespace as Obj
    from unittest.mock import Mock
    from salus_navigation.route_executor_node import RouteExecutorNode
    from salus_navigation.route_model import RoutePhase

    route, original, key, start, horizon = mission(point(2, 0.))
    target = preview_target(route, original, key, start, horizon)
    chunk = RouteChunk((target,), 0, 0, 1, (1,))
    node = object.__new__(RouteExecutorNode)
    node._mission = Obj(phase=RoutePhase.ACTIVE, prepared=route, chunk_id=1)
    node._chunk = original
    node._entry_preview = node._forward_entry_reference = None
    node._steady_now = lambda: 10.
    node._pose_sample_is_fresh = lambda: True
    node._retry_data_block = lambda now: ""
    node._pending_waypoint_for_occupancy = lambda: (key, original.waypoints[0])
    node._guide_map = (Obj(stamp_s=10.), 10.)
    node.get_clock = lambda: Obj(now=lambda: Obj(nanoseconds=10_000_000_000))
    node._recovery = Mock()
    node._publish_paths = Mock()
    node._send_chunk = Mock()
    reference = tuple(next(detours(start, 0., original.waypoints[0], target))[2])
    future = Mock()
    future.done.return_value = False
    future.result.return_value = Obj(success=True, message="early-test")
    node._waypoint_bypass = dict(stage="hold", early=True, transit="PERSISTENT_APPROACH_BLOCKED",
                                 replacement=chunk, key=key, reference=reference,
                                 future=future, deadline=11.)
    node._tick_waypoint_bypass()
    assert node._chunk is original
    node._send_chunk.assert_not_called()
    future.done.return_value = True
    future.result.return_value.ok = True
    node._early_hold = Mock()
    node._fail_waypoint_bypass = Mock()
    node._waypoint_bypass["stage"] = stage
    for stamp, received in [(8.959, 9.4), (9.8, 9.)]:
        node._guide_map = (Obj(stamp_s=stamp), received)
        node._tick_waypoint_bypass()
        node._fail_waypoint_bypass.assert_not_called()
        node._early_hold.call_async.assert_not_called()
        node._send_chunk.assert_not_called()
        assert node._chunk is original
    if expired:
        node._steady_now = lambda: 11.
        node._tick_waypoint_bypass()
        node._fail_waypoint_bypass.assert_called_once_with("WAYPOINT_BYPASS_TIMEOUT")
        node._early_hold.call_async.assert_not_called()
        node._send_chunk.assert_not_called()
        return
    node._guide_map = (Obj(stamp_s=9.9), 9.9)
    if stage == "cancel":
        node._early_hold.call_async.return_value = future
        node._tick_waypoint_bypass()
        node._early_hold.call_async.assert_called_once()
        node._send_chunk.assert_not_called()
    node._tick_waypoint_bypass()
    assert node._chunk is chunk and node._preference_points() == reference
    node._preference_publication = (10_000_000_000, reference)
    node._preference_ack = (10_000_000_000, reference[1:])
    assert not node._preference_is_applied()
    node._preference_ack = (10_000_000_000, reference)
    assert node._preference_is_applied()
