"""Replay the terminal Nav2 result and path-health sequence from issue #355."""

from concurrent.futures import Future
from unittest.mock import Mock

import pytest
import rclpy
from salus_interfaces.msg import NavTelemetry, PathHealth, WaypointArrival
from salus_interfaces.srv import SetNavGoalLL

from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import PreparedRoute, RouteChunk, RouteMission, RoutePhase, RouteWaypoint
from salus_navigation.route_recovery import BlockedRecoveryPolicy


@pytest.fixture
def rover(request):
    rclpy.init()
    # Pytest runs finalizers in reverse order, including after setup failures.
    request.addfinalizer(rclpy.shutdown)
    node = RouteExecutorNode()
    request.addfinalizer(node.destroy_node)
    point = RouteWaypoint(-31.4, -64.2, 0.0, 0, map_x=20.0, map_y=0.0)
    node._mission = RouteMission(
        prepared=PreparedRoute((point,), False, 1, 0.0, 20.0, 1),
        phase=RoutePhase.ACTIVE, mission_id="obstacle-replay",
    )
    node._chunk = RouteChunk((point,), 0, 1, 0)
    node._recovery = BlockedRecoveryPolicy(persistence_s=0, retry_wait_s=1)
    node._steady_now = Mock(return_value=0.0)
    node._event = Mock()
    node._cancel_goal = Mock()
    node._brake = Mock()
    node._set_goal = Mock()
    return node


def path_health(node, reason, *, healthy=False):
    return PathHealth(
        stamp=node.get_clock().now().to_msg(),
        state=PathHealth.KEEP_PATH if healthy else PathHealth.STOP_AND_WAIT,
        reason=reason,
        checked_samples=10 if healthy else 0,
    )


def abort(node, event_id):
    node._on_telemetry(NavTelemetry(
        nav_result_text="aborted", nav_result_event_id=event_id,
        failure_code="NAV_ABORTED",
    ))


def inputs(node, reason="inputs_fresh"):
    node._on_path_inputs(path_health(node, reason, healthy=reason == "inputs_fresh"))


def start_recovery(node):
    node._on_path_health(path_health(node, "candidate_invalid:clearance_degraded"))
    abort(node, 1)
    for now in (0.0, 0.1):
        tick(node, now)


def tick(node, now, input_reason="inputs_fresh"):
    node._steady_now.return_value = now
    inputs(node, input_reason)
    node._tick_recovery()


def adopt_plan(node):
    evidence = WaypointArrival(kind=WaypointArrival.PLAN_ADOPTED)
    evidence.header.frame_id = "map"
    evidence.plan_stamp = node.get_clock().now().to_msg()
    node._on_arrival_evidence(evidence)


def accept_request(node, event_floor):
    response = Future()
    response.set_result(SetNavGoalLL.Response(ok=True, goal_event_id=event_floor))
    node._on_goal_request(response, node._goal_epoch)


def test_obstacle_removed_after_first_retry(rover):
    start_recovery(rover)
    tick(rover, 1.2)
    assert rover._recovery.snapshot(1.2).state.value == "RECOVERING"
    assert rover._set_goal.call_async.call_count == 1

    accept_request(rover, 2)
    assert rover._recovery.snapshot(1.2).state.value == "RECOVERING"
    rover._on_path_health(path_health(rover, "candidate_invalid:clearance_degraded"))
    abort(rover, 3)
    tick(rover, 2.4)
    assert rover._set_goal.call_async.call_count == 2
    requests = [call.args[0] for call in rover._set_goal.call_async.call_args_list]
    assert list(requests[0].lats) == list(requests[1].lats) == [-31.4]
    assert list(requests[0].lons) == list(requests[1].lons) == [-64.2]
    assert rover._mission.target_index == 0

    accept_request(rover, 4)
    rover._on_path_health(path_health(rover, "path_healthy", healthy=True))
    tick(rover, 2.5)
    assert rover._recovery.snapshot(2.5).state.value == "RECOVERING"
    adopt_plan(rover)
    tick(rover, 2.6)
    assert rover._recovery.snapshot(2.6).state.value == "RECOVERING"
    rover._on_path_health(path_health(rover, "path_healthy", healthy=True))
    tick(rover, 2.7)
    assert rover._recovery.snapshot(2.7).state.value == "CLEAR"
    assert rover._mission.reached == 0
    rover._cancel_goal.call_async.assert_not_called()


@pytest.mark.parametrize("reason,expected", [
    ("costmap_stale", "COSTMAP_STALE"),
    ("tf_unavailable", "TF_STALE"),
])
def test_stale_inputs_wait_without_spending_a_retry(rover, reason, expected):
    start_recovery(rover)
    tick(rover, 1.2, reason)
    tick(rover, 8.0, reason)
    decision = rover._recovery.snapshot(8.0)
    assert (decision.state.value, decision.reason, decision.attempt) == (
        "WAITING_DATA", expected, 0,
    )
    rover._set_goal.call_async.assert_not_called()
    assert any(call.args[1] == "ROUTE_BLOCKED_WAITING_DATA"
               and call.kwargs["reason"] == expected for call in rover._event.call_args_list)

    tick(rover, 8.2)
    decision = rover._recovery.snapshot(8.2)
    assert (decision.state.value, decision.reason, decision.attempt) == (
        "RECOVERING", "candidate_invalid:clearance_degraded", 1,
    )
    rover._set_goal.call_async.assert_called_once()


def test_missing_freshness_heartbeat_holds_retry(rover):
    start_recovery(rover)
    rover._steady_now.return_value = 2.0
    rover._tick_recovery()
    assert rover._recovery.snapshot(2.0).reason == "PATH_INPUTS_UNAVAILABLE"
    rover._set_goal.call_async.assert_not_called()


def test_persistent_obstacle_requires_operator_after_three_rejected_retries(rover):
    start_recovery(rover)
    for attempt in range(1, 4):
        tick(rover, attempt * 1.2)
        decision = rover._recovery.snapshot(attempt * 1.2)
        assert (decision.state.value, decision.attempt) == ("RECOVERING", attempt)
        accept_request(rover, 2 * attempt)
        rover._on_path_health(path_health(rover, "candidate_invalid:clearance_degraded"))
        abort(rover, 2 * attempt + 1)

    tick(rover, 10.0)
    decision = rover._recovery.snapshot(10.0)
    assert (decision.state.value, decision.reason, decision.attempt) == (
        "NEEDS_OPERATOR", "candidate_invalid:clearance_degraded", 3,
    )
    assert rover._set_goal.call_async.call_count == 3
    assert rover._mission.target_index == rover._mission.reached == 0
    assert any(call.args[1] == "ROUTE_BLOCKED_NEEDS_OPERATOR"
               and call.kwargs["attempts"] == 3 for call in rover._event.call_args_list)


def test_retry_aborted_with_stale_costmap_returns_to_data_wait(rover):
    start_recovery(rover)
    tick(rover, 1.2)
    accept_request(rover, 2)
    rover._on_path_health(path_health(rover, "candidate_invalid:costmap_stale"))
    inputs(rover, "costmap_stale")
    abort(rover, 3)
    tick(rover, 2.4, "costmap_stale")

    decision = rover._recovery.snapshot(2.4)
    assert (decision.state.value, decision.reason, decision.attempt) == (
        "WAITING_DATA", "COSTMAP_STALE", 0,
    )
    rover._set_goal.call_async.assert_called_once()
    tick(rover, 2.5)
    assert rover._recovery.snapshot(2.5).attempt == 1
    assert rover._set_goal.call_async.call_count == 2


def test_unanswered_retry_brakes_and_requires_operator(rover):
    start_recovery(rover)
    tick(rover, 1.2)
    epoch = rover._goal_epoch
    tick(rover, 100.0)
    decision = rover._recovery.snapshot(100.0)
    assert (decision.state.value, decision.reason, decision.attempt) == (
        "NEEDS_OPERATOR", "NAV_GOAL_REQUEST_TIMEOUT", 1,
    )
    rover._cancel_goal.call_async.assert_called_once()
    rover._set_goal.remove_pending_request.assert_called_once_with(rover._set_goal.call_async.return_value)
    assert rover._brake.call_async.call_args.args[0].brake_pct == 100

    delayed = Future()
    delayed.set_result(SetNavGoalLL.Response(ok=True, goal_event_id=2))
    rover._on_goal_request(delayed, epoch)
    rover._on_path_health(path_health(rover, "path_healthy", healthy=True))
    tick(rover, 101.0)
    assert rover._recovery.snapshot(101.0).state.value == "NEEDS_OPERATOR"
    rover._set_goal.call_async.assert_called_once()


def test_reply_after_deadline_cannot_win_race_with_timer(rover):
    start_recovery(rover)
    tick(rover, 1.2)
    request = rover._set_goal.call_async.call_args.args[0]
    assert request.dispatch_deadline_steady_ns > 0

    rover._steady_now.return_value = 100.0
    accept_request(rover, 2)

    decision = rover._recovery.snapshot(100.0)
    assert decision.state.value == "NEEDS_OPERATOR"
    assert decision.reason == "NAV_GOAL_REQUEST_TIMEOUT"
    assert rover._goal_result_event_floor < 2
    rover._cancel_goal.call_async.assert_called_once()


@pytest.mark.parametrize("accept_last", [True, False])
def test_clearance_retry_omits_only_generated_point(rover, accept_last):
    generated = RouteWaypoint(-31.42434, -64.10090, 174.97, 49, key=False,
                              map_x=13311.455902, map_y=6816.880783)
    checkpoint = RouteWaypoint(-31.42432, -64.10110, -167.11, 50,
                               map_x=13292.213285, map_y=6818.574920)
    points = (generated, checkpoint)
    rover._mission.prepared = PreparedRoute(points, True, 2, 35., 60., 5)
    rover._chunk = RouteChunk(points, 0, 1, 0, (0,))
    rover._pose_sample_is_fresh = Mock(return_value=True)
    start_recovery(rover)

    for attempt in range(1, 5):
        tick(rover, 1.2 * attempt)
        request = rover._set_goal.call_async.call_args.args[0]
        assert list(request.lats) == [checkpoint.lat]
        assert list(request.lons) == [checkpoint.lon]
        assert request.dispatch_deadline_steady_ns > 0
        assert rover._chunk.checkpoint_occurrences == ((0, 50, 0),)
        assert rover._mission.prepared.waypoints == points
        assert rover._mission.target_index == 1
        assert rover._mission.reached == 0
        accept_request(rover, 2 * attempt)
        if accept_last and attempt == 4:
            adopt_plan(rover)
            rover._on_path_health(path_health(rover, "path_healthy", healthy=True))
            tick(rover, 4.9)
        else:
            rover._on_path_health(path_health(rover, "candidate_invalid:clearance_degraded"))
            abort(rover, 2 * attempt + 1)

    tick(rover, 10.)
    assert rover._set_goal.call_async.call_count == 4
    assert rover._recovery.snapshot(10.).state.value == (
        "CLEAR" if accept_last else "NEEDS_OPERATOR")
    assert any(call.kwargs.get("trim_reason") == "synthetic_prefix_clearance"
               for call in rover._event.call_args_list)


def test_no_valid_path_replans_to_real_checkpoint_without_clearing_costmaps(rover):
    checkpoint = rover._chunk.waypoints[0]
    generated = RouteWaypoint(-31.41, -64.21, 0., 0, key=False, map_x=5., map_y=0.)
    points = (generated, checkpoint)
    rover._mission.prepared = PreparedRoute(points, False, 2, 35., 60., 5)
    rover._chunk = RouteChunk(points, 0, 1, 0, (0,))
    rover._pose_sample_is_fresh = Mock(return_value=True)
    rover._on_telemetry(NavTelemetry(
        nav_result_text="aborted", nav_result_event_id=1, failure_code="NO_VALID_PATH"))
    tick(rover, 0.)
    assert rover._recovery.attempt == 0
    assert rover._recovery_clears is None
    request = rover._set_goal.call_async.call_args.args[0]
    assert list(request.lats) == [checkpoint.lat]
    assert rover._mission.reached == 0
    assert rover._mission.target_index == 1


def test_optional_prefix_requires_real_destination_and_preserves_its_retries():
    from dataclasses import replace
    from salus_navigation.route_executor_node import chunk_goal_request
    from salus_navigation.route_recovery import RecoveryAction, RecoveryObservation

    key = RouteWaypoint(-31., -64., 0., 1, map_x=40., map_y=0.)
    guide = replace(key, key=False, map_x=20.)
    for points, optional in [
        ((guide, guide, key), True), ((key, guide), False), ((guide,), False),
    ]:
        route = PreparedRoute(points, False, 2, 35., 60., 5)
        chunk = RouteChunk(points, 0, len(points)-1, 0)
        assert chunk_goal_request(chunk, route).optional_prefix == optional
    failure = RecoveryObservation(now_s=0., nav_failure_code="NO_VALID_PATH",
                                  optional_prefix=True)
    for guard in [dict(collision_stop=True), dict(tf_fresh=False),
                  dict(costmap_fresh=False), dict(optional_prefix=False)]:
        policy = BlockedRecoveryPolicy()
        assert policy.observe(replace(failure, **guard)).action != RecoveryAction.BEGIN_RETRY
    policy = BlockedRecoveryPolicy()
    assert policy.observe(failure).action == RecoveryAction.BEGIN_RETRY
    assert policy.attempt == 0
    for attempt in range(1, 4):
        policy.finish_retry(now_s=10.*(attempt-1), accepted=False)
        result = policy.observe(replace(failure, optional_prefix=False, now_s=10.*attempt))
        assert result.action == RecoveryAction.BEGIN_RETRY
        assert result.attempt == attempt


@pytest.mark.parametrize("clear,stale,expected", [
    (True, False, [4.]), (True, True, [4., 22.]), (False, False, [4., 22.]),
])
def test_clearance_retry_preserves_near_checkpoint_before_narrow_section(rover, clear, stale, expected):
    from types import SimpleNamespace
    from salus_navigation.route_chunker import next_start

    first = RouteWaypoint(-31.4, -64.2, 0., 1, map_x=4., map_y=0.)
    second = RouteWaypoint(-31.4, -64.1, 0., 2, map_x=22., map_y=0.)
    points = (first, second)
    rover._mission.prepared = PreparedRoute(points, True, 2, 35., 60., 5)
    rover._mission.parent_patrol_id = "patrol"
    rover._chunk = RouteChunk(points, 0, 1, 0, (0, 0))
    rover._early_occupied_bypass = True
    rover._pose_sample = SimpleNamespace(x=0., y=0.)
    rover._pose_sample_is_fresh = lambda: True
    rover._waypoint_occupancy = Mock()
    rover._waypoint_occupancy.cleared.return_value = clear
    rover._waypoint_occupancy.confirmed.return_value = False
    rover._guide_map = (SimpleNamespace(stamp_s=rover.get_clock().now().nanoseconds * 1e-9),
                        0. if stale else 1.)
    start_recovery(rover)
    tick(rover, 1.2)
    assert list(rover._set_goal.call_async.call_args.args[0].map_xs) == expected
    assert rover._chunk.start == rover._mission.target_index == 0
    assert next_start(rover._mission.prepared, rover._chunk) == len(expected) % 2
    assert not rover._reached_occurrences


@pytest.mark.parametrize("guard", ["", "no_credit", "old_map", "known_block", "unknown",
                                   "near", "far", "action", "rolling", "later", "closure"])
def test_margin_retry_approaches_only_from_credited_leg(rover, guard):
    from dataclasses import replace
    from types import SimpleNamespace
    from salus_navigation.path_health import CostmapView
    from salus_navigation.route_chunker import next_start

    a = RouteWaypoint(0., 0., 0., 1, map_x=0., map_y=0.)
    x = {"near": 18., "far": 21.}.get(guard, 19.)
    b = replace(a, input_index=2, map_x=x, action_json="[]" if guard == "action" else "")
    c = replace(a, input_index=3, map_x=38.)
    points = (a, b, c)
    closure = guard == "closure"
    route = PreparedRoute((b, c, a) if closure else points, True, 3, 35., 60., 5)
    rover._mission.prepared = route
    rover._mission.parent_patrol_id = "patrol"
    rover._mission.target_index = start = 2 if closure else 0
    rover._chunk = RouteChunk(points, start, 1 if closure else 2, 0,
                              (0, int(closure), int(closure)), rolling=guard == "rolling")
    rover._early_occupied_bypass = True
    rover._pose_sample = SimpleNamespace(x=.2 if guard != "near" else 0., y=0.)
    rover._pose_sample_is_fresh = lambda: True
    rover._waypoint_occupancy = Mock()
    rover._waypoint_occupancy.cleared.return_value = True
    cells = bytearray(200 * 40)
    cells[20 * 200 + 52] = {"known_block": 254, "unknown": 255}.get(guard, 0)
    grid = CostmapView(.25, 200, 40, -5., -5., rover.get_clock().now().nanoseconds * 1e-9,
                       bytes(cells))
    rover._guide_map = (grid, 0. if guard == "old_map" else 1.)
    rover._steady_now.return_value = 1.2
    credits = set() if guard == "no_credit" else {(rover._mission.mission_id, 0, 1)}
    rover._reached_occurrences = credits.copy()
    rover._send_chunk = Mock()
    rover._begin_recovery_retry(SimpleNamespace(
        reason="candidate_invalid:clearance_degraded", attempt=2 if guard == "later" else 1))
    rover._send_chunk.assert_called_once_with(require_validated_path=True)
    assert rover._mission.prepared == route and rover._reached_occurrences == credits
    if guard:
        assert rover._chunk.waypoints == (points[1:] if credits else (a,))
        return
    assert not rover._chunk.checkpoint_occurrences
    assert [p.map_x for p in rover._chunk.waypoints] == [8.]
    assert next_start(route, rover._chunk) == 1
    rover._target_offset = 0
    rover._dispatch = Mock()
    rover._complete_current_chunk("nav2_succeeded")
    assert rover._mission.target_index == 1 and rover._mission.loop_iteration == 0
    assert rover._reached_occurrences == credits
