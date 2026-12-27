"""Guarded alternatives must not change checkpoint identity or retry ownership."""

from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock
from threading import RLock

import pytest
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Path
from rclpy.time import Time
from salus_interfaces.msg import PathHealth
from salus_interfaces.srv import EvaluatePathHealth

from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import PreparedRoute, RouteChunk, RouteMission, RoutePhase, RouteWaypoint
from salus_navigation.route_recovery import RecoveryState


def corner(**overrides):
    first = RouteWaypoint(0., 0., -38., 3, map_x=20., map_y=-1., **overrides)
    second = RouteWaypoint(0., 0., -82., 4, map_x=23., map_y=-13.)
    route = PreparedRoute((first, second), True, 2, 0., 60., 5, auto_yaw_policy="route_tangent")
    node = object.__new__(RouteExecutorNode)
    node._lock = RLock()
    node._mission = RouteMission(route, RoutePhase.ACTIVE, "test", chunk_id=1)
    node._chunk = RouteChunk((first,), 0, 0, 0)
    node._pose, node._pose_heading_deg = SimpleNamespace(x=0., y=0.), 0.
    node._collision_stop = node._require_preference_ack = False
    node._waypoint_bypass = node._transit_visit = node._entry_preview = None
    node._preview_entry = True
    node._goal_epoch = 0
    node._recovery = SimpleNamespace(state=RecoveryState.RECOVERING,
                                     reason="candidate_invalid:clearance_degraded")
    node.get_clock = Mock(return_value=Mock(now=lambda: Time(seconds=5)))
    node._steady_now = lambda: 5.
    node._pose_sample_is_fresh = lambda: True
    node._retry_data_block = lambda now: ""
    node._event, node._dispatch_chunk, node._pause = Mock(), Mock(), Mock()
    node._planner_trace, node._entry_planner, node._entry_health = Mock(), Mock(), Mock()
    return node


def run_preview(node, admitted, *, stamp=5):
    node._tick_entry_preview()
    action = node._entry_planner.send_goal_async
    goals = action.call_args.args[0].goals
    path = Path(poses=[node._entry_pose((0., 0.), 0.), *goals])
    path.header.frame_id = "map"
    handle = action.return_value.result.return_value
    handle.accepted = True
    handle.get_result_async.return_value.result.return_value = SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(path=path))
    node._tick_entry_preview()
    node._tick_entry_preview()
    probe = node._entry_health.call_async
    request = probe.call_args.args[0]
    assert request.context == EvaluatePathHealth.Request.PROBE
    assert request.goals == goals and request.path == path
    health = PathHealth(state=PathHealth.KEEP_PATH if admitted else PathHealth.STOP_AND_WAIT,
                        checked_samples=10, reason="path_healthy" if admitted else "costmap_stale")
    health.stamp.sec = stamp
    probe.return_value.result.return_value = SimpleNamespace(health=health)
    node._tick_entry_preview()
    node._tick_entry_preview()
    assert action.call_count == probe.call_count == node._dispatch_chunk.call_count == 1
    assert node._entry_preview is None
    return node._dispatch_chunk.call_args.args[0]


@pytest.mark.parametrize("admitted", [True, False])
def test_clearance_retry_checks_one_arc_without_moving_checkpoint(admitted):
    node = corner()
    node._send_chunk(require_validated_path=True)
    node._dispatch_chunk.assert_not_called()
    req = run_preview(node, admitted)
    assert node._dispatch_chunk.call_args.kwargs["require_validated_path"]
    assert list(req.map_xs) == [20.] and list(req.map_ys) == [-1.]
    assert req.yaw_deg == req.yaws_deg[0] == pytest.approx(-5.724810 if admitted else -38.)
    assert node._chunk.waypoints[0].yaw_deg == -38.


@pytest.mark.parametrize("change", [dict(yaw_explicit=True), dict(action_json="{}"), dict(role="hard")])
def test_restricted_retry_uses_original_request(change):
    node = corner(**change)
    node._send_chunk(require_validated_path=True)
    assert node._dispatch_chunk.call_args.args[0].yaw_deg == -38.
    assert node._entry_preview is None


@pytest.mark.parametrize("reason", ["NO_VALID_PATH", "candidate_invalid:terminal_pose_not_reached"])
def test_non_clearance_retry_is_not_redirected(reason):
    node = corner()
    node._recovery.reason = reason
    node._send_chunk(require_validated_path=True)
    assert node._dispatch_chunk.call_args.args[0].yaw_deg == -38.
    assert node._entry_preview is None


@pytest.mark.parametrize("invalidate", ["cancel", "timeout", "failed", "rejected"])
def test_one_shot_preview_stops_on_cancellation_or_falls_back_once(invalidate):
    node = corner()
    node._send_chunk(require_validated_path=True)
    node._tick_entry_preview()
    future = node._entry_planner.send_goal_async.return_value
    if invalidate == "cancel":
        node._goal_epoch += 1
    elif invalidate == "timeout":
        node._steady_now = lambda: 15.
    elif invalidate == "failed":
        future.result.side_effect = RuntimeError("unavailable")
    else:
        future.result.return_value.accepted = False
    node._tick_entry_preview()
    node._tick_entry_preview()
    assert node._entry_preview is None
    if invalidate == "cancel":
        node._dispatch_chunk.assert_not_called()
    else:
        node._dispatch_chunk.assert_called_once()
        assert node._dispatch_chunk.call_args.args[0].yaw_deg == -38.
        assert node._dispatch_chunk.call_args.kwargs["require_validated_path"]
    node._pause.assert_not_called()


def exit_leg():
    node = corner()
    first = node._mission.prepared.waypoints[1]
    last = replace(first, map_x=23., map_y=-57., yaw_deg=-90., input_index=5)
    node._mission.prepared = replace(node._mission.prepared, waypoints=(first, last))
    node._chunk = RouteChunk((first, last), 0, 1, 0)
    node._pose, node._pose_heading_deg = SimpleNamespace(x=20., y=-1.), 20.
    node._recovery.state = RecoveryState.CLEAR
    return node


@pytest.mark.parametrize("admitted", [True, False])
def test_sharp_join_checks_both_goals_and_preserves_original_fallback(admitted):
    node = exit_leg()
    node._send_chunk()
    node._dispatch_chunk.assert_not_called()
    req = run_preview(node, admitted)
    assert not node._dispatch_chunk.call_args.kwargs["require_validated_path"]
    assert list(req.map_ys) == [-13., -57.]
    assert list(req.yaws_deg) == [-82. if admitted else 20., -90.]
    goals = node._entry_health.call_async.call_args.args[0].goals
    assert [g.pose.position.y for g in goals] == [-13., -57.]
    assert all(not p.yaw_explicit for p in node._chunk.waypoints)


@pytest.mark.parametrize("advance, turn", [(0.3162, 4.048), (0., 6.), (0.4, 7.)])
def test_sharp_join_keeps_fixed_tangent_while_braking(advance, turn):
    node = exit_leg()
    node._send_chunk()
    node._pose.x += advance
    node._pose_heading_deg += turn
    request = run_preview(node, True)
    assert list(request.yaws_deg) == [-82., -90.]
    node._pause.assert_not_called()


@pytest.mark.parametrize("fresh, heading", [(False, 20.), (True, None)])
def test_sharp_join_still_requires_current_pose_and_heading(fresh, heading):
    node = exit_leg()
    node._send_chunk()
    node._pose_sample_is_fresh = lambda: fresh
    node._pose_heading_deg = heading
    node._select_entry_heading(node._entry_preview)
    node._pause.assert_called_once_with("ROUTE_ENTRY_POSE_CHANGED")
    node._dispatch_chunk.assert_not_called()


@pytest.mark.parametrize("retry", [False, True])
@pytest.mark.parametrize("advance, turn", [(0.251, 0.), (0., 5.1)])
def test_patrol_entry_and_clearance_arc_still_require_stable_pose(retry, advance, turn):
    node = corner()
    if retry:
        node._send_chunk(require_validated_path=True)
    else:
        node._start_entry_preview(Mock(), (0., 0.), [(20., -1.)], [-38.])
    node._pose.x += advance
    node._pose_heading_deg += turn
    node._select_entry_heading(node._entry_preview)
    node._pause.assert_called_once_with("ROUTE_ENTRY_POSE_CHANGED")
    node._dispatch_chunk.assert_not_called()


@pytest.mark.parametrize("reason", ["stale", "straight", "collision", "legacy", "bypass", "missing"])
def test_no_extra_planning_for_inapplicable_joins(reason):
    node = exit_leg()
    if reason == "stale":
        node._pose_sample_is_fresh = lambda: False
    if reason == "straight":
        node._pose_heading_deg = -82.
    if reason == "collision":
        node._collision_stop = True
    if reason == "legacy":
        node._mission.prepared = replace(node._mission.prepared, auto_yaw_policy="")
    if reason == "bypass":
        node._waypoint_bypass = {"early": True}
    if reason == "missing":
        node._entry_health.service_is_ready.return_value = False
    node._send_chunk()
    node._dispatch_chunk.assert_called_once()
    assert node._entry_preview is None


@pytest.mark.parametrize("cause", ["map", "delayed", "collision"])
def test_invalidated_probe_does_not_override_dispatch(cause):
    node = exit_leg()
    node._send_chunk()
    if cause == "map":
        node._retry_data_block = lambda now: "COSTMAP_STALE"
    if cause == "collision":
        node._collision_stop = True
    req = run_preview(node, True, stamp=4 if cause == "delayed" else 5)
    assert list(req.yaws_deg) == [20., -90.]


def test_approach_leg_reference_is_preserved_on_an_open_join():
    node = exit_leg()
    node._pose = SimpleNamespace(x=0., y=-13.)
    node._send_chunk()
    assert list(node._dispatch_chunk.call_args.args[0].yaws_deg) == [0., -90.]
    assert node._entry_preview is None
