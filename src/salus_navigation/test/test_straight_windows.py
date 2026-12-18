"""A synthetic entry must not force two separate straight actions."""
from math import nan

from salus_navigation.route_chunker import build_chunk, next_start
from salus_navigation.route_model import RouteWaypoint
from salus_navigation.route_preparation import prepare


def line():
    return prepare([
        RouteWaypoint(0, 0, nan, i, map_x=x, map_y=0)
        for i, x in enumerate((0, 60, 115))
    ], loop=False, input_count=3, spacing_m=35, chunk_span_m=120,
        chunk_max_waypoints=5, curve_tangent=True)


def test_baseline_synthetic_prefix_costs_an_extra_terminal():
    route = line()
    first = build_chunk(route, 1, mode="adaptive_dense")
    second = build_chunk(route, next_start(route, first), mode="adaptive_dense")
    assert first.checkpoint_occurrences == ((1, 1, 0),)
    assert second.checkpoint_occurrences == ((1, 2, 0),)
    assert [p.map_x for p in first.waypoints + second.waypoints] == [35, 60, 95, 115]


def test_straight_pair_preserves_both_visits_and_terminal():
    route = line()
    joined = build_chunk(route, 1, mode="adaptive_dense", dispatch_xy=(0, 0),
                         nav_horizon_m=120)
    assert joined.checkpoint_occurrences == ((1, 1, 0), (3, 2, 0))
    assert joined.waypoints == route.waypoints[1:]
    assert next_start(route, joined) == len(route.waypoints)


def test_fail_closed_at_limits_turns_and_hard_points():
    from dataclasses import replace
    route = line()
    for altered, horizon in [
        (route, 114), (replace(route, chunk_span_m=110), 120),
        (replace(route, chunk_max_waypoints=3), 120),
        (replace(route, auto_yaw_policy="legacy"), 120),
    ]:
        assert build_chunk(altered, 1, mode="adaptive_dense", dispatch_xy=(0, 0),
                           nav_horizon_m=horizon).end == 2
    for changes in (dict(action_json='[{"type":"brake_hold"}]'), dict(role="hard"),
                    dict(yaw_explicit=True), dict(map_y=1), dict(map_x=32)):
        for index in (2, 4):
            pts = list(route.waypoints)
            pts[index] = replace(pts[index], **changes)
            assert build_chunk(replace(route, waypoints=tuple(pts)), 1,
                               mode="adaptive_dense", dispatch_xy=(0, 0),
                               nav_horizon_m=120).end == 2


def test_late_response_ignored_and_current_rejection_pauses():
    from contextlib import nullcontext
    from types import SimpleNamespace
    from salus_navigation.route_executor_node import RouteExecutorNode
    from salus_navigation.route_model import RoutePhase
    from salus_navigation.route_recovery import RecoveryState

    pauses = []
    node = SimpleNamespace(
        _lock=nullcontext(), _goal_epoch=8, _goal_request_pending=True,
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE),
        _check_candidate_goal_timeout=lambda _: False, _steady_now=lambda: 1,
        _recovery=SimpleNamespace(state=RecoveryState.CLEAR), _pause=pauses.append,
    )
    stale = SimpleNamespace(result=lambda: None)
    RouteExecutorNode._on_goal_request(node, stale, 7)
    assert node._goal_request_pending and not pauses
    rejected = SimpleNamespace(result=lambda: SimpleNamespace(ok=False, error="rejected"))
    RouteExecutorNode._on_goal_request(node, rejected, 8)
    assert pauses == ["NAV_GOAL_REJECTED: rejected"]
