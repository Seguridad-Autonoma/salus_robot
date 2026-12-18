from math import isclose, nan
from contextlib import nullcontext
from types import SimpleNamespace
import pytest
from salus_navigation.route_model import PreparedRoute, RouteChunk, RouteMission, RoutePhase, RouteWaypoint
from salus_navigation.route_preparation import (
    dispatch_yaws, entry_heading_candidates, expand, prepare, resolve_yaws, use_curve_tangent_policy,
)
from salus_navigation.route_preparation import validate_inputs
from salus_navigation.route_anchor import select_anchor
from salus_navigation.route_chunker import (
    build_chunk, forward_entry_preference, limit_chunk_to_horizon, next_start,
    preference_waypoints, resolve_dispatch_start,
)
from salus_navigation.route_checkpoint_tracker import (
    CheckpointOccurrence, IntermediateCheckpointTracker,
)
from salus_navigation.route_progress import project
from salus_navigation.route_recovery import pending_checkpoint_suffix
from salus_navigation.route_executor_node import RouteExecutorNode, chunk_goal_request
from salus_navigation.patrol_domain import PatrolMachine, PatrolMissionSpec, PatrolPhase, PatrolRoute

def point(x, index): return RouteWaypoint(0, 0, nan, index, map_x=x, map_y=0)

@pytest.mark.parametrize("start, selected, expected", [
    (1, (1, 2), (0, 1, 2)),
    (4, (4, 5), (3, 4, 5)),
    (0, (0, 1), (5, 0, 1)),
    (2, (2,), (1, 2)),
])
def test_preference_uses_ordered_chunk_and_immediate_predecessor(start, selected, expected):
    points = tuple(
        RouteWaypoint(0, 0, nan, index, map_x=x, map_y=y)
        for index, (x, y) in enumerate(((0, 0), (30, 0), (60, 0), (60, 1.5), (30, 1.5), (0, 1.5)))
    )
    route = PreparedRoute(points, True, len(points), 0.0, 60.0, 3)
    chunk = RouteChunk(tuple(points[index] for index in selected), start, selected[-1], 0)

    assert tuple(point.input_index for point in preference_waypoints(route, chunk, start)) == expected


@pytest.mark.parametrize("start,end,join", [
    ((-4, 2), (35, 0), (12, 0)),
    ((5, 2), (35, 0), (17, 0)),
    ((-4, 2), (8, 0), (8, 0)),
])
def test_forward_entry_preference_joins_only_the_outgoing_leg(start, end, join):
    terminal = (40, 3)
    reference = forward_entry_preference(start, ((0, 0), end, terminal))
    expected_tail = (terminal,) if join == end else (end, terminal)
    assert reference == (start, join, *expected_tail)


def test_expansion_marks_synthetic_points_and_resolves_yaw():
    route = resolve_yaws(expand([point(0, 0), point(10, 1)], 2.0, False), False)
    assert len(route) == 6 and route[1].key is False and route[0].yaw_deg == 0.0
    assert route[-1].key is True and route[-1].input_index == 1


def test_expansion_avoids_a_synthetic_almost_on_top_of_a_checkpoint():
    # Captured 12 -> 13 leg: a sample at 35 m left only 1.8 m for Nav2 to
    # change from the incoming heading to the checkpoint's corner tangent.
    route = prepare([
        RouteWaypoint(0, 0, nan, 12, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, nan, 13, map_x=36.8, map_y=0.0),
        RouteWaypoint(0, 0, nan, 14, map_x=66.8, map_y=-20.0),
    ], loop=False, input_count=3, spacing_m=35.0,
        chunk_span_m=120.0, chunk_max_waypoints=5, curve_tangent=True)

    assert [(p.input_index, p.key) for p in route.waypoints] == [
        (12, True), (13, True), (14, True),
    ]
    assert 0.0 > route.waypoints[1].yaw_deg > -45.0


def test_expansion_keeps_useful_synthetics_on_a_long_leg():
    route = prepare([
        point(0.0, 0), point(71.8, 1),
    ], loop=False, input_count=2, spacing_m=35.0,
        chunk_span_m=120.0, chunk_max_waypoints=5)

    assert [(p.input_index, p.key, p.map_x) for p in route.waypoints] == [
        (0, True, 0.0), (0, False, 35.0), (1, True, 71.8),
    ]


def test_long_chunk_uses_reachable_synthetic_as_terminal_without_credit():
    route = prepare([
        point(0.0, 43), point(149.0, 44),
    ], loop=False, input_count=2, spacing_m=35.0,
        chunk_span_m=120.0, chunk_max_waypoints=5)
    original = build_chunk(route, 0, mode="adaptive_dense")

    first = limit_chunk_to_horizon(route, original, robot_xy=(-20.0, 0.0),
                                   max_goal_distance_m=120.0)
    assert first is not None
    assert [point.map_x for point in first.waypoints] == [0.0, 35.0, 70.0]
    assert first.checkpoint_offsets == (0,)
    assert first.waypoints[-1].key is False
    assert next_start(route, first) == 3
    assert len(chunk_goal_request(first, route).lats) == 3

    second = build_chunk(route, next_start(route, first), mode="adaptive_dense")
    assert second.checkpoint_offsets == (1,)
    assert second.waypoints[-1].input_index == 44
    assert limit_chunk_to_horizon(route, second, robot_xy=(70.0, 0.0),
                                  max_goal_distance_m=120.0) is second


def test_horizon_credits_a_reachable_key_then_fails_closed_without_synthetic():
    route = prepare([point(0.0, 0), point(149.0, 1)], loop=False,
                    input_count=2, spacing_m=0.0,
                    chunk_span_m=120.0, chunk_max_waypoints=5)
    chunk = build_chunk(route, 0, mode="adaptive_dense")
    first = limit_chunk_to_horizon(route, chunk, robot_xy=(0.0, 0.0),
                                   max_goal_distance_m=120.0)
    assert first.checkpoint_offsets == (0,)
    assert first.waypoints[-1].input_index == 0
    second = build_chunk(route, next_start(route, first), mode="adaptive_dense")
    assert limit_chunk_to_horizon(route, second, robot_xy=(0.0, 0.0),
                                  max_goal_distance_m=120.0) is None


def test_loop_long_closure_uses_synthetic_then_preserves_next_lap_key():
    route = prepare([
        point(0.0, 0), point(100.0, 1), point(250.0, 2),
    ], loop=True, input_count=3, spacing_m=35.0,
        chunk_span_m=120.0, chunk_max_waypoints=5)
    last_key = max(i for i, p in enumerate(route.waypoints) if p.key)
    original = build_chunk(route, last_key, iteration=0,
                           mode="adaptive_dense")

    first = limit_chunk_to_horizon(
        route, original, robot_xy=(260.0, 0.0),
        max_goal_distance_m=120.0,
    )

    assert first.waypoints[-1].key is False
    assert first.checkpoint_occurrences == ((0, 2, 0),)
    assert first.end < len(route.waypoints) - 1
    remainder = build_chunk(route, next_start(route, first), iteration=0,
                            mode="adaptive_dense")
    assert remainder.waypoints[-1].input_index == 0
    assert remainder.checkpoint_occurrences[-1][2] == 1


def test_open_route_final_automatic_yaw_follows_its_incoming_leg():
    route = resolve_yaws([
        RouteWaypoint(0, 0, nan, 0, map_x=0, map_y=0),
        RouteWaypoint(0, 0, nan, 1, map_x=0, map_y=10),
    ], False)

    assert [point.yaw_deg for point in route] == [90.0, 90.0]


def test_route_tangent_mode_splits_a_right_angle_and_keeps_leg_synthetics():
    route = prepare([
        RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
        RouteWaypoint(0, 0, nan, 2, map_x=10.0, map_y=10.0),
    ], loop=False, input_count=3, spacing_m=5.0,
        chunk_span_m=120.0, chunk_max_waypoints=5, curve_tangent=True)

    corner = next(p for p in route.waypoints if p.key and p.input_index == 1)
    synthetic = next(p for p in route.waypoints if not p.key and p.input_index == 1)
    assert isclose(corner.yaw_deg, 45.0, abs_tol=1e-6)
    assert isclose(synthetic.yaw_deg, 90.0, abs_tol=1e-6)
    chunk = build_chunk(route, 2)
    assert list(chunk_goal_request(chunk, route, approach_xy=(9.0, -1.0)).yaws_deg) == [45.0]


def test_route_tangent_mode_preserves_operator_yaw_and_legacy_option():
    points = [
        RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, -30.0, 1, map_x=10.0, map_y=0.0, yaw_explicit=True),
        RouteWaypoint(0, 0, nan, 2, map_x=10.0, map_y=10.0),
    ]
    tangent = resolve_yaws(points, False, curve_tangent=True)
    legacy = resolve_yaws(points, False)
    assert tangent[1].yaw_deg == legacy[1].yaw_deg == -30.0
    assert dispatch_yaws(tuple(tangent), curve_tangent=True)[1] == -30.0
    assert legacy[0].yaw_deg == 0.0


def test_unspecified_public_yaw_policy_uses_tangents_for_all_routes():
    assert use_curve_tangent_policy("")
    assert use_curve_tangent_policy("route_tangent")
    assert not use_curve_tangent_policy("legacy")
    with pytest.raises(ValueError, match="auto_yaw_policy"):
        use_curve_tangent_policy("unknown")
    points = [
        RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
        RouteWaypoint(0, 0, nan, 2, map_x=10.0, map_y=10.0),
    ]
    default = prepare(points, loop=False, input_count=3, spacing_m=0.0,
                      chunk_span_m=120.0, chunk_max_waypoints=5,
                      curve_tangent=use_curve_tangent_policy(""))
    assert default.auto_yaw_policy == "route_tangent"
    assert isclose(default.waypoints[1].yaw_deg, 45.0, abs_tol=1e-6)


def test_tangent_dispatch_uses_approach_for_first_automatic_key_only():
    # Patrol's join starts ~6 m in front of the robot. Asking that first
    # through-pose for its later -90 degree corner tangent made Dubins loop.
    keys = (
        RouteWaypoint(0, 0, -90.0, 3, map_x=6.0, map_y=0.0),
        RouteWaypoint(0, 0, 0.0, 0, map_x=20.0, map_y=-14.0),
        RouteWaypoint(0, 0, 90.0, 1, map_x=34.0, map_y=0.0),
    )
    assert dispatch_yaws(keys, approach_xy=(0.0, 0.0), curve_tangent=True) == [
        0.0, 0.0, 90.0,
    ]
    assert dispatch_yaws(keys, approach_xy=(0.0, 0.0),
                         approach_heading_deg=0.0, curve_tangent=True) == [
        0.0, 0.0, 90.0,
    ]
    synthetic = RouteWaypoint(0, 0, -30.0, 3, key=False,
                              map_x=6.0, map_y=0.0)
    assert dispatch_yaws((synthetic, *keys[1:]), approach_xy=(0.0, 0.0),
                         curve_tangent=True)[0] == -30.0
    explicit = RouteWaypoint(0, 0, -90.0, 3, map_x=6.0, map_y=0.0,
                             yaw_explicit=True)
    assert dispatch_yaws((explicit,), approach_xy=(0.0, 0.0),
                         curve_tangent=True) == [-90.0]
    gentle = RouteWaypoint(0, 0, 45.0, 0, map_x=0.0, map_y=6.0)
    assert dispatch_yaws((gentle,), approach_xy=(0.0, 0.0),
                         curve_tangent=True) == [45.0]
    north = RouteWaypoint(0, 0, 90.0, 0, map_x=0.0, map_y=6.0)
    assert dispatch_yaws((north,), approach_xy=(0.0, 0.0),
                         approach_heading_deg=0.0, curve_tangent=True) == [0.0]


def test_intermediate_tangent_does_not_freeze_heading_before_a_corner():
    # Second real loop incident, 2026-09-24 23:58:46 UTC. Translate waypoint
    # 14 to the origin; its route bisector is -73.03 degrees. At dispatch,
    # heading -11.88 differs by just over 60 degrees, but the approach leg
    # already points into the corner. Freezing -11.88 in the Nav2 goal makes
    # a later Dubins replan loop even with an empty costmap.
    incoming = RouteWaypoint(0, 0, nan, 13,
                             map_x=-6.616110946284, map_y=9.586214930750)
    corner = RouteWaypoint(0, 0, nan, 14, map_x=0.0, map_y=0.0)
    following = RouteWaypoint(0, 0, nan, 15,
                              map_x=-0.395025787409, map_y=-33.647418680601)
    prepared = resolve_yaws([incoming, corner, following], False,
                            curve_tangent=True)
    yaws = dispatch_yaws(tuple(prepared[1:]),
                         approach_xy=(-8.712631563707, 10.828976852433),
                         approach_heading_deg=-11.878457454678,
                         curve_tangent=True)
    assert isclose(yaws[0], -73.0301924613, abs_tol=1e-6)
    assert yaws[1] == prepared[2].yaw_deg


def test_intermediate_approach_rule_preserves_explicit_and_legacy_yaws():
    points = (
        RouteWaypoint(0, 0, -73.0, 14, map_x=0.0, map_y=0.0,
                      yaw_explicit=True),
        RouteWaypoint(0, 0, -90.0, 15, map_x=0.0, map_y=-34.0),
    )
    kwargs = dict(approach_xy=(-9.0, 11.0), approach_heading_deg=-12.0)
    assert dispatch_yaws(points, curve_tangent=True, **kwargs) == [-73.0, -90.0]
    assert dispatch_yaws(points, curve_tangent=False, **kwargs) == [-73.0, -90.0]


def test_intermediate_lateral_join_keeps_robot_heading_reference():
    # Existing wide-turn smoke: a northward first leg while facing east needs
    # the established sharp-entry protection, not its 90 degree leg bearing.
    points = (
        RouteWaypoint(0, 0, 90.0, 0, map_x=0.0, map_y=6.0),
        RouteWaypoint(0, 0, 45.0, 1, map_x=8.0, map_y=6.0),
    )
    assert dispatch_yaws(points, approach_xy=(0.0, 0.0),
                         approach_heading_deg=0.0,
                         curve_tangent=True) == [0.0, 45.0]


def test_finite_chunk_changes_only_an_automatic_terminal_yaw_to_its_incoming_leg():
    chunk = (
        RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, 90.0, 1, map_x=10.0, map_y=0.0),
    )

    assert dispatch_yaws(chunk) == [0.0, 0.0]
    assert chunk[-1].yaw_deg == 90.0


def test_finite_chunk_preserves_an_explicit_terminal_yaw():
    chunk = (
        RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, 90.0, 1, map_x=10.0, map_y=0.0, yaw_explicit=True),
    )

    assert dispatch_yaws(chunk) == [0.0, 90.0]


def test_finite_chunk_uses_approach_heading_for_first_automatic_checkpoint():
    chunk = (
        RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, 90.0, 1, map_x=10.0, map_y=0.0),
    )

    assert dispatch_yaws(chunk, approach_xy=(0.0, -10.0)) == [90.0, 0.0]


def test_finite_chunk_preserves_explicit_first_checkpoint_yaw():
    chunk = (
        RouteWaypoint(0, 0, -30.0, 0, map_x=0.0, map_y=0.0, yaw_explicit=True),
        RouteWaypoint(0, 0, 90.0, 1, map_x=10.0, map_y=0.0),
    )

    assert dispatch_yaws(chunk, approach_xy=(0.0, -10.0)) == [-30.0, 0.0]


def test_chunk_request_uses_terminal_incoming_yaw_for_automatic_checkpoints():
    automatic_route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 2, map_x=10.0, map_y=10.0),
        ],
        loop=True, input_count=3, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    automatic_chunk = build_chunk(automatic_route, 0)

    assert [point.yaw_deg for point in automatic_chunk.waypoints] == [0.0]
    assert list(chunk_goal_request(automatic_chunk, automatic_route).yaws_deg) == [0.0]

    explicit_route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, 90.0, 1, map_x=10.0, map_y=0.0, yaw_explicit=True),
            RouteWaypoint(0, 0, nan, 2, map_x=10.0, map_y=10.0),
        ],
        loop=True, input_count=3, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    explicit_chunk = build_chunk(explicit_route, 0)

    assert list(chunk_goal_request(explicit_chunk, explicit_route).yaws_deg) == [0.0]


def test_chunk_request_does_not_mutate_first_yaw_from_robot_approach():
    route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 2, map_x=10.0, map_y=10.0),
        ],
        loop=True, input_count=3, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0)

    assert list(chunk_goal_request(chunk, route).yaws_deg) == [0.0]


def test_chunk_request_uses_current_pose_for_automatic_first_yaw():
    route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
        ],
        loop=False, input_count=2, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0)

    assert list(chunk_goal_request(
        chunk, route, approach_xy=(0.0, -10.0)
    ).yaws_deg) == [90.0]


def test_chunk_request_preserves_explicit_first_yaw_with_current_pose():
    route = prepare(
        [
            RouteWaypoint(
                0, 0, -30.0, 0, map_x=0.0, map_y=0.0,
                yaw_explicit=True,
            ),
            RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
        ],
        loop=False, input_count=2, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0)

    assert list(chunk_goal_request(
        chunk, route, approach_xy=(0.0, -10.0)
    ).yaws_deg) == [-30.0]


def test_chunk_request_keeps_terminal_incoming_yaw_for_automatic_pose():
    route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
        ],
        loop=False, input_count=2, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0)

    assert list(chunk_goal_request(chunk, route).yaws_deg)[-1] == 0.0


def test_chunk_request_preserves_explicit_terminal_yaw_with_current_pose():
    route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(
                0, 0, 90.0, 1, map_x=10.0, map_y=0.0,
                yaw_explicit=True,
            ),
        ],
        loop=False, input_count=2, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0)

    assert list(chunk_goal_request(
        chunk, route, approach_xy=(0.0, -10.0)
    ).yaws_deg) == [90.0]


def test_single_automatic_pose_uses_approach_yaw_without_changing_fallback():
    automatic = RouteWaypoint(
        0, 0, 90.0, 1, map_x=10.0, map_y=0.0,
    )

    assert dispatch_yaws((automatic,), approach_xy=(0.0, -10.0)) == [45.0]
    assert dispatch_yaws((automatic,)) == [90.0]


def test_single_explicit_pose_keeps_yaw_with_approach():
    explicit = RouteWaypoint(
        0, 0, 15.0, 1, map_x=10.0, map_y=0.0, yaw_explicit=True,
    )

    assert dispatch_yaws((explicit,), approach_xy=(0.0, -10.0)) == [15.0]


def test_chunk_request_falls_back_when_current_pose_is_invalid():
    route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, nan, 1, map_x=10.0, map_y=0.0),
        ],
        loop=False, input_count=2, spacing_m=0,
        chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0)

    assert list(chunk_goal_request(
        chunk, route, approach_xy=(float("nan"), -10.0)
    ).yaws_deg) == [0.0]

def test_open_anchor_never_moves_backwards():
    route = prepare([point(0,0), point(10,1), point(20,2)], loop=False, input_count=3, spacing_m=0, chunk_span_m=20, chunk_max_waypoints=3)
    selection = select_anchor(route, 9.0, 0.2)
    assert selection.accepted and selection.anchor_index >= 1


def test_loop_anchor_enters_at_next_waypoint_of_nearby_segment():
    route = PreparedRoute(
        (
            RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, 0.0, 1, map_x=10.0, map_y=0.0),
            RouteWaypoint(0, 0, 0.0, 2, map_x=5.0, map_y=4.0),
        ),
        True, 3, 0.0, 20.0, 5,
    )

    # The robot is midway along 0 -> 1, outside waypoint tolerance from both
    # endpoints. Waypoint 2 is nevertheless the closest vertex; loop
    # incorporation must follow the nearby segment and enter at waypoint 1.
    assert select_anchor(
        route, 5.0, 1.0, reached_tolerance_m=1.2, segment_tolerance_m=1.2,
        heading_deg=0.0,
    ).anchor_index == 1
    near_vertex = select_anchor(
        route, 10.4, 0.0, reached_tolerance_m=1.2, segment_tolerance_m=1.2,
        heading_deg=135.0,
    )
    assert near_vertex.anchor_index == 2
    assert any(
        candidate.segment_start_index == 1
        and candidate.segment_end_index == 2
        and candidate.projection == 0.0
        for candidate in near_vertex.candidates
    )


def test_loop_anchor_respects_configured_segment_tolerance():
    route = PreparedRoute(
        (
            RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
            RouteWaypoint(0, 0, 0.0, 1, map_x=10.0, map_y=0.0),
            RouteWaypoint(0, 0, 0.0, 2, map_x=5.0, map_y=4.0),
        ),
        True, 3, 0.0, 20.0, 5,
    )

    assert select_anchor(
        route, 5.0, 1.0, reached_tolerance_m=1.2, segment_tolerance_m=1.2,
        heading_deg=0.0,
    ).anchor_index == 1
    rejected = select_anchor(
        route, 5.0, 1.0, reached_tolerance_m=1.2, segment_tolerance_m=0.5,
        heading_deg=0.0,
    )
    assert not rejected.accepted and rejected.reason == "no_near_segment"


def _issue_315_capture_route_geometry():
    # The PC does not have the capture bag or original route. Preserve the
    # observed pose and 46/47 coordinates, and reconstruct only the two
    # competing directed segments. Waypoints 10 -> 11 are inferred eastbound.
    robot_x, robot_y = 13403.745, 6808.525
    waypoint_46 = (13372.705, 6811.113)
    waypoint_47 = (13346.321, 6813.811)
    eastbound = (robot_x - 20.0, robot_y + 1.475)
    eastbound_end = (robot_x + 20.0, robot_y + 1.475)
    westbound_start = (robot_x + 35.0, robot_y - 2.917)
    far = (robot_x + 100.0, robot_y + 100.0)

    coordinates = [waypoint_47] * 10 + [eastbound, eastbound_end]
    coordinates += [far] * (45 - len(coordinates))
    coordinates += [westbound_start, waypoint_46, waypoint_47]
    coordinates += [waypoint_47] * (51 - len(coordinates))
    points = tuple(
        RouteWaypoint(0.0, 0.0, 0.0, index, map_x=x, map_y=y)
        for index, (x, y) in enumerate(coordinates)
    )
    return PreparedRoute(points, True, 51, 0.0, 120.0, 5), robot_x, robot_y


def test_issue_315_capture_geometry_selects_waypoint_11_in_eastbound_direction():
    route, robot_x, robot_y = _issue_315_capture_route_geometry()

    selection = select_anchor(
        route, robot_x, robot_y, heading_deg=1.6,
    )

    assert selection.accepted
    assert route.waypoints[selection.anchor_index].input_index == 11
    assert selection.reason == "best_forward_segment"
    assert any(
        candidate.segment_start_index == 45
        and candidate.segment_end_index == 46
        and not candidate.is_forward
        for candidate in selection.candidates
    )


def test_issue_315_capture_geometry_selects_waypoint_46_when_facing_west():
    route, robot_x, robot_y = _issue_315_capture_route_geometry()

    selection = select_anchor(
        route, robot_x, robot_y, heading_deg=176.0,
    )

    assert selection.accepted
    assert route.waypoints[selection.anchor_index].input_index == 46


def test_loop_anchor_rejects_unknown_orientation_and_outside_route():
    route, robot_x, robot_y = _issue_315_capture_route_geometry()

    unknown_heading = select_anchor(route, robot_x, robot_y)
    no_forward_segment = select_anchor(
        route, robot_x, robot_y, heading_deg=270.0,
    )
    outside = select_anchor(
        route, robot_x + 1000.0, robot_y, heading_deg=1.6,
    )

    assert not unknown_heading.accepted
    assert unknown_heading.reason == "orientation_unavailable"
    assert not no_forward_segment.accepted
    assert no_forward_segment.reason == "no_forward_segment"
    assert not outside.accepted
    assert outside.reason == "no_near_segment"


def test_loop_anchor_rejects_indistinguishable_forward_segments():
    route = PreparedRoute(
        tuple(
            RouteWaypoint(0, 0, 0.0, index, map_x=x, map_y=0.0)
            for index, x in enumerate((-10.0, 10.0, -10.0, 10.0))
        ),
        True, 4, 0.0, 20.0, 5,
    )

    selection = select_anchor(route, 0.0, 0.0, heading_deg=0.0)

    assert not selection.accepted
    assert selection.reason == "ambiguous_forward_segments"


def test_loop_anchor_rejects_distance_heading_tradeoff():
    route = PreparedRoute(
        tuple(
            RouteWaypoint(0, 0, 0.0, index, map_x=x, map_y=y)
            for index, (x, y) in enumerate((
                (-10.0, 1.0), (10.0, 1.0), (100.0, 100.0),
                (-10.0, -10.0), (10.0, 10.0), (100.0, -100.0),
            ))
        ),
        True, 6, 0.0, 20.0, 5,
    )

    selection = select_anchor(route, 0.0, 0.0, heading_deg=0.0)

    assert not selection.accepted
    assert selection.reason == "ambiguous_forward_segments"


def test_real_route_activation_rejects_pose_from_before_wall_clock_jump():
    rejected = []
    fake = SimpleNamespace(
        _pose_sample=SimpleNamespace(
            x=1.0, y=2.0, source_stamp_s=86.9, received_steady_s=10.0,
        ),
        _route_progress_pose_max_age_s=0.5,
        _steady_now=lambda: 10.1,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_796_422_707_200_000_000)
        ),
        get_parameter=lambda _: SimpleNamespace(value=True),
        _reject_preparation=lambda job, reason: rejected.append((job["epoch"], reason)),
    )
    fake._pose_sample_is_fresh = lambda: RouteExecutorNode._pose_sample_is_fresh(fake)

    RouteExecutorNode._activate_prepared(fake, {"epoch": 7})

    assert rejected == [(7, "localization_pose_unavailable")]
    fake._pose_sample.source_stamp_s = 1_796_422_707.1
    assert fake._pose_sample_is_fresh()


def test_rejected_loop_anchor_emits_event_without_dispatching_a_goal():
    route, robot_x, robot_y = _issue_315_capture_route_geometry()
    request = SimpleNamespace(
        loop=True, leg_spacing_m=0.0, chunk_span_m=120.0,
        chunk_max_waypoints=5, auto_yaw_policy="", parent_patrol_id="",
    )
    job = {
        "epoch": 7,
        "request": request,
        "raw": route.waypoints,
        "converted": list(route.waypoints),
    }
    events = []
    warnings = []
    dispatches = []
    fake = SimpleNamespace(
        _pose=SimpleNamespace(x=robot_x, y=robot_y),
        _pose_heading_deg=None,
        _preparation=job,
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
        _dispatch=lambda: dispatches.append(True),
        get_parameter=lambda name: SimpleNamespace(value={
            "require_fresh_route_start_pose": False,
            "waypoint_reached_tolerance_m": 1.2,
            "route_segment_start_tolerance_m": 5.0,
        }[name]),
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
    )

    RouteExecutorNode._activate_prepared(fake, job)

    assert fake._preparation is None
    assert fake._preparation_rejection == "orientation_unavailable"
    assert warnings and "orientation_unavailable" in warnings[0]
    assert events[0][0][1] == "ROUTE_ANCHOR_REJECTED"
    assert events[0][1]["reason"] == "orientation_unavailable"
    assert events[0][1]["preparation_id"] == 7
    assert events[0][1]["candidates"]
    assert dispatches == []


@pytest.mark.parametrize("parent_patrol_id", ["", "parent-patrol"])
def test_selected_loop_anchor_emits_segment_reason_before_dispatch(parent_patrol_id):
    route, robot_x, robot_y = _issue_315_capture_route_geometry()
    request = SimpleNamespace(
        loop=True, leg_spacing_m=0.0, chunk_span_m=120.0,
        chunk_max_waypoints=5, auto_yaw_policy="", parent_patrol_id=parent_patrol_id,
    )
    job = {
        "epoch": 7,
        "request": request,
        "raw": route.waypoints,
        "converted": list(route.waypoints),
    }
    events = []
    dispatches = []
    fake = SimpleNamespace(
        _pose=SimpleNamespace(x=robot_x, y=robot_y),
        _pose_heading_deg=1.6,
        _preparation=job,
        _mission=RouteMission(),
        _recovery=SimpleNamespace(reset=lambda: None),
        _recovery_clears=None,
        _checkpoint_tracker=None,
        _checkpoint_tracker_key=None,
        _reached_occurrences=set(),
        _pose_sample_is_fresh=lambda: True,
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
        _dispatch=lambda: dispatches.append(fake._mission.target_index),
        get_parameter=lambda name: SimpleNamespace(value={
            "require_fresh_route_start_pose": False,
            "waypoint_reached_tolerance_m": 1.2,
            "route_segment_start_tolerance_m": 5.0,
        }[name]),
    )

    RouteExecutorNode._activate_prepared(fake, job)

    assert dispatches == [11]
    assert fake._mission.prepared.anchor_input_index == 11
    assert events[0][0][1] == "ROUTE_ANCHOR_SELECTED"
    assert events[0][1]["segment_start_index"] == 10
    assert events[0][1]["segment_end_index"] == 11
    assert events[0][1]["segment_start_input_index"] == 10
    assert events[0][1]["segment_end_input_index"] == 11
    assert events[0][1]["heading_deg"] == 1.6
    assert events[0][1]["reason"] == "best_forward_segment"
    assert events[1][0][1] == "ROUTE_PREPARATION_COMPLETED"
    assert events[1][1]["preparation_id"] == 7
    if parent_patrol_id:
        assert len(events) == 2
    else:
        assert events[2][0][1] == "ROUTE_LOOP_STARTED"
        assert events[2][1]["mission_id"] == fake._mission.mission_id


def test_loop_chunk_does_not_contain_a_complete_circuit():
    route = prepare([point(0,0),point(2,1),point(4,2),point(6,3)], loop=True,input_count=4,spacing_m=0,chunk_span_m=100,chunk_max_waypoints=10)
    chunk = build_chunk(route, 0)
    assert len(chunk.waypoints) == 1 and next_start(route, chunk) == 1


def test_adaptive_dense_loop_leaves_one_point_for_the_next_finite_request():
    route = prepare(
        [
            RouteWaypoint(0, 0, nan, 0, map_x=0, map_y=0),
            RouteWaypoint(0, 0, nan, 1, map_x=10, map_y=0),
            RouteWaypoint(0, 0, nan, 2, map_x=10, map_y=10),
            RouteWaypoint(0, 0, nan, 3, map_x=0, map_y=10),
        ],
        loop=True, input_count=4, spacing_m=35,
        chunk_span_m=120, chunk_max_waypoints=5,
    )

    chunk = build_chunk(
        route, 3, mode="adaptive_dense",
        adaptive_dense_leg_max_m=20, adaptive_dense_horizon_m=60,
    )

    assert [waypoint.input_index for waypoint in chunk.waypoints] == [3, 0, 1]
    assert next_start(route, chunk) == 2


def test_each_finite_chunk_has_at_most_one_terminal_key_and_advances():
    route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=False,
        input_count=3, spacing_m=2, chunk_span_m=3, chunk_max_waypoints=2,
    )
    start = 0
    chunks = []
    while start < len(route.waypoints):
        chunk = build_chunk(route, start)
        chunks.append(chunk)
        start = next_start(route, chunk)

    assert all(
        sum(point.key for point in chunk.waypoints) <= 1
        and chunk.waypoints[-1].key
        for chunk in chunks
    )
    assert [chunk.waypoints[-1].input_index for chunk in chunks] == [0, 1, 2]


def test_chunk_ends_at_next_original_checkpoint_like_legacy():
    route = prepare(
        [point(0, 0), point(3, 1), point(6, 2), point(9, 3), point(12, 4)],
        loop=False, input_count=5, spacing_m=35,
        chunk_span_m=120, chunk_max_waypoints=5,
    )

    chunk = build_chunk(route, 0)

    assert [waypoint.input_index for waypoint in chunk.waypoints] == [0]
    assert chunk.checkpoint_offsets == (0,)
    assert next_start(route, chunk) == 1


def test_chunk_soft_limits_never_promote_synthetic_point_to_boundary():
    route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=False,
        input_count=3, spacing_m=2, chunk_span_m=3, chunk_max_waypoints=2,
    )
    chunk = build_chunk(route, 1)

    assert chunk.waypoints[-1].key is True
    assert chunk.waypoints[-1].input_index == 1
    assert len(chunk.waypoints) > route.chunk_max_waypoints
    assert chunk.checkpoint_offsets == (len(chunk.waypoints) - 1,)


def test_chunk_started_on_synthetic_geometry_dispatches_only_next_checkpoint():
    route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=False,
        input_count=3, spacing_m=2, chunk_span_m=3, chunk_max_waypoints=2,
    )
    chunk = build_chunk(route, 2)

    assert chunk.waypoints[0].key is False
    assert chunk.waypoints[-1].key is True
    assert chunk.checkpoint_offsets == (len(chunk.waypoints) - 1,)


def test_synthetic_points_never_count_as_dispatchable_checkpoints():
    route = prepare(
        [point(0, 0), point(12, 1)], loop=False,
        input_count=2, spacing_m=2, chunk_span_m=100, chunk_max_waypoints=20,
    )
    chunk = build_chunk(route, 1)

    dispatched = [chunk.waypoints[index] for index in chunk.checkpoint_offsets]
    assert [waypoint.input_index for waypoint in dispatched] == [1]
    assert all(waypoint.key for waypoint in dispatched)


def test_expanded_loop_chunk_ends_at_checkpoint_without_full_circuit():
    route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=True,
        input_count=3, spacing_m=2, chunk_span_m=1000, chunk_max_waypoints=100,
    )
    chunk = build_chunk(route, 1)

    assert chunk.waypoints[0].key is False
    assert chunk.waypoints[-1].key is True
    assert len(chunk.waypoints) < len(route.waypoints)
    assert all(chunk.waypoints[offset].key for offset in chunk.checkpoint_offsets)


def test_progress_projects_onto_segment_instead_of_nearest_vertex():
    from salus_navigation.route_model import RouteChunk

    route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=False,
        input_count=3, spacing_m=0, chunk_span_m=100, chunk_max_waypoints=3,
    )
    chunk = RouteChunk(route.waypoints, 0, 2, 0)

    progress = project(chunk, 5.0, 2.0)

    assert progress.expanded_index == 0
    assert progress.checkpoint_index == 0
    assert progress.ratio == 0.25
    assert progress.cross_track_error_m == 2.0
    assert progress.distance_to_target_m > 5.0


def test_progress_does_not_jump_back_to_an_earlier_segment_at_shared_vertex():
    from salus_navigation.route_model import RouteChunk
    points = (
        RouteWaypoint(0, 0, 0, 0, map_x=0, map_y=0),
        RouteWaypoint(0, 0, 0, 1, map_x=10, map_y=0),
        RouteWaypoint(0, 0, 0, 2, map_x=10, map_y=10),
    )

    progress = project(RouteChunk(points, 0, 2, 0), 10.0, 5.0)

    assert progress.expanded_index == 1
    assert progress.checkpoint_index == 1
    assert progress.ratio == 0.75
    assert progress.cross_track_error_m == 0.0


def test_action_checkpoint_is_a_hard_chunk_boundary():
    points = [point(0, 0), point(10, 1), point(20, 2)]
    points[1] = RouteWaypoint(
        **{**points[1].__dict__, "action_json": '[{"type":"brake_hold","duration_s":1}]'}
    )
    route = prepare(
        points, loop=False, input_count=3, spacing_m=2,
        chunk_span_m=1000, chunk_max_waypoints=100,
    )

    chunk = build_chunk(route, 1)

    assert chunk.waypoints[-1].key
    assert chunk.waypoints[-1].input_index == 1
    assert next_start(route, chunk) < len(route.waypoints)


def test_chunk_request_sends_synthetic_geometry_but_counts_only_checkpoint_boundary():
    route = prepare(
        [point(0, 0), point(12, 1)], loop=False, input_count=2,
        spacing_m=2, chunk_span_m=100, chunk_max_waypoints=20,
    )
    chunk = build_chunk(route, 1)

    request = chunk_goal_request(chunk, route)

    assert list(request.lats) == [point.lat for point in chunk.waypoints]
    assert len(request.lats) > len(chunk.checkpoint_offsets)
    assert chunk.checkpoint_offsets == (len(chunk.waypoints) - 1,)
    assert request.loop is False
    assert request.suppress_success_brake is False


def test_intermediate_chunk_suppresses_success_brake_and_loop_chunk_is_finite():
    open_route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=False,
        input_count=3, spacing_m=2, chunk_span_m=3, chunk_max_waypoints=2,
    )
    open_chunk = build_chunk(open_route, 0)
    assert chunk_goal_request(open_chunk, open_route).suppress_success_brake

    loop_route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=True,
        input_count=3, spacing_m=2, chunk_span_m=1000, chunk_max_waypoints=100,
    )
    loop_chunk = build_chunk(loop_route, 0)
    request = chunk_goal_request(loop_chunk, loop_route)
    assert request.loop is False
    assert request.suppress_success_brake
    assert len(request.lats) < len(loop_route.waypoints)


def test_chunk_success_counts_only_original_checkpoints_and_advances_once():
    route = prepare(
        [point(0, 0), point(12, 1)], loop=False, input_count=2,
        spacing_m=2, chunk_span_m=100, chunk_max_waypoints=20,
    )
    chunk = build_chunk(route, 1)
    events = []
    advanced = []
    fake = SimpleNamespace(
        _chunk=chunk,
        _target_offset=chunk.checkpoint_offsets[-1],
        _mission=RouteMission(reached=0, mission_id="mission", parent_patrol_id="parent"),
        _checkpoint_tracker=None,
        _reached_occurrences=set(),
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
        _start_actions=lambda *_args: None,
        _advance=lambda: advanced.append(True),
    )

    RouteExecutorNode._complete_current_chunk(fake, "nav2_succeeded")

    assert fake._mission.reached == 1
    assert [event[1]["input_index"] for event in events] == [1]
    assert events[0][1]["parent_patrol_id"] == "parent"
    assert len(events) == len(chunk.checkpoint_offsets)
    assert len(events) <= len(chunk.waypoints)
    assert advanced == [True]


def test_synthetic_subgoal_success_advances_without_checkpoint_event():
    route = prepare([point(0.0, 43), point(149.0, 44)], loop=False,
                    input_count=2, spacing_m=35.0,
                    chunk_span_m=120.0, chunk_max_waypoints=5)
    chunk = limit_chunk_to_horizon(
        route, build_chunk(route, 0, mode="adaptive_dense"),
        robot_xy=(-20.0, 0.0), max_goal_distance_m=120.0,
    )
    events, advanced = [], []
    fake = SimpleNamespace(
        _chunk=chunk,
        _target_offset=len(chunk.waypoints) - 1,
        _mission=SimpleNamespace(prepared=route, target_index=0, reached=1,
                                 mission_id="m", chunk_id=1, loop_iteration=0),
        _checkpoint_tracker=None, _reached_occurrences={("m", 0, 43)},
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
        _advance=lambda: advanced.append(True),
    )

    RouteExecutorNode._complete_current_chunk(fake, "nav2_succeeded")

    assert fake._mission.reached == 1
    assert not events
    assert advanced == [True]


def test_duplicate_terminal_credit_does_not_repeat_actions():
    endpoint = RouteWaypoint(
        0, 0, 0, 2,
        action_json='[{"type":"brake_hold","duration_s":1}]',
        map_x=2.0, map_y=0.0,
    )
    chunk = RouteChunk((endpoint,), 2, 2, 0, (0,))
    actions, advanced, events = [], [], []
    fake = SimpleNamespace(
        _chunk=chunk, _target_offset=0, _checkpoint_tracker=None,
        _mission=SimpleNamespace(reached=1, mission_id="m", chunk_id=2,
                                 loop_iteration=0),
        _reached_occurrences={("m", 0, 2)},
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
        _start_actions=lambda *args: actions.append(args),
        _advance=lambda: advanced.append(True),
    )

    RouteExecutorNode._complete_current_chunk(fake, "nav2_succeeded")

    assert not actions and not events
    assert fake._mission.reached == 1
    assert advanced == [True]


def test_terminal_success_with_pending_soft_checkpoint_fails_closed():
    route = prepare(
        [point(0, 0), point(10, 1)], loop=False, input_count=2,
        spacing_m=0, chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0, mode="legacy_pair")
    tracker = IntermediateCheckpointTracker((
        CheckpointOccurrence(0, 0, 0.0, 0.0),
    ))
    events, paused, brakes = [], [], []

    class PendingFuture:
        def add_done_callback(self, _callback):
            return None

    fake = SimpleNamespace(
        _chunk=chunk,
        _target_offset=chunk.checkpoint_offsets[-1],
        _mission=SimpleNamespace(
            reached=0, mission_id="mission", chunk_id=0, loop_iteration=0),
        _checkpoint_tracker=tracker,
        _reached_occurrences=set(),
        _pause=lambda reason: paused.append(reason),
        _brake=SimpleNamespace(
            call_async=lambda request: (
                brakes.append((request.duration_s, request.brake_pct))
                or PendingFuture()
            )),
        _log_failed_brake=lambda _future: None,
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
    )

    RouteExecutorNode._complete_current_chunk(fake, "nav2_succeeded")

    assert paused == ["ROUTE_CHECKPOINT_SEQUENCE_INCOMPLETE"]
    assert brakes == [(0.25, 100)]
    assert fake._mission.reached == 0
    assert events[-1][0][1] == "ROUTE_CHECKPOINT_SEQUENCE_INCOMPLETE"


def test_retry_of_the_same_chunk_preserves_soft_checkpoint_evidence():
    route = prepare(
        [point(0, 0), point(10, 1)], loop=False, input_count=2,
        spacing_m=0, chunk_span_m=120, chunk_max_waypoints=5,
    )
    chunk = build_chunk(route, 0, mode="legacy_pair")
    fake = SimpleNamespace(
        _chunk=chunk,
        _mission=SimpleNamespace(mission_id="mission", chunk_id=3),
        _checkpoint_tracker=None,
        _checkpoint_tracker_key=None,
        _route_progress_pose_max_age_s=0.5,
    )
    RouteExecutorNode._prepare_checkpoint_tracker(fake)
    tracker = fake._checkpoint_tracker
    tracker.observe(
        SimpleNamespace(
            x=0.0, y=0.0, source_stamp_s=10.0, received_steady_s=10.0),
        now_ros_s=10.1,
        now_steady_s=10.1,
    )

    RouteExecutorNode._prepare_checkpoint_tracker(fake)

    assert fake._checkpoint_tracker is tracker
    assert fake._checkpoint_tracker.complete


def test_recovery_reuses_credited_chunk_suffix_after_costmap_clear():
    points = tuple(point(float(index), index) for index in (5, 0, 1, 2))
    chunk = RouteChunk(points, 5, 2, 0, (0, 1, 1, 1))
    dispatched = []
    events = []

    class ReadyClient:
        def service_is_ready(self):
            return True

        def call_async(self, _request):
            return SimpleNamespace(done=lambda: True, result=lambda: object())

    route = PreparedRoute(tuple(point(float(i), i) for i in range(6)),
                          True, 6, 0.0, 20.0, 6)
    mission = SimpleNamespace(mission_id="m", chunk_id=7, loop_iteration=0,
                              prepared=route, target_index=5)
    fake = SimpleNamespace(
        _lock=nullcontext(), _recovery_checkpoint_reached=False,
        _mission=mission, _chunk=chunk, _reached_occurrences={("m", 0, 5)},
        _clear_costmaps=(ReadyClient(), ReadyClient()), _recovery_clears=None,
        _checkpoint_tracker_key=object(), _steady_now=lambda: 1.0,
        get_parameter=lambda _name: SimpleNamespace(value=3.0),
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
        _publish_paths=lambda: None,
        _send_chunk=lambda **kwargs: dispatched.append(fake._chunk),
        _dispatch_retry=lambda *args: RouteExecutorNode._dispatch_retry(fake, *args),
    )
    RouteExecutorNode._begin_recovery_retry(
        fake, SimpleNamespace(reason="NAV_ABORTED", attempt=1))
    RouteExecutorNode._check_recovery_clears(fake)

    assert [p.input_index for p in dispatched[0].waypoints] == [0, 1, 2]
    assert dispatched[0].checkpoint_iterations == (1, 1, 1)
    assert mission.mission_id == "m" and mission.chunk_id == 7
    assert mission.loop_iteration == 1
    assert mission.target_index == 0
    assert fake._reached_occurrences == {("m", 0, 5)}
    assert events[0][0][1] == "ROUTE_BLOCKED_RETRYING"

    fake._reached_occurrences.add(("m", 1, 0))
    RouteExecutorNode._begin_recovery_retry(
        fake, SimpleNamespace(reason="NAV_ABORTED", attempt=2))
    RouteExecutorNode._check_recovery_clears(fake)
    assert [p.input_index for p in dispatched[-1].waypoints] == [1, 2]
    assert mission.target_index == 1 and mission.loop_iteration == 1
    assert mission.chunk_id == 7


@pytest.mark.parametrize(
    "fresh,x_offset,cut", [(True, 0.0, 2), (False, 0.0, 0), (True, 8.0, 0)],
)
def test_retry_trims_only_passed_synthetic_prefix_from_incident(fresh, x_offset, cut):
    points = (
        RouteWaypoint(0, 0, 89.8, 39, key=False, map_x=13595.53, map_y=6640.26),
        RouteWaypoint(0, 0, 89.8, 39, key=False, map_x=13595.66, map_y=6675.26),
        RouteWaypoint(0, 0, 89.7, 40, action_json='{"type":"brake_hold"}',
                      map_x=13595.73, map_y=6693.20),
    )
    route = PreparedRoute(points, True, 41, 35.0, 120.0, 5)
    pending = RouteChunk(points, 0, 2, 4, (4,))
    sent = []
    fake = SimpleNamespace(
        _mission=RouteMission(prepared=route, loop_iteration=4),
        _pose_sample=SimpleNamespace(x=13595.63 + x_offset, y=6676.94),
        _pose_sample_is_fresh=lambda: fresh,
        get_parameter=lambda name: SimpleNamespace(
            value={"waypoint_reached_tolerance_m": 1.2,
                   "route_segment_start_tolerance_m": 5.0}[name]),
        _publish_paths=lambda: None,
        _send_chunk=lambda **kwargs: sent.append(kwargs),
    )

    RouteExecutorNode._dispatch_retry(fake, pending, 3, require_validated_path=True)

    assert fake._chunk.waypoints == points[cut:]
    assert fake._chunk.checkpoint_occurrences == ((2 - cut, 40, 4),)
    assert fake._mission.target_index == cut
    assert fake._mission.loop_iteration == 4
    assert fake._mission.reached == 0
    assert sent == [{"require_validated_path": True}]


def test_pose_callback_accounts_for_time_waiting_before_tracker_evaluation():
    observations = []

    class Tracker:
        def observe(self, sample, *, now_ros_s, now_steady_s):
            observations.append((sample, now_ros_s, now_steady_s))
            return SimpleNamespace(accepted=False, occurrence=None)

    steady_times = iter((10.0, 10.7))
    fake = SimpleNamespace(
        _steady_now=lambda: next(steady_times),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=100_200_000_000)
        ),
        _lock=nullcontext(),
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE),
        _checkpoint_tracker=Tracker(),
        _goal_request_pending=False,
        _record_checkpoint_reached=lambda *_args, **_kwargs: None,
        _pose=None,
        _pose_sample=None,
    )
    message = SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=100, nanosec=0),
        ),
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=1.0, y=2.0)),
        ),
    )

    RouteExecutorNode._on_pose(fake, message)

    sample, now_ros_s, now_steady_s = observations[0]
    assert sample.received_steady_s == 10.0
    assert now_steady_s == 10.7
    assert now_ros_s == 100.2


def test_pose_callback_does_not_treat_zero_quaternion_as_heading_zero():
    fake = SimpleNamespace(
        _steady_now=lambda: 10.0,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)
        ),
        _lock=nullcontext(),
        _mission=SimpleNamespace(phase=RoutePhase.IDLE),
        _checkpoint_tracker=None,
        _pose=None,
        _pose_sample=None,
    )
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=0)),
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=1.0, y=2.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
        )),
    )

    RouteExecutorNode._on_pose(fake, message)

    assert fake._pose_heading_deg is None


def test_loop_anchor_pose_freshness_checks_ros_and_receipt_time():
    fake = SimpleNamespace(
        _pose_sample=SimpleNamespace(
            x=1.0, y=2.0, source_stamp_s=100.0, received_steady_s=10.0,
        ),
        _route_progress_pose_max_age_s=0.5,
        _steady_now=lambda: 10.6,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=100_100_000_000)
        ),
    )

    assert not RouteExecutorNode._pose_sample_is_fresh(fake)


def test_fresh_checkpoint_pose_during_goal_request_survives_blocked_retry():
    # The robot can leave the first checkpoint before SetNavGoalLL replies.
    # Its physical visit is still evidence for trimming a later retry.
    chunk = RouteChunk((point(0.0, 6), point(20.0, 7)), 6, 7, 0, (0, 0))
    tracker = IntermediateCheckpointTracker(
        (CheckpointOccurrence(6, 0, 0.0, 0.0),),
        max_age_s=0.5,
    )
    reached = set()
    fake = SimpleNamespace(
        _steady_now=lambda: 10.1,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=100_100_000_000)
        ),
        _lock=nullcontext(),
        _mission=RouteMission(phase=RoutePhase.ACTIVE, mission_id="mission"),
        _checkpoint_tracker=tracker,
        _goal_request_pending=True,
        _reached_occurrences=reached,
        _event=lambda *_args, **_kwargs: None,
        _pose=None,
        _pose_sample=None,
    )
    fake._record_checkpoint_reached = lambda occurrence, source, **kwargs: (
        RouteExecutorNode._record_checkpoint_reached(
            fake, occurrence, source, **kwargs
        )
    )
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=0)),
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0)
        )),
    )

    RouteExecutorNode._on_pose(fake, message)

    assert reached == {("mission", 0, 6)}
    assert tuple(point.input_index for point in
                 pending_checkpoint_suffix(chunk, {(0, 6)}).waypoints) == (7,)


def test_cancel_route_mission_transitions_paused_state_to_cancelled():
    class ImmediateFuture:
        def add_done_callback(self, callback):
            callback(self)

        def result(self):
            return SimpleNamespace(ok=True, error="")

    class Client:
        def call_async(self, _request):
            return ImmediateFuture()

    mission = RouteMission(phase=RoutePhase.PAUSED, pause_reason="manual takeover")
    fake = SimpleNamespace(
        _lock=nullcontext(),
        _preparation_epoch=0,
        _preparation=object(),
        _goal_request_pending=True,
        _recovery=SimpleNamespace(reset=lambda: None),
        _recovery_clears=object(),
        _recovery_checkpoint_reached=True,
        _checkpoint_tracker=object(),
        _checkpoint_tracker_key=object(),
        _reached_occurrences={1},
        _action=None,
        _action_future=None,
        _mission=mission,
        _goal_epoch=4,
        _cancel_goal=Client(),
        _brake=Client(),
        _log_failed_brake=lambda _future: None,
        _nav_cancel_timeout_s=0.1,
        _event=lambda *_args, **_kwargs: None,
    )
    response = SimpleNamespace(ok=False, error="")

    RouteExecutorNode._cancel(fake, None, response)

    assert response.ok and response.error == ""
    assert mission.phase is RoutePhase.CANCELLED
    assert mission.pause_reason == "cancelled"


def test_route_input_accepts_hard_role_but_rejects_unknown_roles():
    values = ([0.0], [0.0], [nan], [""])
    assert validate_inputs(*values, ["hard"]) == ""
    assert "normal or hard" in validate_inputs(*values, ["home"])


def test_dispatch_start_skips_passed_synthetics_without_moving_backwards():
    route = prepare(
        [point(0, 0), point(10, 1)], loop=False, input_count=2,
        spacing_m=2, chunk_span_m=100, chunk_max_waypoints=20,
    )
    resolved = resolve_dispatch_start(
        route, 1, robot_xy=(5.0, 0.0), reached_tolerance_m=1.2,
        synthetic_segment_tolerance_m=5.0,
    )
    assert resolved.index == 3
    assert resolved.skipped_synthetic > 0
    assert resolved.index > 1


def test_dispatch_start_never_skips_an_action_checkpoint():
    points = [point(0, 0), point(10, 1)]
    points[1] = RouteWaypoint(
        **{**points[1].__dict__, "action_json": '[{"type":"brake_hold","duration_s":1}]'}
    )
    route = prepare(
        points, loop=False, input_count=2, spacing_m=2,
        chunk_span_m=100, chunk_max_waypoints=20,
    )
    resolved = resolve_dispatch_start(
        route, len(route.waypoints) - 1, robot_xy=(10.0, 0.0),
        reached_tolerance_m=1.2, synthetic_segment_tolerance_m=5.0,
    )
    assert resolved.index == len(route.waypoints) - 1
    assert resolved.skipped_reached == 0


def test_dispatch_start_keeps_reached_checkpoint_as_an_observable_boundary():
    route = prepare(
        [point(0, 0), point(10, 1), point(20, 2)], loop=False,
        input_count=3, spacing_m=0, chunk_span_m=100, chunk_max_waypoints=5,
    )
    resolved = resolve_dispatch_start(
        route, 0, robot_xy=(0.5, 0.0), reached_tolerance_m=1.2,
        synthetic_segment_tolerance_m=5.0,
    )
    assert resolved.index == 0
    assert resolved.skipped_reached == 0


def test_dispatch_start_preserves_exit_checkpoint_event_for_patrol_return():
    loop_points = [
        RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, 0.0, 1, map_x=10.0, map_y=0.0),
        RouteWaypoint(0, 0, 0.0, 2, map_x=20.0, map_y=0.0),
    ]
    route = prepare(
        loop_points, loop=True, input_count=3, spacing_m=0.0,
        chunk_span_m=100.0, chunk_max_waypoints=5,
    )
    spec = PatrolMissionSpec(
        home=loop_points[0],
        loop=PatrolRoute(tuple(loop_points), ("", "", "")),
        depart=PatrolRoute((), ()),
        returning=PatrolRoute((loop_points[1],), ("",)),
        depart_entry_loop_index=0,
        leg_spacing_m=2.0,
        chunk_span_m=100.0,
        chunk_max_waypoints=5,
    )
    patrol = PatrolMachine(spec, "patrol")
    assert patrol.start(at_home=False) is PatrolPhase.JOIN_LOOP
    assert patrol.goal_succeeded() is PatrolPhase.PATROL
    assert patrol.latch_battery_return(at_home=False).phase is PatrolPhase.EXIT_LOOP
    assert patrol.state.return_exit.loop_index == 1

    resolved = resolve_dispatch_start(
        route, 1, robot_xy=(10.0, 0.0), reached_tolerance_m=1.2,
        synthetic_segment_tolerance_m=5.0,
    )

    # A reached original checkpoint is still dispatched so its typed event can
    # advance EXIT_LOOP -> RETURN_HOME; pruning it would leave patrol stuck.
    assert resolved.index == 1
    assert patrol.goal_succeeded(route.waypoints[resolved.index].input_index) is PatrolPhase.RETURN_HOME


def test_yaw_policies_are_compared_and_explicit_yaw_is_unchanged():
    points = (
        RouteWaypoint(0, 0, 0.0, 0, map_x=0.0, map_y=0.0),
        RouteWaypoint(0, 0, 90.0, 1, map_x=10.0, map_y=0.0),
    )
    current = dispatch_yaws(points, approach_xy=(0.0, -10.0))
    prepared_without_mutation = [point.yaw_deg for point in points]
    terminal_incoming = dispatch_yaws(points)
    assert current == [90.0, 0.0]
    assert prepared_without_mutation == [0.0, 90.0]
    assert terminal_incoming == [0.0, 0.0]
    explicit = tuple(
        point if index == 0 else RouteWaypoint(**{**point.__dict__, "yaw_explicit": True})
        for index, point in enumerate(points)
    )
    assert dispatch_yaws(explicit, approach_xy=(0.0, -10.0)) == [90.0, 90.0]


def test_supported_actions_are_accepted_but_unknown_actions_are_rejected():
    base = ([1.0], [2.0], [0.0])
    assert validate_inputs(*base, ['[{"type":"brake_hold","duration_s":1}]'], ["normal"]) == ""
    assert "unsupported" in validate_inputs(*base, ['[{"type":"camera"}]'], ["normal"])

@pytest.mark.parametrize("side", [-1, 1])
def test_entry_heading_candidates_mirror_the_forward_arc(side):
    candidates = entry_heading_candidates(
        51.0 * side, (0.0, 0.0), 0.0, (3.0, 3.0 * side), (3.0, 8.0 * side))
    assert candidates[0] == 51.0 * side
    assert candidates[1] == pytest.approx(70.5 * side)
    assert candidates[-1] == pytest.approx(90.0 * side)


def test_entry_heading_candidates_preserve_straight_approach():
    assert entry_heading_candidates(0.0, (0, 0), 0.0, (5, 0), (10, 0)) == [0.0]


def test_link_resume_preserves_route_checkpoint_and_loop_iteration():
    from salus_navigation.route_model import RouteMission, RoutePhase
    from salus_navigation.route_state_machine import resume_after_link_loss

    mission = RouteMission(
        phase=RoutePhase.PAUSED, target_index=7, reached=6, loop_iteration=2,
        pause_reason="ROUTE_REMOTE_LINK_PAUSED",
    )
    assert resume_after_link_loss(mission)
    assert mission.phase is RoutePhase.ACTIVE
    assert (mission.target_index, mission.reached, mission.loop_iteration) == (7, 6, 2)
    assert not resume_after_link_loss(mission)
    mission.phase, mission.pause_reason = RoutePhase.PAUSED, "manual takeover"
    assert not resume_after_link_loss(mission)


@pytest.mark.parametrize("x,y,fresh,eligible", [
    (-5.0, 1.9, True, True),
    (1.5, 1.1, True, True),
    (-9.0, 0.0, True, False),
    (1.0, 3.0, True, False),
    (1.0, 0.0, False, False),
    (20.0, 0.0, True, False),
])
def test_forward_rejoin_stays_on_current_leg(x, y, fresh, eligible):
    node = SimpleNamespace(
        _chunk=RouteChunk((point(0, 0), point(20, 1)), 0, 1, 0),
        _pose_sample=SimpleNamespace(x=x, y=y),
        _pose_sample_is_fresh=lambda: fresh,
    )
    assert RouteExecutorNode._forward_bypass_allowed(node, ("route", 0, 0)) is eligible
    assert not RouteExecutorNode._forward_bypass_allowed(node, ("route", 0, 1))


@pytest.mark.parametrize("fresh,explicit,expected", [
    (True, False, 1), (False, False, 0), (True, True, 0),
])
def test_occupied_dispatch_entry_is_credited_only_with_fresh_soft_pose(fresh, explicit, expected):
    from dataclasses import replace

    first = replace(point(0, 0), yaw_explicit=explicit)
    chunk = RouteChunk((first, point(15, 1)), 0, 1, 0)
    mission = SimpleNamespace(prepared=SimpleNamespace(loop=False), target_index=0)
    evidence = []
    node = SimpleNamespace(
        _mission=mission,
        _pose_sample=SimpleNamespace(x=0.1, y=0),
        _pose_sample_is_fresh=lambda: fresh,
        get_parameter=lambda _: SimpleNamespace(value=2.5),
        _record_checkpoint_reached=lambda *args, **kwargs: evidence.append((args, kwargs)),
    )
    result = RouteExecutorNode._credit_occupied_chunk_entry(node, chunk)
    assert result.start == mission.target_index == expected
    assert len(evidence) == expected
    assert result.waypoints[-1] == chunk.waypoints[-1]


def test_entry_rejection_exposes_heading_and_guard_reason():
    events = []
    node = SimpleNamespace(
        _mission=SimpleNamespace(mission_id="loop", chunk_id=0),
        _event=lambda *args, **kwargs: events.append((args, kwargs)),
    )
    RouteExecutorNode._log_entry_rejection(node, {"candidate": -118.0}, "PLANNER_U_TURN",
                                           return_m=3.2)
    args, details = events[0]
    assert args[1] == "ROUTE_ENTRY_PLAN_REJECTED"
    assert details["reason_code"] == "PLANNER_U_TURN"
    assert details["candidate_yaw_deg"] == -118.0
    assert details["return_m"] == 3.2


@pytest.mark.parametrize("reason,eligible,expected", [
    ("PLANNER_LOOP", True, True),
    ("PLANNER_U_TURN", True, True),
    ("PLANNER_ACTION_FAILED", True, False),
    ("PLANNER_LOOP", False, False),
])
def test_entry_preview_tries_forward_suffix_once(reason, eligible, expected):
    points = (point(5, 0), point(35, 1), point(65, 2))
    route = PreparedRoute(points, True, 3, 35.0, 120.0, 5)
    original = RouteChunk(points, 0, 2, 0, (0, 0, 0))
    node = SimpleNamespace(
        _mission=SimpleNamespace(mission_id="loop", prepared=route),
        _chunk=original, _forward_bypass_allowed=lambda key: eligible,
    )
    preview = dict(forward_chunk=None, rejections=[reason], start=(0., 0.), heading=0.)
    heading = RouteExecutorNode._preview_forward_entry(node, preview)
    assert (heading is not None) is expected
    assert node._chunk is original
    if expected:
        assert preview["forward_chunk"].waypoints == points[1:]
        assert preview["goals"][-1] == (65, 0)
        assert preview["forward_reference"] == ((0, 0), (17, 0), (35, 0), (65, 0))
        assert RouteExecutorNode._preview_forward_entry(node, preview) is None


@pytest.mark.parametrize("stamp,applied,ready", [
    (900_000_000, ((0, 0), (10, 0)), True),
    (100_000_000, ((0, 0), (10, 0)), False),
    (800_000_000, ((0, 0), (10, 0)), False),
    (900_000_000, ((0, 0), (9, 0)), False),
    (1_100_000_000, ((0, 0), (10, 0)), False),
])
def test_preference_dispatch_requires_fresh_ack_for_current_geometry(stamp, applied, ready):
    node = SimpleNamespace(
        _preference_points=lambda: ((0, 0), (10, 0)),
        _preference_ack=(stamp, applied),
        _preference_publication=(850_000_000, ((0, 0), (10, 0))),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
    )
    assert RouteExecutorNode._preference_is_applied(node) is ready


@pytest.mark.parametrize("epoch,waited,ready,outcome", [
    (8, 0.2, False, None),
    (8, 0.2, True, "dispatched"),
    (8, 1.6, True, "ROUTE_PREFERENCE_ACK_TIMEOUT"),
    (7, 0.2, True, None),
])
def test_preference_pending_dispatch_is_bounded_and_cancelable(epoch, waited, ready, outcome):
    chunk = object()
    outcomes = []
    node = SimpleNamespace(
        _lock=nullcontext(),
        _preference_dispatch=(epoch, chunk, 0.0, object(), True),
        _goal_epoch=8,
        _chunk=chunk,
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE, mission_id="route", chunk_id=2),
        _steady_now=lambda: waited,
        _preference_is_applied=lambda: ready,
        _event=lambda *args, **kwargs: None,
        _send_confirmed_chunk=lambda request, *, require_validated_path: (
            outcomes.append("dispatched") if require_validated_path else None
        ),
        _pause=outcomes.append,
    )
    RouteExecutorNode._tick_preference_dispatch(node)
    assert outcomes == ([] if outcome is None else [outcome])
    assert (node._preference_dispatch is not None) is (epoch == 8 and not ready and waited < 1.5)


@pytest.mark.parametrize(
    "fresh,stamp,distance,loop,action,explicit_yaw,confirms",
    [(True, 11.0, 1.95, False, "", False, True),
     (False, 11.0, 2.75, True, "", False, False),
     (True, 10.0, 2.75, True, "", False, False),
     (True, 11.0, 2.75, True, "", False, True),
     (True, 11.0, 3.0, True, "", False, True),
     (True, 11.0, 3.01, True, "", False, False),
     (True, 11.0, 2.75, False, "", False, False),
     (True, 11.0, 2.75, True, "brake", False, False),
     (True, 11.0, 2.75, True, "", True, False)],
)
def test_terminal_retry_rechecks_only_new_fresh_pose(
    fresh, stamp, distance, loop, action, explicit_yaw, confirms,
):
    checkpoint = RouteWaypoint(0.0, 0.0, 0.0, 0, action_json=action,
                               map_x=0.0, map_y=0.0, yaw_explicit=explicit_yaw)
    chunk = RouteChunk((checkpoint,), 0, 0, 0, (0,))
    events = []
    completed = []
    dispatched = []
    reason = "candidate_invalid:terminal_pose_not_reached"
    fake = SimpleNamespace(
        _lock=nullcontext(), _chunk=chunk, _recovery_checkpoint_reached=False,
        _terminal_pose_rejection=(chunk, 10.0), _candidate_rejection=reason,
        _pose_sample=SimpleNamespace(x=distance, y=0.0, source_stamp_s=stamp),
        _pose_sample_is_fresh=lambda: fresh,
        _mission=SimpleNamespace(mission_id="m", chunk_id=1, parent_patrol_id="patrol",
                                 prepared=SimpleNamespace(loop=loop)),
        _reached_occurrences=set(),
        _finish_recovery=lambda accepted: completed.append(accepted),
        _complete_current_chunk=completed.append,
        _event=lambda _level, code, *_args, **_kwargs: events.append(code),
        _dispatch_retry=lambda *args, **kwargs: dispatched.append(kwargs),
    )

    fake._confirm_terminal_pose_after_success = (
        lambda reason: RouteExecutorNode._confirm_terminal_pose_after_success(fake, reason)
    )
    RouteExecutorNode._begin_recovery_retry(fake, SimpleNamespace(reason=reason, attempt=1))

    assert completed == ([True, "recovery_geometry"] if confirms else [])
    assert dispatched == ([] if confirms else [{"require_validated_path": True}])
    assert ("ROUTE_TERMINAL_RECOVERY_MARGIN_USED" in events) == (confirms and distance > 2.5)


@pytest.mark.parametrize("offset", [-0.03, 0.0, 0.03])
def test_loop_anchor_at_shared_checkpoint_follows_aligned_exit(offset):
    # Polo-like closure. Centimetres of noise can put the pose on the arrival.
    route = PreparedRoute(tuple(
        RouteWaypoint(0, 0, 0., i, map_x=x, map_y=y)
        for i, (x, y) in enumerate(((0., 0.), (-6., -11.), (-30., 40.), (0., 50.)))
    ), True, 4, 0., 120., 5)
    assert select_anchor(route, 0., offset, heading_deg=-118.6).anchor_index == 1
    assert select_anchor(route, 0., 2., heading_deg=-118.6).anchor_index == 0


@pytest.mark.parametrize("attributes", [
    {"role": "hard"}, {"key": False}, {"action_json": '[{"type":"wait"}]'},
])
def test_loop_anchor_preserves_ambiguity_at_special_vertex(attributes):
    route = PreparedRoute((
        RouteWaypoint(0, 0, 0., 0, map_x=0., map_y=0., **attributes),
        RouteWaypoint(0, 0, 0., 1, map_x=-6., map_y=-11.),
        RouteWaypoint(0, 0, 0., 2, map_x=-30., map_y=40.),
        RouteWaypoint(0, 0, 0., 3, map_x=0., map_y=50.),
    ), True, 4, 0., 120., 5)
    result = select_anchor(route, 0., .03, heading_deg=-118.6)
    assert result.reason == "ambiguous_forward_segments"


@pytest.mark.parametrize("stamp,distance,fresh,collision,data_block,confirmed", [
    (11., 2.4, True, False, "", True),
    (10., 2.4, True, False, "", False),
    (11., 2.6, True, False, "", False),
    (11., 2.4, False, False, "", False),
    (11., 2.4, True, True, "", False),
    (11., 2.4, True, False, "COSTMAP_STALE", False),
])
def test_pending_terminal_recheck_requires_new_valid_arrival(
    stamp, distance, fresh, collision, data_block, confirmed,
):
    from salus_navigation.route_recovery import BlockedRecoveryPolicy, RecoveryState

    chunk = RouteChunk((point(0., 0),), 0, 0, 0, (0,))
    completed, brakes = [], []
    policy = BlockedRecoveryPolicy()
    fake = SimpleNamespace(
        _lock=nullcontext(), _chunk=chunk, _recovery=policy, _path_health=None,
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE, mission_id="test", chunk_id=0,
                                 progress=SimpleNamespace(distance_to_target_m=distance),
                                 parent_patrol_id="", prepared=SimpleNamespace(loop=False)),
        _pose=None, _candidate_retry_at_ns=None, _nav_failure_code="NAV_ABORTED",
        _candidate_rejection="candidate_invalid:terminal_pose_not_reached",
        _terminal_pose_rejection=(chunk, 10.), _collision_stop=False,
        _pose_sample=SimpleNamespace(x=3., y=0., source_stamp_s=10.),
        _pose_sample_is_fresh=lambda: fresh, _steady_now=lambda: 1.,
        _retry_data_block=lambda now: "", _recovery_clears=None,
        _event=lambda *args, **kwargs: None, _log_recovery_data_wait=lambda decision: None,
        _complete_current_chunk=completed.append, _stop_for_recovery=brakes.append,
    )
    fake._confirm_terminal_pose_after_success = (
        lambda reason: RouteExecutorNode._confirm_terminal_pose_after_success(fake, reason))
    RouteExecutorNode._tick_recovery(fake)
    assert policy.state == RecoveryState.PENDING
    fake._steady_now = lambda: 1.2
    fake._collision_stop = collision
    fake._retry_data_block = lambda now: data_block
    fake._pose_sample = SimpleNamespace(x=distance, y=0., source_stamp_s=stamp)
    RouteExecutorNode._tick_recovery(fake)
    assert completed == (["recovery_geometry"] if confirmed else [])
    if confirmed:
        assert not brakes and policy.state == RecoveryState.CLEAR
    elif not collision and not data_block:
        fake._steady_now = lambda: 2.6
        RouteExecutorNode._tick_recovery(fake)
        assert len(brakes) == 1


@pytest.mark.parametrize("xs,x,y,expected", [
    ((0, 35, 54), 47.7, .4, 2),
    ((0, 25), 14.8, .6, 1),
    ((0, 35, 54), 47.7, 6, 0),
    ((0, 35, 54), -4, 0, 0),
    ((0, 35, 54), 10, 0, 1),
])
def test_recovery_projection_on_current_leg(xs, x, y, expected):
    from salus_navigation.route_chunker import passed_guide_count
    points = tuple(RouteWaypoint(0, 0, 0, 38, key=False, map_x=v, map_y=0)
                   for v in xs[:-1]) + (point(xs[-1], 39),)
    assert passed_guide_count(points, (x, y), 5.) == expected


def test_projection_preserves_boundaries_and_ambiguous_turns():
    from dataclasses import replace
    from salus_navigation.route_chunker import passed_guide_count
    a = replace(point(0, 37), key=False)
    b = replace(point(35, 37), key=False)
    for middle in (replace(b, key=True), replace(b, action_json='hold'),
                   replace(b, yaw_explicit=True), replace(b, map_y=12)):
        assert passed_guide_count((a, middle, point(54, 38)), (48, 0), 5.) == 0


@pytest.mark.parametrize("retry,fresh", [(True, True), (False, True), (False, False)])
def test_polo_recovery_retains_checkpoint_and_hold_identity(retry, fresh):
    from unittest.mock import Mock
    coords = ([(47.57, -3.56), (12.69, -.66), (-6.31, .92)] if retry
              else [(14.74, -1.09), (-10.16, .35)])
    points = tuple(RouteWaypoint(0, 0, 175, 38 if retry else 37, key=False, map_x=x, map_y=y)
                   for x, y in coords[:-1]) + (
        RouteWaypoint(0, 0, 175, 39 if retry else 38, map_x=coords[-1][0], map_y=coords[-1][1]),)
    chunk = RouteChunk(points, 0, len(points)-1, 2, (2,))
    mission = RouteMission(prepared=PreparedRoute(points, True, 40, 35., 120., 5), loop_iteration=2)
    node = SimpleNamespace(
        _mission=mission, _reached_occurrences=set(), _pose_sample=SimpleNamespace(x=0., y=0.),
        _pose_sample_is_fresh=lambda: fresh, _publish_paths=Mock(), _send_chunk=Mock(),
        get_parameter=lambda name: SimpleNamespace(value=5. if 'segment' in name else 1.2))
    if retry:
        RouteExecutorNode._dispatch_retry(node, chunk, len(points))
    else:
        job = {"original": (chunk, 0, 2)}
        RouteExecutorNode._restore_bypass_chunk(node, job)
        assert job["original"][0] is node._chunk
    assert node._chunk.waypoints == (points[-1:] if fresh else points)
    assert node._chunk.start == mission.target_index == (chunk.end if fresh else 0)
    assert node._chunk.checkpoint_iterations == (2,)
    assert mission.reached == 0
