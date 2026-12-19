"""Characterize the 34 + 65 + 53 metre open straight before enabling rolling."""
from dataclasses import replace
from math import nan

from salus_navigation.route_chunker import build_chunk, limit_chunk_to_horizon, next_start
from salus_navigation.route_model import RouteWaypoint
from salus_navigation.route_preparation import prepare


def straight():
    return prepare([
        RouteWaypoint(0, 0, nan, i, map_x=x, map_y=0)
        for i, x in enumerate((34, 99, 152))
    ], loop=False, input_count=3, spacing_m=35, chunk_span_m=120,
        chunk_max_waypoints=5, curve_tangent=True)


def initial(route):
    chunk = build_chunk(route, 0, mode="adaptive_dense", dispatch_xy=(0, 0),
                        nav_horizon_m=120)
    return limit_chunk_to_horizon(route, chunk, robot_xy=(0, 0), max_goal_distance_m=120)


def test_baseline_has_a_terminal_before_the_last_leg():
    route = straight()
    first = initial(route)
    assert [p.map_x for p in first.waypoints] == [34, 69, 99]
    second = build_chunk(route, next_start(route, first), mode="adaptive_dense")
    assert [p.map_x for p in second.waypoints] == [134, 152]
    assert first.checkpoint_occurrences == ((0, 0, 0), (2, 1, 0))


def test_rolling_preserves_guides_and_originals_in_order():
    from salus_navigation.route_chunker import rolling_itinerary
    r = straight()
    extended = rolling_itinerary(r, initial(r), robot_xy=(0, 0), horizon_m=120)
    assert extended.rolling and not initial(r).rolling
    assert extended.waypoints == r.waypoints
    assert extended.checkpoint_occurrences == ((0, 0, 0), (2, 1, 0), (4, 2, 0))
    assert next_start(r, extended) == len(r.waypoints)
    for x, end in [(0, 99), (15, 134), (33, 152)]:
        window = limit_chunk_to_horizon(r, extended, robot_xy=(x, 0),
                                        max_goal_distance_m=120)
        assert window.waypoints[-1].map_x == end


def test_no_extension_through_a_required_stop_or_unusable_geometry():
    from salus_navigation.route_chunker import rolling_itinerary
    r = straight()
    original = initial(r)
    for key in (0, 2, 3, 4):
        for change in (dict(action_json='[{"type":"brake_hold"}]'), dict(role="hard"),
                       dict(yaw_explicit=True), dict(map_y=3), dict(map_x=nan)):
            points = list(r.waypoints)
            points[key] = replace(points[key], **change)
            altered = replace(r, waypoints=tuple(points))
            assert rolling_itinerary(altered, original, robot_xy=(0, 0),
                                     horizon_m=120) is original
    for altered in (replace(r, loop=True), replace(r, auto_yaw_policy="legacy"),
                    replace(r, chunk_max_waypoints=4), replace(r, chunk_span_m=60)):
        assert rolling_itinerary(altered, original, robot_xy=(0, 0), horizon_m=120) is original
    for xy, limit in [((0, 0), 80), ((nan, 0), 120), ((0, 5), 120)]:
        assert rolling_itinerary(r, original, robot_xy=xy, horizon_m=limit) is original


def test_sim_tree_only_plans_window_and_checks_before_copy_and_success():
    from pathlib import Path
    from xml.etree import ElementTree
    root = Path(__file__).parents[1]
    tree = ElementTree.parse(root / "config/navigation_rolling_sim.xml")
    assert tree.find(".//SelectWindow").get("goals") == "{goals}"
    assert tree.find(".//IsPathHealthValid[@data_only]").get("wait_on_obstacle") == "true"
    assert tree.find(".//Sequence[@name='StopAndWaitForPathData']/Wait") is not None
    assert tree.find(".//ComputePathThroughPoses").get("goals") == "{window}"
    checks = tree.find(".//Sequence[@name='ComputeHealthyPathThroughPoses']")
    assert [child.tag for child in checks] == [
        "TracePlanning", "MatchesTerminal", "IsPathHealthValid", "IsPathHealthValid", "CopyPath"]
    assert [c.get("context") for c in checks.findall("IsPathHealthValid")] == ["3", "1"]
    assert all(c.get("goals") == "{window}" for c in checks.findall("IsPathHealthValid"))
    assert tree.find(".//Sequence[@name='RequireFinalArrival']")[-1].get("goals") == "{goals}"
    for launch in (root / "launch").glob("*real*.py"):
        assert "SALUS_SIM_ROLLING_HORIZON" not in launch.read_text()


def test_unavailable_rolling_service_never_falls_back_to_unbounded_dispatch():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from salus_navigation.route_executor_node import RouteExecutorNode
    from salus_navigation.route_chunker import rolling_itinerary
    r = straight()
    chunk = rolling_itinerary(r, initial(r), robot_xy=(0, 0), horizon_m=120)
    for client in (None, Mock(is_ready=False)):
        if client is not None:
            client.service_is_ready.return_value = False
        node = SimpleNamespace(_chunk=chunk, _set_goal=Mock(), _rolling_client=client,
                               _pause=Mock())
        RouteExecutorNode._send_confirmed_chunk(node, object())
        node._pause.assert_called_once_with("ROLLING_GOAL_SERVICE_UNAVAILABLE")
        node._set_goal.call_async.assert_not_called()


def test_rotated_translated_straight_with_different_distances_and_later_stop():
    from salus_navigation.route_chunker import rolling_itinerary
    r = prepare([
        RouteWaypoint(0, 0, nan, i, map_x=7, map_y=200-y,
                      role="hard" if i == 3 else "normal")
        for i, y in enumerate((29, 94, 148, 170))
    ], loop=False, input_count=4, spacing_m=35, chunk_span_m=120,
        chunk_max_waypoints=8, curve_tangent=True)
    xy = (7, 200)
    first = build_chunk(r, 0, mode="adaptive_dense", dispatch_xy=xy,
                        nav_horizon_m=120)
    first = limit_chunk_to_horizon(r, first, robot_xy=xy, max_goal_distance_m=120)
    extended = rolling_itinerary(r, first, robot_xy=xy, horizon_m=120)
    assert extended.rolling
    assert [p.input_index for p in extended.waypoints if p.key] == [0, 1, 2]
    assert r.waypoints[next_start(r, extended)].role == "hard"


def test_extend_return_through_curve_to_mandatory_terminal_only():
    from salus_navigation.route_chunker import rolling_itinerary
    coords = [(159, 30), (125, 30), (85, 30), (45, 30), (0, 30),
              (-7.5, 28), (-13, 22.5), (-15, 15), (-13, 7.5), (-7.5, 2), (0, 0)]
    r = prepare([RouteWaypoint(0, 0, nan, i, map_x=x, map_y=y,
                               role="hard" if i == 10 else "normal")
                 for i, (x, y) in enumerate(coords)], loop=False, input_count=11,
                spacing_m=35, chunk_span_m=120, chunk_max_waypoints=5, curve_tangent=True)
    first = build_chunk(r, 0, mode="adaptive_dense")
    chunk = rolling_itinerary(r, first, robot_xy=(166, 30), horizon_m=120,
                              patrol_connector=True)
    assert chunk.rolling and chunk.waypoints == r.waypoints
    assert chunk.waypoints[-1].role == "hard"


def test_circuit_crossing_preserves_occurrences_and_never_spans_full_lap():
    from math import cos, pi, sin
    from salus_navigation.route_chunker import rolling_itinerary
    pts = [RouteWaypoint(0, 0, nan, i, map_x=15*cos(i*pi/8), map_y=15*sin(i*pi/8))
           for i in range(16)]
    r = prepare(pts, loop=True, input_count=16, spacing_m=35, chunk_span_m=120,
                chunk_max_waypoints=5, curve_tangent=True)
    first = build_chunk(r, 13, 3, mode="adaptive_dense")
    chunk = rolling_itinerary(r, first, robot_xy=(0, -15), horizon_m=120)
    assert chunk.rolling and len(first.waypoints) < len(chunk.waypoints) < 16
    assert chunk.checkpoint_iterations == tuple(3 + (13+i)//16 for i in range(len(chunk.waypoints)))
    assert next_start(r, chunk) == (13+len(chunk.waypoints)) % 16


def test_long_ring_ends_at_a_straight_checkpoint_before_a_remote_sharp_bend():
    from salus_navigation.route_chunker import rolling_itinerary
    for width, expected in ((12, 11), (40, 32)):
        coords = [(i*8, 0) for i in range(1, width+1)] + [(width*8, 8), (0, 8)]
        route = prepare([RouteWaypoint(0, 0, nan, i, map_x=x, map_y=y)
                         for i, (x, y) in enumerate(coords)], loop=True, input_count=len(coords),
                        spacing_m=35, chunk_span_m=120, chunk_max_waypoints=5, curve_tangent=True)
        first = initial(route)
        chunk = rolling_itinerary(route, first, robot_xy=(0, 0), horizon_m=120)
        assert chunk.rolling and len(chunk.waypoints) == expected
        assert len(chunk.checkpoint_iterations) == expected
        assert chunk.waypoints[-1].key
        assert next_start(route, chunk) == expected


def test_return_to_required_action_only_after_ordered_lap():
    from salus_navigation.patrol_domain import PatrolPhase, PatrolRoute, route_roles_for_phase
    from math import cos, pi, sin
    from salus_navigation.route_chunker import rolling_itinerary
    pts = [RouteWaypoint(0, 0, nan, i, map_x=15*cos(i*pi/8), map_y=15*sin(i*pi/8))
           for i in range(16)]
    pts[1] = replace(pts[1], action_json='[{"type":"brake_hold","duration_s":0.6,"brake_pct":30}]')
    patrol = PatrolRoute(tuple(pts), tuple(p.action_json for p in pts))
    roles = route_roles_for_phase(PatrolPhase.PATROL, patrol)
    assert roles[1] == "hard"
    pts = [replace(p, role=role) for p, role in zip(pts, roles)]
    route = prepare(pts, loop=True, input_count=16, spacing_m=35, chunk_span_m=120,
                    chunk_max_waypoints=5, curve_tangent=True)
    first = build_chunk(route, 2, 1, mode="adaptive_dense")
    xy = (pts[1].map_x, pts[1].map_y)
    chunk = rolling_itinerary(route, first, robot_xy=xy, horizon_m=120)
    assert chunk.rolling
    assert [p.input_index for p in chunk.waypoints] == [*range(2, 16), 0, 1]
    assert chunk.checkpoint_iterations == (1,)*14 + (2, 2)
    assert not any(p.action_json for p in chunk.waypoints[:-1])
    assert chunk.waypoints[-1].action_json == pts[1].action_json
    assert next_start(route, chunk) == 2


def test_join_complete_windows_only_across_a_straight_lap_boundary():
    from salus_navigation.route_chunker import rolling_itinerary
    coords = [(45, 0), (56, 5), (68, 10), (78, 6), (82, -5),
              (92, -43), (0, -42), (0, 0), (28, 0)]
    pts = [RouteWaypoint(0, 0, nan, i, map_x=x, map_y=y)
           for i, (x, y) in enumerate(coords)]
    route = prepare(pts, loop=True, input_count=9, spacing_m=35, chunk_span_m=120,
                    chunk_max_waypoints=5, curve_tangent=True)
    start = len(route.waypoints)-2
    first = build_chunk(route, start, 3, mode="adaptive_dense")
    assert first.end == len(route.waypoints)-1
    xy = (0, -11)
    extended = rolling_itinerary(route, first, robot_xy=xy, horizon_m=120)
    assert extended.rolling
    assert extended.checkpoint_iterations == (3, 3, 4, 4)
    assert extended.end == 1
    for change in (dict(role="hard"), dict(action_json="[]"), dict(yaw_explicit=True),
                   dict(map_x=28, map_y=20), dict(map_y=nan)):
        modified = replace(route, waypoints=(replace(route.waypoints[0], **change),
                                            *route.waypoints[1:]))
        assert rolling_itinerary(modified, first, robot_xy=xy, horizon_m=120) is first
