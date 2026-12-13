from dataclasses import replace
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

from diagnostic_msgs.msg import DiagnosticStatus

from salus_navigation.blocked_waypoint import WaypointOccupancy
from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import RouteWaypoint
from test_restart_clearance import grid


def test_requires_distinct_lethal_maps_and_fresh_receipt():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    key = ("mission", 1, 36)
    evidence.observe(key, point, grid((1.35, .1, 254)), received_at=10.)
    evidence.observe(key, point, grid((1.35, .1, 254)), received_at=11.)
    assert not evidence.confirmed(key, now=11.)
    evidence.observe(key, point, grid((1.35, .1, 254), stamp=11.), received_at=11.)
    assert evidence.confirmed(key, now=11.5)
    assert not evidence.confirmed(key, now=12.)
    assert not evidence.confirmed(("mission", 2, 36), now=11.5)


def test_inflation_and_protected_checkpoints_do_not_confirm():
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    for target, cost in ((point, 253), (replace(point, role="hard"), 254),
                         (replace(point, action_json="{}"), 254),
                         (replace(point, yaw_explicit=True), 254),
                         (replace(point, key=False), 254)):
        evidence = WaypointOccupancy()
        for stamp in (10., 11.):
            evidence.observe(0, target, grid((1.35, .1, cost), stamp=stamp), received_at=stamp)
        assert not evidence.confirmed(0, now=11.)


def test_free_update_breaks_confirmation_sequence():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    evidence.observe(0, point, grid((1.35, .1, 254), stamp=10.), received_at=10.)
    evidence.observe(0, point, grid(stamp=11.), received_at=11.)
    evidence.observe(0, point, grid((1.35, .1, 254), stamp=12.), received_at=12.)
    assert not evidence.confirmed(0, now=12.)


def test_bypass_selects_next_real_point_without_modifying_route():
    from salus_navigation.blocked_waypoint import bypass_checkpoint
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    blocked = RouteWaypoint(0., 0., 0., 36, map_x=4., map_y=0.)
    synthetic = replace(blocked, key=False, map_x=8.)
    successor = replace(blocked, input_index=37, role="hard", map_x=12.)
    points = (blocked, synthetic, successor)
    route = PreparedRoute(points, True, 2, 4., 20., 3)
    active = RouteChunk((blocked,), 0, 0, 1, (1,))
    result = bypass_checkpoint(route, active, (0, 36, 1), robot_xy=(0., 0.), horizon_m=20.)
    assert result.waypoints == (successor,)
    assert result.checkpoint_occurrences == ((0, 37, 1),)
    assert route.waypoints == points
    assert bypass_checkpoint(route, active, (0, 36, 1), robot_xy=(0., 0.), horizon_m=10.) is None


def test_bypass_wrap_preserves_checkpoint_iteration():
    from salus_navigation.blocked_waypoint import bypass_checkpoint
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    first = RouteWaypoint(0., 0., 0., 0, map_x=0., map_y=0.)
    last = replace(first, input_index=1, map_x=7.)
    route = PreparedRoute((first, last), True, 2, 4., 20., 3)
    chunk = RouteChunk((last, first), 1, 0, 3, (3, 4))
    result = bypass_checkpoint(route, chunk, (0, 1, 3), robot_xy=(1., 0.), horizon_m=20.)
    assert result.checkpoint_occurrences == ((0, 0, 4),)
    assert bypass_checkpoint(
        replace(route, loop=False), chunk, (0, 1, 3), robot_xy=(1., 0.), horizon_m=20.,
    ) is None


def test_costmap_callback_reports_confirmed_occupancy_once(monkeypatch):
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    key = ("mission", 1, 36)
    node = SimpleNamespace(
        _lock=Lock(),
        _pending_waypoint_for_occupancy=lambda: (key, point),
        _steady_now=Mock(side_effect=[10., 11., 11.1]),
        get_clock=Mock(),
        _reported_occupied_waypoint=None,
        _waypoint_occupancy=WaypointOccupancy(),
        _event=Mock(),
    )
    node.get_clock.return_value.now.side_effect = [
        SimpleNamespace(nanoseconds=stamp) for stamp in (10_000_000_000, 11_000_000_000, 11_100_000_000)
    ]
    monkeypatch.setattr(
        "salus_navigation.route_executor_node.costmap_view_from_message",
        lambda message: message.view,
    )
    for stamp in (10., 11., 11.1):
        message = SimpleNamespace(
            header=SimpleNamespace(frame_id="map"),
            view=grid((1.35, .1, 254), stamp=stamp),
        )
        RouteExecutorNode._on_waypoint_costmap(node, message)
        if stamp == 10.:
            node._event.assert_not_called()

    assert node._waypoint_occupancy.confirmed(key, now=11.1)
    node._event.assert_called_once_with(
        DiagnosticStatus.WARN, "ROUTE_CHECKPOINT_OCCUPIED",
        "lethal occupancy intersects the pending checkpoint footprint",
        mission_id="mission", loop_iteration=1, input_index=36,
        reason_code="WAYPOINT_OCCUPIED",
    )


def test_guide_precheck_uses_oriented_footprint_and_preserves_checkpoints():
    from salus_navigation.blocked_waypoint import blocked_guide_count

    key = RouteWaypoint(0., 0., 90., 40, map_x=0., map_y=0.)
    guide = replace(key, key=False)
    obstacle = grid((.1, 1.3, 254))
    assert blocked_guide_count((guide, key), obstacle, now_s=10.2) == 1
    assert blocked_guide_count((guide, guide, key), obstacle, now_s=10.2) == 2
    for points in [(guide,), (key, guide, key), (replace(guide, yaw_deg=0.), key)]:
        assert blocked_guide_count(points, obstacle, now_s=10.2) == 0
    for stale_or_uncertain in [grid((0., 0., 253)), grid((0., 0., 194)),
                               grid((.1, 1.3, 254), (0., 0., 255)),
                               replace(obstacle, stamp_s=9.), replace(obstacle, stamp_s=11.)]:
        assert blocked_guide_count((guide, key), stale_or_uncertain, now_s=10.2) == 0
