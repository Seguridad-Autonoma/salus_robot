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


def test_confirmed_occupancy_starts_bypass_before_nav_failure(monkeypatch):
    from salus_navigation.route_model import RouteChunk

    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    successor = replace(point, input_index=37, map_x=12.)
    key = ("mission", 1, 36)
    replacement = RouteChunk((successor,), 37, 37, 1, (1,))
    pending = Mock(return_value=(key, point))
    cancel = Mock()
    hold = SimpleNamespace(service_is_ready=Mock(return_value=True))
    node = SimpleNamespace(
        _waypoint_occupancy_enabled=True, _early_occupied_bypass=True,
        _nav_failure_code="", _guide_map=(grid(stamp=10.), 10.),
        _retry_data_block=lambda now: "",
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)),
        _pose=SimpleNamespace(x=0., y=0.),
        _pose_sample_is_fresh=Mock(return_value=True),
        _action=None,
        _goal_request_pending=False,
        _recovery_clears=None,
        _pending_waypoint_for_occupancy=pending,
        _steady_now=Mock(return_value=10.),
        _waypoint_occupancy=SimpleNamespace(confirmed=Mock(return_value=True)),
        _chunk=SimpleNamespace(checkpoint_occurrences=((0, 36, 1),)),
        _mission=SimpleNamespace(
            prepared=SimpleNamespace(loop=True), mission_id="mission",
            target_index=36, loop_iteration=1,
        ),
        _nav_goal_horizon_m=20.,
        _bypass_hold=hold,
        _goal_epoch=0,
        _cancel_goal=SimpleNamespace(call_async=cancel),
        get_parameter=Mock(return_value=SimpleNamespace(value=2.)),
        _event=Mock(),
    )
    cancel.return_value = object()
    monkeypatch.setattr(
        "salus_navigation.route_executor_node.bypass_checkpoint",
        Mock(return_value=replacement),
    )

    node._early_occupied_bypass = False
    assert not RouteExecutorNode._begin_waypoint_bypass(node, "")
    node._early_occupied_bypass = True
    node._guide_map = (grid(stamp=9.), 10.)
    assert not RouteExecutorNode._begin_waypoint_bypass(node, "")
    node._guide_map = (grid(stamp=10.), 10.)
    assert RouteExecutorNode._begin_waypoint_bypass(node, "")
    assert node._waypoint_bypass["stage"] == "cancel"
    assert node._waypoint_bypass["replacement"] is replacement
    cancel.assert_called_once()
    assert node._event.call_args.args[1] == "WAYPOINT_BYPASS_PREVIEW_STARTED"


def test_bypass_goal_keeps_resolved_route_tangent():
    from salus_navigation.route_executor_node import chunk_goal_request
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    successor = RouteWaypoint(
        0., 0., -4.37, 37, map_x=12., map_y=0., yaw_explicit=False,
    )
    chunk = RouteChunk((successor,), 37, 37, 1, (1,))
    route = PreparedRoute((successor,), True, 1, 0., 20., 1,
                          auto_yaw_policy="route_tangent")

    regular = chunk_goal_request(
        chunk, route, approach_xy=(0., 0.), approach_heading_deg=-93.,
    )
    bypass = chunk_goal_request(
        chunk, route, approach_xy=(0., 0.), approach_heading_deg=-93.,
        preserve_first_route_yaw=True,
    )

    assert regular.yaws_deg[0] == -93.
    assert bypass.yaws_deg[0] == -4.37


def test_cleared_occupancy_after_hold_revalidates_original_goal():
    from salus_navigation.route_model import RoutePhase

    original = object()
    future = SimpleNamespace(
        done=Mock(return_value=True),
        result=Mock(return_value=SimpleNamespace(
            success=True, message="hold-1",
        )),
    )
    key = ("mission", 1, 36)
    job = {
        "key": key, "stage": "hold", "forward": False, "future": future, "early": True,
        "original": (original, 36, 1), "deadline": 30.,
    }
    node = SimpleNamespace(
        _waypoint_bypass=job,
        _steady_now=Mock(return_value=12.),
        _pose_sample_is_fresh=lambda: True, _retry_data_block=lambda now: "",
        _guide_map=(grid(stamp=12.), 12.), _pending_waypoint_for_occupancy=lambda: (key, None),
        _waypoint_occupancy=SimpleNamespace(
            confirmed=Mock(return_value=False), cleared=Mock(return_value=True),
        ),
        _chunk=None,
        _mission=SimpleNamespace(
            target_index=37, loop_iteration=1, phase=RoutePhase.ACTIVE,
        ),
        _recovery=SimpleNamespace(reset=Mock()),
        _checkpoint_tracker_key="old",
        _publish_paths=Mock(),
        _send_chunk=Mock(),
        get_clock=Mock(return_value=SimpleNamespace(
            now=Mock(return_value=SimpleNamespace(nanoseconds=12_000_000_000)),
        )),
    )

    RouteExecutorNode._tick_waypoint_bypass(node)

    assert node._chunk is original
    assert node._mission.target_index == 36
    assert job["stage"] == "validating"
    assert job["reverted"] is True
    assert job["hold_id"] == "hold-1"
    node._send_chunk.assert_called_once()


def test_cleared_occupancy_during_successor_validation_cancels_provisional_goal():
    key = ("mission", 1, 36)
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    cancel_future = object()
    job = {"key": key, "stage": "validating", "early": True, "reverted": False,
           "deadline": 30., "hold_id": "hold-1"}
    cancel = Mock(return_value=cancel_future)
    node = SimpleNamespace(
        _waypoint_bypass=job, _steady_now=Mock(return_value=12.),
        _pose_sample_is_fresh=Mock(return_value=True),
        _retry_data_block=Mock(return_value=""),
        _pending_waypoint_for_occupancy=Mock(return_value=(key, point)),
        _bypass_occupancy_cleared=Mock(return_value=True),
        _guide_map=(grid(stamp=12.), 12.),
        _waypoint_occupancy=SimpleNamespace(cleared=Mock(return_value=True)),
        _cancel_goal=SimpleNamespace(call_async=cancel),
        get_clock=Mock(return_value=SimpleNamespace(
            now=Mock(return_value=SimpleNamespace(nanoseconds=12_000_000_000)),
        )),
        get_parameter=Mock(return_value=SimpleNamespace(value=2.)),
        _fail_waypoint_bypass=Mock(),
    )

    RouteExecutorNode._tick_waypoint_bypass(node)

    assert job["stage"] == "revert_cancel"
    assert job["future"] is cancel_future
    assert job["deadline"] == 14.
    cancel.assert_called_once()
    node._fail_waypoint_bypass.assert_not_called()


def test_cleared_occupancy_reacquires_hold_before_original_goal_dispatch():
    original = object()
    cancel_future = SimpleNamespace(
        done=Mock(return_value=True),
        result=Mock(return_value=SimpleNamespace(ok=True)),
    )
    hold_future = SimpleNamespace(
        done=Mock(return_value=True),
        result=Mock(return_value=SimpleNamespace(success=True, message="hold-2")),
    )
    hold = SimpleNamespace(call_async=Mock(return_value=hold_future))
    job = {
        "key": ("mission", 1, 36), "stage": "revert_cancel", "early": True,
        "future": cancel_future, "deadline": 30., "hold_id": "hold-1",
        "original": (original, 36, 1),
    }
    node = SimpleNamespace(
        _waypoint_bypass=job, _steady_now=Mock(return_value=12.),
        _pose_sample_is_fresh=Mock(return_value=True),
        _retry_data_block=Mock(return_value=""),
        _bypass_hold=hold, _mission=SimpleNamespace(target_index=37, loop_iteration=1),
        _recovery=SimpleNamespace(reset=Mock()), _checkpoint_tracker_key="old",
        _prepare_checkpoint_tracker=Mock(), _publish_paths=Mock(), _send_chunk=Mock(),
        get_clock=Mock(return_value=SimpleNamespace(
            now=Mock(return_value=SimpleNamespace(nanoseconds=12_000_000_000)),
        )),
        _fail_waypoint_bypass=Mock(),
    )

    RouteExecutorNode._tick_waypoint_bypass(node)
    assert job["stage"] == "revert_hold"
    RouteExecutorNode._tick_waypoint_bypass(node)

    assert job["stage"] == "validating"
    assert job["reverted"] is True
    assert job["hold_id"] == "hold-2"
    assert node._chunk is original
    assert node._mission.target_index == 36
    assert node._mission.loop_iteration == 1
    hold.call_async.assert_called_once()
    node._prepare_checkpoint_tracker.assert_called_once()
    node._send_chunk.assert_called_once()
    node._fail_waypoint_bypass.assert_not_called()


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


def test_loss_of_evidence_does_not_imply_a_free_checkpoint():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 22, map_x=0., map_y=0.)
    key = ("patrol", 0, 22)
    for t in (10., 11.):
        evidence.observe(key, point, grid((0., 0., 254), stamp=t), received_at=t)
    assert evidence.confirmed(key, now=11.)
    assert not evidence.cleared(key, now=12.)
    for cost in (255, 254):
        t = 12. + (255 - cost)
        evidence.observe(key, point, grid((0., 0., cost), stamp=t), received_at=t)
        assert not evidence.cleared(key, now=t)
    evidence.observe(key, point, grid(stamp=14.), received_at=14.)
    assert evidence.cleared(key, now=14.)
    assert not evidence.cleared(key, now=15.)
    assert not evidence.cleared(("patrol", 1, 22), now=14.)


def test_pending_transition_cannot_dispatch_after_loss_of_pose():
    for stage in ("cancel", "hold"):
        node = SimpleNamespace(
            _waypoint_bypass=dict(stage=stage, deadline=15., future=Mock(),
                                  key=("patrol", 0, 22), early=True),
            _steady_now=lambda: 12., _pose_sample_is_fresh=lambda: False,
            _fail_waypoint_bypass=Mock(), _send_chunk=Mock(),
        )
        RouteExecutorNode._tick_waypoint_bypass(node)
        node._fail_waypoint_bypass.assert_called_once_with("WAYPOINT_BYPASS_STALE_INPUTS")
        node._send_chunk.assert_not_called()
