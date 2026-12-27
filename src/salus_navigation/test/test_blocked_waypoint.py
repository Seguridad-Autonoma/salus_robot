from dataclasses import replace
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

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
        _reported_occupied_waypoint=None, _nav_failure_code="", _arrival_dispatch_ns=None,
        _waypoint_occupancy=WaypointOccupancy(),
        _observe_lookahead_checkpoint=Mock(),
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
    assert node._observe_lookahead_checkpoint.call_count == 3
    assert all(call.args == (key,) for call in node._observe_lookahead_checkpoint.call_args_list)


@pytest.mark.parametrize("transit, retain", [
    (None, True), ("NO_VALID_PATH", False), ("WAYPOINT_INSUFFICIENT_CLEARANCE", False),
    ("PLANNER_U_TURN", False), ("PERSISTENT_APPROACH_BLOCKED", False),
    ("PLANNER_LOOP", False),
])
def test_early_bypass_arms_timer_only_after_fresh_map(monkeypatch, transit, retain):
    from salus_navigation.route_model import RouteChunk

    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    successor = replace(point, input_index=37, map_x=12.)
    key = ("mission", 1, 36)
    replacement = RouteChunk((successor,), 37, 37, 1, (1,))
    pending = Mock(return_value=(key, point))
    cancel = Mock()
    hold = SimpleNamespace(service_is_ready=Mock(return_value=True))
    node = SimpleNamespace(
        _permit_timer=Mock(),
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
        _waypoint_occupancy=SimpleNamespace(
            confirmed=Mock(return_value=True), ready_for_preview=Mock(return_value=True)),
        _chunk=SimpleNamespace(checkpoint_occurrences=((0, 36, 1),)),
        _mission=SimpleNamespace(
            prepared=SimpleNamespace(loop=True), mission_id="mission",
            target_index=36, loop_iteration=1,
        ),
        _nav_goal_horizon_m=20.,
        _bypass_hold=hold, _early_hold=hold,
        _goal_epoch=0,
        _cancel_goal=SimpleNamespace(call_async=cancel),
        get_parameter=Mock(return_value=SimpleNamespace(value=2.)),
        _event=Mock(),
    )
    cancel.return_value = object()
    select = Mock(return_value=replacement)
    monkeypatch.setattr(
        "salus_navigation.route_executor_node.bypass_checkpoint", select,
    )

    node._early_occupied_bypass = False
    assert not RouteExecutorNode._begin_waypoint_bypass(node, "")
    node._early_occupied_bypass = True
    node._waypoint_occupancy.confirmed.return_value = transit is None
    node._guide_map = (grid(stamp=9.), 10.)
    assert not RouteExecutorNode._begin_waypoint_bypass(node, "", transit=transit)
    node._guide_map = (grid(stamp=10.), 10.)
    if transit is None:
        node._waypoint_occupancy.ready_for_preview.return_value = False
        assert not RouteExecutorNode._begin_waypoint_bypass(node, "")
        cancel.assert_not_called()
        node._waypoint_occupancy.ready_for_preview.return_value = True
    node._permit_timer.reset.assert_not_called()
    assert RouteExecutorNode._begin_waypoint_bypass(node, "", transit=transit)
    assert select.call_args.kwargs["retain_suffix"] is retain
    assert node._waypoint_bypass["passage"] is (transit not in ("NO_VALID_PATH", "PLANNER_U_TURN"))
    node._permit_timer.reset.assert_called_once_with()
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

    original = SimpleNamespace(waypoints=(SimpleNamespace(key=True),))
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
    evidence = WaypointOccupancy()
    for stamp in (10., 11.):
        evidence.observe(key, point, grid((1.35, .1, 254), stamp=stamp), received_at=stamp)
    assert evidence.confirmed(key, now=11.)
    free = grid(stamp=12.)
    evidence.observe(key, point, free, received_at=12.)
    assert not evidence.confirmed(key, now=12.)
    cancel_future = object()
    job = {"key": key, "stage": "validating", "early": True, "reverted": False,
           "deadline": 30., "hold_id": "hold-1"}
    cancel = Mock(return_value=cancel_future)
    node = SimpleNamespace(
        _waypoint_bypass=job, _steady_now=Mock(return_value=12.),
        _pose_sample_is_fresh=Mock(return_value=True),
        _retry_data_block=Mock(return_value=""),
        _pending_waypoint_for_occupancy=Mock(return_value=(key, point)),
        _guide_map=(free, 12.),
        _waypoint_occupancy=evidence,
        _cancel_goal=SimpleNamespace(call_async=cancel),
        get_clock=Mock(return_value=SimpleNamespace(
            now=Mock(return_value=SimpleNamespace(nanoseconds=12_000_000_000)),
        )),
        get_parameter=Mock(return_value=SimpleNamespace(value=2.)),
        _fail_waypoint_bypass=Mock(),
    )

    node._bypass_occupancy_cleared = RouteExecutorNode._bypass_occupancy_cleared.__get__(node)
    RouteExecutorNode._tick_waypoint_bypass(node)

    assert job["stage"] == "revert_cancel"
    assert job["future"] is cancel_future
    assert job["deadline"] == 14.
    cancel.assert_called_once()
    node._fail_waypoint_bypass.assert_not_called()


def test_cleared_occupancy_reacquires_hold_before_original_goal_dispatch():
    original = SimpleNamespace(waypoints=(SimpleNamespace(key=True),))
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
        _bypass_hold=hold, _early_hold=hold, _mission=SimpleNamespace(target_index=37, loop_iteration=1),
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


def test_pending_transition_is_rejected_after_checkpoint_identity_changes():
    old_key = ("mission", 0, 22)
    new_key = ("replacement", 0, 22)
    job = {"key": old_key, "stage": "validating", "early": True,
           "reverted": False, "deadline": 30.}
    node = SimpleNamespace(
        _waypoint_bypass=job, _steady_now=Mock(return_value=12.),
        _pose_sample_is_fresh=Mock(return_value=True),
        _retry_data_block=Mock(return_value=""),
        _pending_waypoint_for_occupancy=Mock(return_value=(new_key, object())),
        _fail_waypoint_bypass=Mock(),
    )

    RouteExecutorNode._tick_waypoint_bypass(node)

    node._fail_waypoint_bypass.assert_called_once_with("WAYPOINT_BYPASS_TARGET_CHANGED")


def test_stale_hold_release_from_replaced_mission_cannot_credit_bypass():
    from salus_navigation.route_model import RoutePhase

    job = {"key": ("old-mission", 0, 22), "stage": "validating",
           "hold_id": "old-hold", "dispatched_ns": 10}
    node = SimpleNamespace(
        _lock=Lock(), _waypoint_bypass=job,
        _mission=SimpleNamespace(mission_id="new-mission", phase=RoutePhase.ACTIVE),
        _event=Mock(), _steady_now=Mock(return_value=12.),
    )
    event = SimpleNamespace(
        component="nav_command_server", code="COLLISION_HOLD_RELEASED",
        details=[SimpleNamespace(key="waypoint_hold_id", value="old-hold")],
        stamp=SimpleNamespace(sec=0, nanosec=20),
    )

    RouteExecutorNode._on_bypass_event(node, event)

    assert node._waypoint_bypass is job
    node._event.assert_not_called()


def test_replacing_mission_discards_inflight_bypass_and_late_release():
    from salus_navigation.route_model import RouteMission, RoutePhase

    old_mission_id = "old-mission"
    pending_bypass = {
        "key": (old_mission_id, 0, 22), "stage": "validating",
        "hold_id": "old-hold",
    }
    point = RouteWaypoint(0., 0., 0., 0, map_x=0., map_y=0.)
    request = SimpleNamespace(
        loop=False, parent_patrol_id="", leg_spacing_m=0.,
        chunk_span_m=20., chunk_max_waypoints=5, auto_yaw_policy="",
    )
    node = SimpleNamespace(
        _preparation={
            "epoch": 2, "request": request, "raw": [point], "converted": [point],
        },
        _preparation_rejection="", _pose=None,
        get_parameter=Mock(return_value=SimpleNamespace(value=False)),
        _mission=RouteMission(phase=RoutePhase.ACTIVE, mission_id=old_mission_id),
        _waypoint_bypass=pending_bypass,
        _recovery=SimpleNamespace(reset=Mock()), _recovery_clears=None,
        _checkpoint_tracker=None, _checkpoint_tracker_key=None,
        _reached_occurrences={(old_mission_id, 0, 21)}, _event=Mock(), _lock=Lock(),
        _dispatch=Mock(),
    )

    RouteExecutorNode._activate_prepared(node, node._preparation)

    assert node._mission.phase is RoutePhase.ACTIVE
    assert node._mission.mission_id != old_mission_id
    assert node._waypoint_bypass is None
    assert node._reached_occurrences == set()
    node._dispatch.assert_called_once()

    stale_event = SimpleNamespace(
        component="nav_command_server", code="COLLISION_HOLD_RELEASED",
        details=[SimpleNamespace(key="waypoint_hold_id", value="old-hold")],
        stamp=SimpleNamespace(sec=10, nanosec=0),
    )
    RouteExecutorNode._on_bypass_event(node, stale_event)

    assert node._waypoint_bypass is None
    assert not any(
        call.args[1] in ("WAYPOINT_BYPASS_PREVIEW_ACCEPTED", "ROUTE_CHECKPOINT_SKIPPED")
        for call in node._event.call_args_list
    )


def test_cancelling_during_bypass_discards_late_hold_release():
    from salus_navigation.route_model import RouteMission, RoutePhase

    class ImmediateFuture:
        def add_done_callback(self, callback):
            callback(self)

        def result(self):
            return SimpleNamespace(ok=True, error="")

    future = ImmediateFuture()
    cancel_goal = SimpleNamespace(call_async=Mock(return_value=future))
    brake = SimpleNamespace(call_async=Mock(return_value=future))
    mission = RouteMission(phase=RoutePhase.ACTIVE, mission_id="mission")
    node = SimpleNamespace(
        _lock=Lock(), _preparation_epoch=0, _preparation=None,
        _preparation_rejection="", _waypoint_bypass={
            "key": ("mission", 0, 22), "stage": "validating", "hold_id": "hold",
        },
        _goal_request_pending=True, _recovery=SimpleNamespace(reset=Mock()),
        _recovery_clears=object(), _recovery_checkpoint_reached=True,
        _checkpoint_tracker=object(), _checkpoint_tracker_key=object(),
        _reached_occurrences={("mission", 0, 21)}, _action=None,
        _action_future=None, _mission=mission, _goal_epoch=4,
        _cancel_goal=cancel_goal, _brake=brake, _log_failed_brake=Mock(),
        _nav_cancel_timeout_s=0.1, _event=Mock(),
    )
    response = SimpleNamespace(ok=False, error="")

    node._permit_timer = Mock(is_canceled=Mock(return_value=False))
    RouteExecutorNode._cancel(node, None, response)
    event = SimpleNamespace(
        component="nav_command_server", code="COLLISION_HOLD_RELEASED",
        details=[SimpleNamespace(key="waypoint_hold_id", value="hold")],
        stamp=SimpleNamespace(sec=1, nanosec=0),
    )
    RouteExecutorNode._on_bypass_event(node, event)

    node._permit_timer.cancel.assert_called_once_with()
    assert response.ok and mission.phase is RoutePhase.CANCELLED
    assert node._waypoint_bypass is None
    assert node._goal_epoch == 5
    cancel_goal.call_async.assert_called_once()
    assert node._reached_occurrences == set()
    # The late hold-release cannot emit the accepted/skip events after cancel.
    assert not any(
        call.args[1] in ("WAYPOINT_BYPASS_PREVIEW_ACCEPTED", "ROUTE_CHECKPOINT_SKIPPED")
        for call in node._event.call_args_list
    )


def test_next_checkpoint_occurrence_tracks_loop_wrap_and_skips_synthetics():
    from salus_navigation.blocked_waypoint import next_checkpoint_occurrence
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    first = RouteWaypoint(0., 0., 0., 20, map_x=0., map_y=0.)
    synthetic = replace(first, input_index=-1, key=False, map_x=2.)
    last = replace(first, input_index=22, map_x=4.)
    route = PreparedRoute((first, synthetic, last), True, 2, 2., 20., 3)
    chunk = RouteChunk((last,), 2, 2, 4, (4,))

    result = next_checkpoint_occurrence(route, chunk, (0, 22, 4), "mission")

    assert result == (("mission", 5, 20), first, (0, 20, 5))
    assert next_checkpoint_occurrence(
        replace(route, loop=False), chunk, (0, 22, 4), "mission",
    ) is None


def test_lookahead_occupancy_prepares_diagnostic_candidate_without_dispatch(monkeypatch):
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    active = RouteWaypoint(0., 0., 0., 20, map_x=0., map_y=0.)
    blocked = replace(active, input_index=21, map_x=4.)
    successor = replace(active, input_index=22, map_x=8.)
    route = PreparedRoute((active, blocked, successor), True, 3, 4., 20., 3)
    current_chunk = RouteChunk((active, blocked), 0, 1, 0, (0, 0))
    candidate = RouteChunk((successor,), 2, 2, 0, (0,))
    occupancy = SimpleNamespace(
        observe=Mock(), confirmed=Mock(return_value=True),
    )
    node = SimpleNamespace(
        _waypoint_occupancy_enabled=True, _mission=SimpleNamespace(
            prepared=route, mission_id="mission",
        ),
        _chunk=current_chunk, _pose=SimpleNamespace(x=1., y=2.),
        _lookahead_occupancy=occupancy,
        _lookahead_occupancy_key=("mission", 0, 21),
        _reported_lookahead_occupied_waypoint=None,
        _guide_map=(grid(stamp=12.), 12.), _nav_goal_horizon_m=30.,
        _event=Mock(), _send_chunk=Mock(), _dispatch=Mock(),
    )
    bypass = Mock(return_value=candidate)
    monkeypatch.setattr("salus_navigation.route_executor_node.bypass_checkpoint", bypass)

    RouteExecutorNode._observe_lookahead_checkpoint(node, ("mission", 0, 20))

    occupancy.observe.assert_called_once()
    bypass.assert_called_once()
    provisional_chunk = bypass.call_args.args[1]
    assert provisional_chunk.waypoints == (blocked,)
    assert provisional_chunk.start == 1
    node._event.assert_called_once_with(
        DiagnosticStatus.WARN, "ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED",
        "future checkpoint occupancy confirmed for observation only",
        mission_id="mission", loop_iteration=0, input_index=21,
        active_input_index=20, candidate_successor_index=22,
        reason_code="LOOKAHEAD_OCCUPIED",
    )
    node._send_chunk.assert_not_called()
    node._dispatch.assert_not_called()


def test_preflight_only_defers_fresh_lethal_evidence():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    key = ("mission", 1, 36)
    evidence.observe(key, point, grid((1.35, .1, 254)), received_at=10.)
    assert evidence.suspected(key, now=10.)
    assert not evidence.suspected(key, now=11.)
    assert not evidence.suspected(("mission", 2, 36), now=10.)
    evidence.observe(key, point, grid(stamp=10.5), received_at=10.5)
    assert not evidence.suspected(key, now=10.5)


def test_checkpoint_wait_defers_dispatch_and_validates_successor():
    key = ("mission", 1, 36)
    chunk = object()
    node = SimpleNamespace(
        _goal_epoch=2, _chunk=chunk, _checkpoint_wait=(2, chunk, key, 13., 9.),
        _pending_waypoint_for_occupancy=lambda: (key, None),
        _steady_now=Mock(return_value=10.), _collision_stop=False,
        _waypoint_occupancy=SimpleNamespace(
            confirmed=Mock(return_value=False), cleared=Mock(return_value=False)),
        _begin_waypoint_bypass=Mock(return_value=True), _send_chunk=Mock())
    RouteExecutorNode._tick_checkpoint_wait(node)
    node._send_chunk.assert_not_called()
    node._begin_waypoint_bypass.assert_not_called()
    node._waypoint_occupancy.confirmed.return_value = True
    RouteExecutorNode._tick_checkpoint_wait(node)
    node._begin_waypoint_bypass.assert_called_once()
    node._send_chunk.assert_not_called()
    assert node._checkpoint_wait is None
    node._checkpoint_wait = (1, chunk, key, 13., 9.)
    RouteExecutorNode._tick_checkpoint_wait(node)
    node._send_chunk.assert_not_called()
    assert node._checkpoint_wait is None
    node._checkpoint_wait = (2, chunk, key, 13., 9.)
    node._waypoint_occupancy.confirmed.return_value = False
    node._waypoint_occupancy.cleared.return_value = True
    RouteExecutorNode._tick_checkpoint_wait(node)
    node._send_chunk.assert_called_once()


def test_nearby_handoff_requires_map_after_arrival_before_dispatch():
    key = ("mission", 1, 36)
    chunk = object()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    evidence = WaypointOccupancy()
    evidence.observe(key, point, grid(stamp=9.8), received_at=9.9)
    node = SimpleNamespace(
        _goal_epoch=2, _chunk=chunk, _checkpoint_wait=(2, chunk, key, 13.5, 10.),
        _pending_waypoint_for_occupancy=lambda: (key, point),
        _steady_now=Mock(return_value=10.), _collision_stop=False,
        _waypoint_occupancy=evidence, _begin_waypoint_bypass=Mock(return_value=True),
        _send_chunk=Mock())
    RouteExecutorNode._tick_checkpoint_wait(node)
    node._send_chunk.assert_not_called()
    evidence.observe(key, point, grid(stamp=10.2), received_at=10.3)
    node._steady_now.return_value = 10.4
    RouteExecutorNode._tick_checkpoint_wait(node)
    node._send_chunk.assert_called_once()
    node._begin_waypoint_bypass.assert_not_called()


def test_clear_approach_then_lethal_on_arrival_bypasses_before_nav2():
    key = ("mission", 1, 36)
    chunk = object()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    evidence = WaypointOccupancy()
    node = SimpleNamespace(
        _goal_epoch=2, _chunk=chunk, _checkpoint_wait=(2, chunk, key, 14., 10.),
        _pending_waypoint_for_occupancy=lambda: (key, point),
        _steady_now=Mock(), _collision_stop=False, _waypoint_occupancy=evidence,
        _begin_waypoint_bypass=Mock(return_value=True), _send_chunk=Mock())
    for stamp in (9.9, 10.8, 11.9):
        sample = grid(stamp=stamp) if stamp < 10 else grid((1.35, .1, 254), stamp=stamp)
        evidence.observe(key, point, sample, received_at=stamp + .1)
        node._steady_now.return_value = stamp + .1
        RouteExecutorNode._tick_checkpoint_wait(node)
        node._send_chunk.assert_not_called()
        if stamp < 11:
            node._begin_waypoint_bypass.assert_not_called()
    node._begin_waypoint_bypass.assert_called_once()
    assert node._checkpoint_wait is None


def test_clearance_bypass_requires_independent_current_patrol_retry():
    from salus_navigation.route_executor_node import RoutePhase

    reason = "candidate_invalid:clearance_degraded"
    point = RouteWaypoint(0., 0., 0., 36, map_x=12., map_y=0.)
    retry = SimpleNamespace(attempt=1, reason=reason)
    node = SimpleNamespace(
        _recovery=SimpleNamespace(snapshot=lambda now: retry),
        _candidate_rejection=reason, _candidate_retry_at_ns=1_000_000_000,
        _collision_stop=False, _waypoint_bypass=None,
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE, parent_patrol_id="patrol"),
        _path_health=SimpleNamespace(reason=reason, stamp=SimpleNamespace(sec=2, nanosec=0)),
        _pose_sample_is_fresh=lambda: True, _pose_heading_deg=0.,
        _pose_sample=SimpleNamespace(x=0., y=0.),
        _waypoint_occupancy=WaypointOccupancy(), _chunk=SimpleNamespace(waypoints=[point]),
        _begin_waypoint_bypass=Mock(return_value=True))
    node._pending_waypoint_for_occupancy = lambda **kw: (("m", 0, 36), node._chunk.waypoints[0])
    for obj, field, invalid in (
            (retry, "attempt", 0), (retry, "reason", "TF_STALE"),
            (node, "_collision_stop", True), (node, "_candidate_rejection", ""),
            (node, "_candidate_retry_at_ns", 2_000_000_000),
            (node, "_pose_sample_is_fresh", lambda: False),
            (node._mission, "parent_patrol_id", ""),
            (node._chunk, "waypoints", [replace(point, action_json="{}")]),
            (node._chunk, "waypoints", [replace(point, yaw_explicit=True)]),
            (node._chunk, "waypoints", [replace(point, role="hard")]),
            (node._chunk, "waypoints", [replace(point, map_x=21.)])):
        old = getattr(obj, field)
        setattr(obj, field, invalid)
        assert not RouteExecutorNode._try_transit_bypass(node, 2., node._candidate_rejection)
        setattr(obj, field, old)
    node._begin_waypoint_bypass.assert_not_called()
    assert RouteExecutorNode._try_transit_bypass(node, 2., node._candidate_rejection)
    node._begin_waypoint_bypass.assert_called_once_with(
        reason, transit="WAYPOINT_INSUFFICIENT_CLEARANCE")
    node._path_health.reason = "new_goal_pending_path"
    assert RouteExecutorNode._try_transit_bypass(node, 2., "NO_VALID_PATH")
    node._path_health.reason = "tf_unavailable"
    assert not RouteExecutorNode._try_transit_bypass(node, 2., "NO_VALID_PATH")
    retry.attempt, retry.reason = 0, "NO_VALID_PATH"
    node._path_health.reason = "maneuver:NEEDS_OPERATOR:PLANNER_U_TURN"
    assert RouteExecutorNode._try_transit_bypass(node, 2., node._path_health.reason)
    node._transit_visit = object()
    assert not RouteExecutorNode._try_transit_bypass(node, 2., node._path_health.reason)


def test_transit_bypass_uses_first_pending_checkpoint_in_active_chunk():
    from salus_navigation.route_model import PreparedRoute, RouteChunk, RouteMission, RoutePhase

    # Return past the trailer. WP23 is still in Nav2's request when WP22 blocks.
    previous = RouteWaypoint(0., 0., 0., 23, map_x=51.04, map_y=-3.25)
    target = replace(previous, input_index=22, map_x=79.27, map_y=-5.17)
    successor = replace(previous, input_index=21, map_x=83.9, map_y=-14.45)
    chunk = RouteChunk((previous, target), 0, 1, 0, (0, 0), rolling=True)
    reason = "maneuver:NEEDS_OPERATOR:PLANNER_U_TURN"
    pose = SimpleNamespace(x=63.91, y=-7.48)
    route = PreparedRoute((previous, target, successor), True, 3, 4., 120., 3)
    node = SimpleNamespace(
        _mission=RouteMission(phase=RoutePhase.ACTIVE, mission_id="m",
                              parent_patrol_id="patrol", prepared=route),
        _chunk=chunk, _reached_occurrences={("other", 0, 23), ("m", 1, 23)},
        _recovery=SimpleNamespace(snapshot=lambda now: SimpleNamespace(attempt=0, reason="")),
        _collision_stop=False, _waypoint_bypass=None, _waypoint_occupancy=WaypointOccupancy(),
        _path_health=SimpleNamespace(reason=reason, stamp=SimpleNamespace(sec=90, nanosec=0)),
        _candidate_retry_at_ns=None, _arrival_dispatch_ns=12_417_000_000,
        _pose_sample=pose, _pose_sample_is_fresh=lambda: True, _pose_heading_deg=-20.,
        _begin_waypoint_bypass=Mock(return_value=True))
    node._pending_waypoint_for_occupancy = (
        RouteExecutorNode._pending_waypoint_for_occupancy.__get__(node))
    # Other laps and missions cannot move the pending checkpoint past WP23.
    assert node._pending_waypoint_for_occupancy()[1] is previous
    node._reached_occurrences.add(("m", 0, 23))
    assert node._pending_waypoint_for_occupancy() == (("m", 0, 22), target)
    guide = replace(target, key=False, map_x=72.)
    node._chunk = replace(chunk, waypoints=(previous, guide, target), end=2)
    assert not RouteExecutorNode._try_transit_bypass(node, 90., reason)
    node._begin_waypoint_bypass.assert_not_called()
    node._chunk = chunk
    assert RouteExecutorNode._try_transit_bypass(node, 90., reason)
    node._begin_waypoint_bypass.assert_called_once_with(reason, transit="PLANNER_U_TURN")
    assert node._chunk is chunk
    assert ("m", 0, 22) not in node._reached_occurrences


def test_transit_requires_terminal_geometry_or_persistent_planning_failure():
    from salus_navigation.blocked_waypoint import transit_failure

    clearance = "candidate_invalid:clearance_degraded"
    for first in ("NO_VALID_PATH", clearance):
        for second in ("NO_VALID_PATH", clearance):
            assert transit_failure(second, first, 1)
            assert not transit_failure(second, first, 0)
    for cause in ("PLANNER_U_TURN", "PLANNER_LOOP"):
        assert transit_failure("maneuver:NEEDS_OPERATOR:" + cause, "", 0) == cause
        assert not transit_failure("maneuver:WAITING_REPLAN:" + cause, clearance, 2)
    for reason in ("TF_STALE", "COLLISION_STOP", "candidate_invalid:path_collision",
                   "maneuver:NEEDS_OPERATOR:MANEUVER_GEOMETRY_INVALID", "NAV_ABORTED"):
        assert not transit_failure(reason, clearance, 3)


def test_transit_visit_requires_new_fresh_odometry_and_credits_once():
    from salus_navigation.blocked_waypoint import TransitVisit
    from salus_navigation.route_checkpoint_tracker import PoseSample

    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    visit = TransitVisit(("m", 0, 36), point, ("m", 0, 37), "NO_VALID_PATH", 10., .5)
    assert not visit.observe(PoseSample(0., 0., 10., 10.), 10., 10.)
    assert not visit.observe(PoseSample(0., 0., 11., 11.), 12., 12.)
    assert not visit.observe(PoseSample(2.51, 0., 12., 12.), 12., 12.)
    assert visit.observe(PoseSample(2.18, 0., 13., 13.), 13., 13.).occurrence.input_index == 36
    assert not visit.observe(PoseSample(0., 0., 14., 14.), 14., 14.)


def test_transit_hint_is_only_for_a_clear_soft_checkpoint_and_single_successor():
    from builtin_interfaces.msg import Time

    original = RouteWaypoint(0., 0., 0., 38, map_x=5., map_y=6.)
    target = replace(original, input_index=39, map_x=10.)
    node = SimpleNamespace(
        _transit_hint=Mock(), _steady_now=lambda: 12., _waypoint_occupancy=Mock(),
        _chunk=SimpleNamespace(waypoints=[target]), get_clock=Mock())
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=12)
    job = dict(key=("p", 1, 38), original_point=original, transit="WAYPOINT_INSUFFICIENT_CLEARANCE")
    node._waypoint_occupancy.confirmed.return_value = True
    RouteExecutorNode._publish_transit_hint(node, job)
    node._waypoint_occupancy.confirmed.return_value = False
    RouteExecutorNode._publish_transit_hint(node, dict(job, transit="PLANNER_LOOP"))
    RouteExecutorNode._publish_transit_hint(node, dict(job, original_point=replace(original, role="hard")))
    node._chunk.waypoints = [target, target]
    RouteExecutorNode._publish_transit_hint(node, job)
    node._transit_hint.publish.assert_not_called()
    node._chunk.waypoints = [target]
    RouteExecutorNode._publish_transit_hint(node, job)
    hint = node._transit_hint.publish.call_args.args[0]
    assert hint.header.frame_id == "map" and hint.header.stamp.sec == 12
    assert [(p.pose.position.x, p.pose.position.y) for p in hint.poses] == [(5., 6.), (10., 6.)]


@pytest.mark.parametrize("passed", [False, True])
def test_transit_visit_releases_next_preview_only_after_fresh_physical_pass(passed):
    from nav_msgs.msg import Odometry
    from salus_navigation.blocked_waypoint import TransitVisit
    from salus_navigation.route_executor_node import RouteMission, RoutePhase

    original = RouteWaypoint(0., 0., 0., 38, map_x=0., map_y=0.)
    target = replace(original, input_index=39, map_x=90.)
    visit = TransitVisit(("m", 0, 38), original, ("m", 0, 39), "NO_VALID_PATH", 10., .5)
    reason = "candidate_invalid:clearance_degraded"
    clock = Mock()
    node = SimpleNamespace(
        _lock=Lock(), _steady_now=Mock(), get_clock=lambda: clock,
        _mission=RouteMission(phase=RoutePhase.ACTIVE, mission_id="m", parent_patrol_id="p"),
        _checkpoint_tracker=None, _transit_visit=visit, _reached_occurrences=set(),
        _record_skip=Mock(), _event=Mock(), _waypoint_bypass=None, _collision_stop=False,
        _recovery=Mock(), _path_health=SimpleNamespace(
            reason=reason, stamp=SimpleNamespace(sec=60, nanosec=0)),
        _candidate_retry_at_ns=59_000_000_000, _pose_sample_is_fresh=lambda: True,
        _pending_waypoint_for_occupancy=lambda **kw: (visit.successor, target),
        _chunk=SimpleNamespace(waypoints=[target]), _waypoint_occupancy=WaypointOccupancy(),
        _begin_waypoint_bypass=Mock(return_value=True))
    node._recovery.snapshot.return_value = SimpleNamespace(attempt=1, reason=reason)
    node._record_checkpoint_reached = RouteExecutorNode._record_checkpoint_reached.__get__(node)

    def pose(x, stamp, now):
        message = Odometry()
        message.header.stamp.sec = stamp
        message.pose.pose.position.x = x
        message.pose.pose.orientation.w = 1.
        clock.now.return_value.nanoseconds = now * 10**9
        node._steady_now.return_value = float(now)
        RouteExecutorNode._on_pose(node, message)

    pose(0., 10, 10)  # Not newer than the detour release.
    pose(0., 11, 12)  # Stale.
    pose(2.51, 12, 12)
    assert node._transit_visit is visit
    assert not node._reached_occurrences
    if passed:
        pose(2., 13, 13)
        pose(2., 14, 14)
    pose(72.7, 60, 60)
    node._record_skip.assert_not_called()
    if not passed:
        assert node._transit_visit is visit
        assert not RouteExecutorNode._try_transit_bypass(node, 60., reason)
        node._begin_waypoint_bypass.assert_not_called()
        node._event.assert_not_called()
        return

    assert node._transit_visit is None
    assert node._reached_occurrences == {visit.key}
    assert node._mission.reached == 1
    node._event.assert_called_once()
    assert RouteExecutorNode._try_transit_bypass(node, 60., reason)
    node._begin_waypoint_bypass.assert_called_once_with(
        reason, transit="WAYPOINT_INSUFFICIENT_CLEARANCE")


def test_detour_only_skips_unobserved_visit_at_successor():
    from salus_navigation.route_checkpoint_tracker import CheckpointOccurrence

    for reached in (False, True):
        visit = SimpleNamespace(key=("m", 0, 36), successor=("m", 0, 37), reason="NO_VALID_PATH")
        node = SimpleNamespace(
            _transit_visit=visit, _reached_occurrences={visit.key} if reached else set(),
            _mission=SimpleNamespace(mission_id="m", reached=0, parent_patrol_id="p", chunk_id=1),
            _event=Mock(), _record_skip=Mock())
        target = CheckpointOccurrence(37, 0, 0., 0.)
        assert RouteExecutorNode._record_checkpoint_reached(node, target, "nav2_succeeded")
        assert not RouteExecutorNode._record_checkpoint_reached(node, target, "nav2_succeeded")
        assert node._transit_visit is None
        assert node._record_skip.call_count == int(not reached)


@pytest.mark.parametrize("credit, lateral, cut", [
    (("mission", 0, 50), 0., 2),
    (("mission", 0, 50), 5., 1),
    (("mission", 1, 50), 0., 0),
    (("other", 0, 50), 0., 0),
    (("mission", 1, 0), 0., 0),
])
def test_restore_after_occupancy_clear_respects_loop_progress(credit, lateral, cut):
    from salus_navigation.route_model import RouteChunk

    anchor = RouteWaypoint(0., 0., 0., 50, map_x=0., map_y=0.)
    guide = replace(anchor, key=False, map_x=31.)
    target = replace(anchor, input_index=0, map_x=62.)
    original = RouteChunk((anchor, guide, target), 50, 0, 0, (0, 1))
    job = {"original": (original, 50, 0)}
    node = SimpleNamespace(
        _mission=SimpleNamespace(mission_id="mission", prepared=SimpleNamespace(
            waypoints=(target,) * 50 + (anchor, guide), loop=True)),
        _reached_occurrences={credit}, _pose_sample_is_fresh=lambda: True,
        _pose_sample=SimpleNamespace(x=49., y=lateral),
        get_parameter=lambda name: SimpleNamespace(value=2.),
    )
    RouteExecutorNode._restore_bypass_chunk(node, job)

    assert node._chunk.waypoints == original.waypoints[cut:]
    assert node._chunk.start == node._mission.target_index == (50 + cut) % 52
    assert node._chunk.iteration == node._mission.loop_iteration == int(cut > 0)
    assert node._chunk.checkpoint_occurrences[-1] == (2 - cut, 0, 1)
    assert job["original"][0] is node._chunk
    assert node._reached_occurrences == {credit}


@pytest.mark.parametrize("last, ready", [(254, True), (0, False), (253, False), (255, False)])
def test_single_cell_preview_requires_another_distinct_map(last, ready):
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 0, map_x=0., map_y=0.)
    key = ("mission", 1, 0)
    for stamp in (77.4, 78.045, 78.705, 78.705):
        evidence.observe(key, point, grid((.3, .1, 254), stamp=stamp), received_at=stamp)
        assert not evidence.ready_for_preview(key, now=stamp)
    assert evidence.confirmed(key, now=78.705)
    evidence.observe(key, point, grid((.3, .1, last), stamp=79.296), received_at=79.296)
    assert evidence.ready_for_preview(key, now=79.296) is ready
    assert evidence.cleared(key, now=79.296) is (last == 0)
    assert not evidence.ready_for_preview(key, now=80.4)
    assert not evidence.ready_for_preview(("mission", 2, 0), now=79.296)


def test_multiple_lethal_cells_need_only_normal_confirmation():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 0, map_x=0., map_y=0.)
    for stamp in (10., 11.):
        sample = grid((.3, .1, 254), (.6, .1, 254), stamp=stamp)
        evidence.observe(0, point, sample, received_at=stamp)
        assert evidence.ready_for_preview(0, now=stamp) is (stamp == 11.)


def test_occupied_suffix_preserves_order_and_laps_without_extending_the_window():
    from salus_navigation.blocked_waypoint import bypass_checkpoint
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    pts = tuple(RouteWaypoint(0., 0., 20.*i, i, map_x=float(i), map_y=0.) for i in range(6))
    route = PreparedRoute(pts, True, 6, 4., 20., 5)
    chunk = RouteChunk(pts[3:] + pts[:2], 3, 1, 7, (7, 7, 7, 8, 8))
    args = dict(robot_xy=(3., 0.), horizon_m=20.)
    single = bypass_checkpoint(route, chunk, (1, 4, 7), **args)
    assert single.waypoints == (pts[5],)
    suffix = bypass_checkpoint(route, chunk, (1, 4, 7), retain_suffix=True, **args)
    assert suffix == RouteChunk((pts[5], pts[0], pts[1]), 5, 1, 7, (7, 8, 8))
    assert suffix.checkpoint_occurrences == ((0, 5, 7), (1, 0, 8), (2, 1, 8))
    assert chunk.waypoints == pts[3:] + pts[:2]
    end = bypass_checkpoint(route, chunk, (4, 1, 8), retain_suffix=True, **args)
    assert end.waypoints == (pts[2],)


def test_occupied_suffix_skips_incoming_guides_but_keeps_action_and_horizon():
    from salus_navigation.blocked_waypoint import bypass_checkpoint
    from salus_navigation.route_model import PreparedRoute, RouteChunk

    blocked = RouteWaypoint(0., 0., 0., 1, map_x=1., map_y=0.)
    guide = replace(blocked, key=False, map_x=3.)
    next_point = replace(blocked, input_index=2, map_x=7.)
    action = replace(blocked, input_index=3, map_x=12., action_json="{}", role="hard")
    points = (blocked, guide, next_point, action)
    route = PreparedRoute(points, True, 3, 4., 20., 4)
    chunk = RouteChunk(points, 0, 3, 0, (0, 0, 0))
    def request(horizon):
        return bypass_checkpoint(route, chunk, (0, 1, 0), robot_xy=(0., 0.),
                                 horizon_m=horizon, retain_suffix=True)
    assert request(20.) == RouteChunk((next_point, action), 2, 3, 0, (0, 0))
    assert request(9.).waypoints == (next_point,)
    assert request(6.) is None


def test_transit_rejoin_keeps_only_the_intended_corner_tangent():
    from salus_navigation.route_model import PreparedRoute, RouteChunk, RouteMission

    corner = RouteWaypoint(0., 0., 123.51, 4, map_x=77.75, map_y=1.78)
    after = replace(corner, input_index=5, map_x=58.37, map_y=3.87, yaw_deg=176.37)
    route = PreparedRoute((corner, after), True, 2, 0., 60., 5, auto_yaw_policy="route_tangent")
    node = SimpleNamespace(
        _mission=RouteMission(prepared=route, rejoin_tangent=(1, 0)),
        _pose=SimpleNamespace(x=72.36, y=-8.92), _pose_heading_deg=-13.95,
        _waypoint_bypass=None, _preview_entry=False, _dispatch_chunk=Mock(),
    )
    for lap, expected in ((1, 123.51), (2, -13.95)):
        node._chunk = RouteChunk(route.waypoints, 0, 1, lap)
        RouteExecutorNode._send_chunk(node)
        request = node._dispatch_chunk.call_args.args[0]
        assert list(request.yaws_deg) == [expected, 176.37]


@pytest.mark.parametrize("cost,allowed", [(254, True), (253, False), (255, False), (0, False)])
@pytest.mark.parametrize("health", ["new_goal_pending_path", "far_obstacle_persistent", "clearance_degraded"])
def test_failed_plan_requires_persistent_local_approach_obstruction(monkeypatch, cost, allowed, health):
    from salus_navigation.route_executor_node import RoutePhase

    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    key = ("m", 0, 36)
    node = SimpleNamespace(
        _lock=Lock(), _pending_waypoint_for_occupancy=lambda **kw: (key, point),
        get_clock=Mock(), _reported_occupied_waypoint=None, _nav_failure_code="NO_VALID_PATH",
        _waypoint_occupancy=WaypointOccupancy(), _approach_occupancy=WaypointOccupancy(),
        _observe_lookahead_checkpoint=Mock(), _event=Mock(), _arrival_dispatch_ns=9_000_000_000,
        _candidate_retry_at_ns=None, _collision_stop=False, _waypoint_bypass=None,
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE, parent_patrol_id="patrol"),
        _path_health=SimpleNamespace(reason=health, stamp=SimpleNamespace(sec=10, nanosec=0)),
        _pose_sample_is_fresh=lambda: True, _pose_heading_deg=0., _pose_sample=SimpleNamespace(x=-10., y=0.),
        _recovery=SimpleNamespace(snapshot=lambda now: SimpleNamespace(attempt=0, reason="")),
        _begin_waypoint_bypass=Mock(return_value=True))
    monkeypatch.setattr("salus_navigation.route_executor_node.costmap_view_from_message", lambda msg: msg.view)

    def preview(now):
        return RouteExecutorNode._try_transit_bypass(node, now, "NO_VALID_PATH", blocked_approach=True)

    for stamp in (10., 11., 11.2):
        node._steady_now = lambda: stamp
        node.get_clock.return_value.now.return_value.nanoseconds = int(stamp * 1e9)
        RouteExecutorNode._on_waypoint_costmap(node, SimpleNamespace(
            header=SimpleNamespace(frame_id="map"), view=grid((-1.25, .1, cost), stamp=stamp)))
        assert not node._waypoint_occupancy.confirmed(key, now=stamp)
        if stamp == 10.:
            assert not preview(stamp)
    node._nav_failure_code = ""
    assert not preview(11.2)
    node._nav_failure_code = "NO_VALID_PATH"
    assert preview(11.2) == allowed
    assert not preview(12.3)
    node._arrival_dispatch_ns += 1
    assert not preview(11.3)
    if allowed:
        node._begin_waypoint_bypass.assert_called_once_with(
            "NO_VALID_PATH", transit="PERSISTENT_APPROACH_BLOCKED")


def test_held_approach_needs_fresh_persistent_evidence_after_target_disappears():
    from salus_navigation.blocked_waypoint import held_approach

    point = RouteWaypoint(0., 0., 0., 2, map_x=0., map_y=0.)
    key = ('m', 0, 2)
    evidence = WaypointOccupancy()

    def check(stamp, cost):
        return held_approach(evidence, key, point, (-10., 0.),
                             grid((-1.25, .1, cost), stamp=stamp), stamp)

    assert check(10., 254) == 'wait'
    assert check(10.5, 255) == 'wait'
    assert check(11., 254) == 'wait'
    assert check(11.6, 254) == 'wait'
    assert check(12.1, 254) == 'wait'
    assert check(12.4, 254) == 'blocked'
    assert check(12.7, 0) == 'clear'
    assert check(13., 254) == 'wait'
