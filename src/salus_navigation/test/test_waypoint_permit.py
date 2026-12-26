"""Exercise both ends of the held waypoint transition without ROS transport."""
from threading import RLock
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from salus_navigation.nav_command_server import NavCommandServer
from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import RoutePhase


def setup_transition():
    route = object.__new__(RouteExecutorNode)
    server = object.__new__(NavCommandServer)
    server._early_restart_timer = Mock()
    server._cancelled_epoch = None
    server._brake_until = 0.0
    stamp = Time(sec=12)
    for node in (route, server):
        node._lock = RLock()
        node.get_clock = lambda: Obj(now=lambda: Obj(
            nanoseconds=12_000_000_000, to_msg=lambda: stamp))
    route._steady_now = server._now_s = lambda: 10.
    route._mission = Obj(phase=RoutePhase.ACTIVE, mission_id="p", parent_patrol_id="")
    route._chunk = Obj(waypoints=[Obj(input_index=23, yaw_deg=-4.37)])
    route._waypoint_bypass = dict(
        early=True, hold_id="early-1", key=("p", 0, 22), replacement=route._chunk,
        stage="validating", deadline=15., started_at=9., dispatched_ns=11_000_000_000)
    route._goal_request_pending = False
    route._preference_dispatch = None
    route._route_progress_pose_max_age_s = .5
    route._pose_sample = Obj(x=1., y=2., source_stamp_s=11.9, received_steady_s=9.9)
    route._pose_heading_deg = 0.
    route._path_inputs = ("inputs_fresh", 9.9)
    route._guide_map = (Obj(stamp_s=11.9), 9.9)
    route._waypoint_occupancy = Obj(confirmed=lambda *a, **kw: True)
    route._permit_pub = Obj(publish=server._on_waypoint_permit)
    route._fail_waypoint_bypass = Mock()
    route._event = Mock()
    route._path_health = None
    server._waypoint_hold_id = "early-1"
    server._hold_goal_epoch = server._goal_epoch = 3
    server._waypoint_permit = None
    server._restart_wait = Mock(return_value=False)
    server._restart_permission = (0., 9.96, 3, 12_200_000_000)
    server._odom_lock = RLock()
    server._restart_odometry = Odometry()
    server._restart_odometry.header.stamp = stamp
    server._collision_event = Obj(stamp=Time(sec=11))
    server._restart_scan_stamp_ns = 11_900_000_000
    server._goal_active_locked = lambda: True
    server._goal_cancel_requested = False
    from salus_interfaces.msg import PathHealth
    server._arbiter = Obj(predicted_collision_latched=True, manual_enabled=False,
                          scan_is_fresh=lambda _: True, monitor_action=-1,
                          path_health_state=PathHealth.KEEP_PATH, command=Mock())
    server._publish = Mock()
    cmd = Twist()
    cmd.linear.x = 1.2
    return route, server, cmd


@pytest.mark.parametrize("fault", ["pose", "map", "unknown", "tf", "mission", "target"])
def test_invalid_evidence_blocks_publish_and_late_credit(fault):
    route, server, cmd = setup_transition()
    route._publish_bypass_permit()
    if fault == "pose":
        route._pose_sample = None
    elif fault == "map":
        route._guide_map[0].stamp_s = 11.
    elif fault == "unknown":
        route._waypoint_occupancy.confirmed = lambda *a, **kw: False
    elif fault == "tf":
        route._path_inputs = ("tf_unavailable", 10.)
    elif fault == "mission":
        route._mission.mission_id = "new"
    else:
        route._chunk = None
    route._publish_bypass_permit()
    assert not server._try_restart_locked(cmd, 10.)
    server._publish.assert_not_called()
    assert server._arbiter.predicted_collision_latched
    route._on_bypass_event(Obj(
        component="nav_command_server", code="COLLISION_HOLD_RELEASED",
        stamp=Time(sec=12), details=[Obj(key="waypoint_hold_id", value="early-1")]))
    route._event.assert_not_called()


def test_no_cross_goal_reuse_and_expiration_on_both_clocks():
    route, server, cmd = setup_transition()
    assert not server._try_restart_locked(cmd, 10.)
    route._publish_bypass_permit()
    assert server._permit_block(12_100_000_000, 10.01)
    assert server._permit_block(12_001_000_000, 10.11)
    server._goal_epoch += 1
    assert server._permit_block(12_001_000_000, 10.01)
    server._goal_epoch -= 1
    server._waypoint_hold_id = "early-2"
    assert not server._try_restart_locked(cmd, 10.)
    server._publish.assert_not_called()


def test_valid_release_is_one_shot_and_expires_with_input():
    route, server, cmd = setup_transition()
    route._guide_map[0].stamp_s = 11.02
    route._publish_bypass_permit()
    assert server._permit_block(12_021_000_000, 10.01)
    assert server._try_restart_locked(cmd, 10.)
    assert not server._try_restart_locked(cmd, 10.)
    server._publish.assert_called_once()


@pytest.mark.parametrize("delay,angular,allowed", [
    (.01, 0., True), (.051, 0., False), (.01, .01, False), (-.01, 0., False),
])
def test_async_arc_validation_cannot_reuse_old_or_changed_command(delay, angular, allowed):
    route, server, cmd = setup_transition()
    route._publish_bypass_permit()
    server._restart_pending = None
    server._arbiter.path_health_reason = "path_healthy"
    server._last_safe = cmd
    cmd.angular.z = angular
    server._last_safe_stamp_s = 10. - delay
    server._event = Mock()
    server._check_early_restart()
    server._check_early_restart()
    assert server._publish.call_count == int(allowed)
    assert server._event.call_count == int(allowed)
    assert server._arbiter.predicted_collision_latched != allowed


def test_loss_of_pose_during_preference_wait_is_not_an_ack_timeout():
    route, server, cmd = setup_transition()
    route._goal_epoch = 3
    route._preference_dispatch = (3, route._chunk, 9., object(), False)
    route._pose_sample = None
    route._tick_preference_dispatch()
    route._fail_waypoint_bypass.assert_called_once_with("WAYPOINT_BYPASS_STALE_INPUTS")
    assert route._preference_dispatch is None


def test_ack_retry_only_after_new_map_and_never_bypasses_ack():
    route, _, _ = setup_transition()
    route._goal_epoch = 3
    route._preference_dispatch = (3, route._chunk, 8., object(), False)
    route._guide_map = (Obj(stamp_s=9.), 7.)
    route._publish_preference_path = Mock()
    route._send_confirmed_chunk = Mock()
    route._pause = Mock()
    route._waypoint_occupancy.cleared = lambda *a, **kw: False
    route._tick_preference_dispatch()
    assert route._waypoint_bypass["await_map"]
    route._tick_preference_dispatch()
    route._publish_preference_path.assert_not_called()
    route._guide_map = (Obj(stamp_s=11.9), 9.95)
    route._tick_preference_dispatch()
    route._publish_preference_path.assert_called_once()
    route._send_confirmed_chunk.assert_not_called()
    route._steady_now = lambda: 11.6
    route._pose_sample.received_steady_s = 11.5
    route._path_inputs = ("inputs_fresh", 11.5)
    route._tick_preference_dispatch()
    route._pause.assert_called_once_with("ROUTE_PREFERENCE_ACK_TIMEOUT")
    route._send_confirmed_chunk.assert_not_called()


def test_revocation_overrides_unexpired_permission():
    route, server, cmd = setup_transition()
    route._publish_bypass_permit()
    route._revoke_bypass_permit()
    assert not server._try_restart_locked(cmd, 10.)
    server._publish.assert_not_called()


def test_localization_pause_prevents_consuming_restart_permission():
    route, server, cmd = setup_transition()
    route._publish_bypass_permit()
    server._localization_paused = True
    assert not server._try_restart_locked(cmd, 10.)
    assert server._arbiter.predicted_collision_latched
    server._publish.assert_not_called()


def test_release_stops_renewal_and_queued_callback_cannot_publish():
    route, _, _ = setup_transition()
    route._permit_timer = Mock(is_canceled=Mock(return_value=False))
    route._permit_pub = Mock()
    event = Obj(component="nav_command_server", code="COLLISION_HOLD_RELEASED",
                stamp=Time(sec=12), details=[Obj(key="waypoint_hold_id", value="old")])
    route._on_bypass_event(event)
    route._permit_timer.cancel.assert_not_called()
    event.details[0].value = "early-1"
    route._on_bypass_event(event)
    route._permit_timer.cancel.assert_called_once_with()
    assert route._waypoint_bypass is None
    route._publish_bypass_permit()
    route._permit_pub.publish.assert_not_called()


def test_real_permit_timer_starts_idle_and_can_rearm_after_revocation():
    import rclpy
    from rclpy.clock import ClockType

    rclpy.init(args=["--ros-args", "-p", "experimental_waypoint_occupancy_evidence:=true",
                      "-p", "early_occupied_bypass:=true"])
    node = None
    try:
        node = RouteExecutorNode()
        timer = node._permit_timer
        assert timer.clock.clock_type == ClockType.STEADY_TIME
        assert timer.timer_period_ns == 25_000_000
        assert timer.is_canceled()
        node._permit_pub = Mock()
        for hold in ("early-1", "early-2"):
            node._waypoint_bypass = {"early": True}
            timer.reset()
            assert not timer.is_canceled()
            node._publish_bypass_permit()
            node._permit_pub.publish.assert_not_called()
            node._waypoint_bypass["hold_id"] = hold
            node._revoke_bypass_permit()
            assert timer.is_canceled()
            revoked = node._permit_pub.publish.call_args.args[0]
            assert revoked.hold_id == hold and revoked.reason == "revoked"
            assert revoked.valid_until == revoked.stamp
            node._permit_pub.reset_mock()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("fault", [
    "cancel", "manual", "changed", "terminal", "replaced", "pause", "revoked",
])
def test_late_clearance_cannot_release_invalid_hold(fault):
    route, server, cmd = setup_transition()
    route._publish_bypass_permit()
    server._last_safe, server._last_safe_stamp_s = cmd, 9.99
    server._arbiter.path_health_reason = "path_healthy"
    server._event = Mock()
    server._restart_permission = None
    future = Mock()
    future.done.return_value = True
    future.cancelled.return_value = False
    future.exception.return_value = None
    future.result.return_value = Obj(clear=True, valid_until=Time(sec=13))
    server._restart_pending = (future, 9.96)
    server._restart_plan_sequence = 5
    preview = Obj(curvature=0., plan_sequence=5)
    server._restart_request = (preview, server._collision_event, 3)
    if fault == "cancel":
        server._block_cancelled_goal_locked()
        server._goal_cancel_requested = True
    elif fault == "manual":
        server._arbiter.manual_enabled = True
    elif fault == "changed":
        server._goal_epoch += 1
    elif fault == "terminal":
        server._goal_active_locked = lambda: False
    elif fault == "replaced":
        server._waypoint_hold_id = "ordinary"
    elif fault == "pause":
        server._localization_paused = True
    else:
        route._revoke_bypass_permit()
    server._check_early_restart()
    if fault not in ("pause", "revoked"):
        server._early_restart_timer.cancel.assert_called_once_with()
    server._publish.assert_not_called()
    server._event.assert_not_called()
    assert server._arbiter.predicted_collision_latched


def test_steady_timer_only_arms_for_eligible_request_and_rearms_after_release():
    import rclpy
    from rclpy.clock import ClockType
    from salus_interfaces.msg import ControllerPathEvent

    rclpy.init(args=["--ros-args", "-p", "experimental_collision_hold:=true",
                      "-p", "experimental_collision_restart:=true"])
    node = None
    try:
        node = NavCommandServer()
        timer = node._early_restart_timer
        assert timer.clock.clock_type == ClockType.STEADY_TIME
        assert timer.timer_period_ns == 10_000_000 and timer.is_canceled()
        _, server, _ = setup_transition()
        server._early_restart_timer = timer
        server._restart_client = Mock()
        server._restart_pending = None
        server._restart_plan_sequence = 5
        server._collision_event.plan_sequence = 4
        preview = ControllerPathEvent(stamp=Time(sec=12), plan_sequence=5)
        preview.path_header.stamp = Time(sec=12)
        server._waypoint_hold_id = "ordinary"
        server._request_restart_validation_locked(preview)
        assert timer.is_canceled()
        server._event = Mock()
        for hold in ("early-1", "early-2"):
            server._waypoint_hold_id = hold
            server._restart_pending = None
            server._restart_client.service_is_ready.return_value = False
            server._request_restart_validation_locked(preview)
            assert timer.is_canceled()
            server._restart_client.service_is_ready.return_value = True
            server._request_restart_validation_locked(preview)
            assert not timer.is_canceled()
            server._report_restart_locked()
            server._check_early_restart()
            assert timer.is_canceled()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def cleared_successor():
    from geometry_msgs.msg import PoseStamped
    from salus_interfaces.msg import PathHealth, WaypointArrival
    from salus_navigation.route_model import RouteChunk, RouteWaypoint

    route, server, cmd = setup_transition()
    route._mission.parent_patrol_id = "patrol"
    original = RouteWaypoint(0., 0., 0., 22, map_x=2., map_y=1.)
    successor = RouteWaypoint(0., 0., 0., 23, map_x=9., map_y=1.)
    route._chunk = RouteChunk((successor,), 23, 23, 0, (0,))
    job = route._waypoint_bypass
    job.update(original_point=original, replacement=route._chunk)
    route._pending_waypoint_for_occupancy = lambda: (job["key"], original)
    route._waypoint_occupancy = Obj(confirmed=lambda *a, **kw: False,
                                    cleared=lambda *a, **kw: True)
    route._arrival_dispatch_ns = 11_100_000_000
    route._arrival_plan_ns = None
    route._goal_epoch = job["dispatch_epoch"] = 7
    route._cancel_goal = Mock()
    route.get_parameter = lambda name: Obj(value=2.)
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.header.stamp = Time(sec=11, nanosec=500_000_000)
    goal.pose.position.x, goal.pose.position.y = 9., 1.
    route._on_bypass_terminal(goal)
    adopted = WaypointArrival(kind=WaypointArrival.PLAN_ADOPTED, plan_stamp=goal.header.stamp)
    adopted.header.frame_id = "map"
    route._on_arrival_evidence(adopted)
    route._path_health = PathHealth(state=PathHealth.KEEP_PATH, reason="path_healthy",
                                    checked_samples=30, stamp=Time(sec=11, nanosec=900_000_000))
    return route, server, cmd


def test_keep_adopted_successor_when_transit_checkpoint_clears():
    route, server, cmd = cleared_successor()
    route._tick_waypoint_bypass()
    route._cancel_goal.call_async.assert_not_called()
    route._publish_bypass_permit()
    assert server._try_restart_locked(cmd, 10.)
    route._on_bypass_event(Obj(
        component="nav_command_server", code="COLLISION_HOLD_RELEASED",
        stamp=Time(sec=12), details=[Obj(key="waypoint_hold_id", value="early-1")]))
    assert route._waypoint_bypass is None
    assert route._transit_visit.key == ("p", 0, 22)
    assert route._transit_visit.successor == ("p", 0, 23)


@pytest.mark.parametrize("fault", [
    "no_plan", "wrong_plan", "old_health", "replan", "empty", "action", "epoch",
    "wrong_terminal", "late_invalid", "unknown",
])
def test_cleared_checkpoint_never_authorizes_invalid_successor(fault):
    from dataclasses import replace
    route, server, cmd = cleared_successor()
    job = route._waypoint_bypass
    if fault == "no_plan":
        route._arrival_plan_ns = None
    elif fault == "wrong_plan":
        route._arrival_plan_ns += 1
    elif fault == "old_health":
        route._path_health.stamp = Time(sec=11)
    elif fault == "replan":
        route._path_health.state = 1
    elif fault == "empty":
        route._path_health.checked_samples = 0
    elif fault == "action":
        job["original_point"] = replace(job["original_point"], action_json="{}")
    elif fault == "epoch":
        route._goal_epoch += 1
    elif fault == "wrong_terminal":
        route._chunk = job["replacement"] = replace(
            route._chunk, waypoints=(replace(route._chunk.waypoints[0], map_x=8.),))
    elif fault == "unknown":
        route._waypoint_occupancy.cleared = lambda *a, **kw: False
    else:
        route._tick_waypoint_bypass()
        route._path_health.state = 2
    route._publish_bypass_permit()
    assert not server._try_restart_locked(cmd, 10.)
    server._publish.assert_not_called()
    route._tick_waypoint_bypass()
    if fault != "unknown":
        route._cancel_goal.call_async.assert_called_once()


def test_retained_successor_permit_expires_with_health_before_normal_budget():
    route, server, cmd = cleared_successor()
    route._path_health.stamp = Time(sec=11, nanosec=510_000_000)
    route._publish_bypass_permit()
    assert not server._permit_block(12_009_000_000, 10.009)
    assert server._permit_block(12_010_000_000, 10.010)


def test_retention_is_rechecked_after_clearance_and_before_handoff():
    route, server, cmd = cleared_successor()
    route._tick_waypoint_bypass()
    route._path_health.state = 2
    route._on_bypass_event(Obj(
        component="nav_command_server", code="COLLISION_HOLD_RELEASED",
        stamp=Time(sec=12), details=[Obj(key="waypoint_hold_id", value="early-1")]))
    route._fail_waypoint_bypass.assert_called_once_with("WAYPOINT_BYPASS_INVALID_AT_HANDOFF")


def test_slow_zone_never_authorizes_breakaway_below_minimum():
    route, server, cmd = setup_transition()
    route._publish_bypass_permit()
    cmd.linear.x = 1.333 * .75  # Ancho60: left wall in the monitor's slowdown zone.
    assert not server._try_restart_locked(cmd, 10.)
    server._restart_wait.assert_called_once_with("restart_below_minimum")
    server._publish.assert_not_called()
    assert server._arbiter.predicted_collision_latched

    # A later safe command still requires a valid permit for this goal.
    cmd.linear.x = 1.2
    server._goal_epoch += 1
    assert not server._try_restart_locked(cmd, 10.)
    server._publish.assert_not_called()
