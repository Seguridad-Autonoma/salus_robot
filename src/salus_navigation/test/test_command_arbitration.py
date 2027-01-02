import pytest

from geometry_msgs.msg import Twist
from nav2_msgs.msg import CollisionMonitorState
from salus_interfaces.msg import CmdVelFinal
from salus_interfaces.msg import PathHealth

from salus_navigation.nav_command_server import CommandArbiter


def test_explicit_no_detection_profile_does_not_require_scan() -> None:
    arbiter = CommandArbiter(
        manual_timeout_s=0.4,
        monitor_timeout_s=1.0,
        obstacle_detection_required=False,
    )
    command, reason = arbiter.automatic_output(Twist(), 10.0)
    assert command is not None
    assert reason == "auto"


def test_automatic_command_requires_fresh_safety_scan() -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    twist = Twist()
    twist.linear.x = 1.0
    command, reason = arbiter.automatic_output(twist, 10.0)
    assert reason == "scan_stale"
    assert command.brake_pct == 0
    assert command.source == CmdVelFinal.SOURCE_SAFETY


def test_automatic_command_passes_with_a_fresh_safety_scan() -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    arbiter.set_scan_received(5.0, source_age_s=0.0)
    twist = Twist()
    twist.linear.x = 0.75
    command, reason = arbiter.automatic_output(twist, 5.2)
    assert reason == "auto"
    assert command.twist.linear.x == 0.75
    assert command.source == CmdVelFinal.SOURCE_AUTO


def test_stop_state_overrides_automatic_command() -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    state = CollisionMonitorState()
    state.action_type = CollisionMonitorState.STOP
    arbiter.set_scan_received(5.0, source_age_s=0.0)
    arbiter.set_monitor_state(state, 5.0)
    command, reason = arbiter.automatic_output(Twist(), 5.1)
    assert reason == "collision_stop"
    assert command.twist.linear.x == 0.0
    assert command.source == CmdVelFinal.SOURCE_SAFETY


def test_manual_mode_blocks_auto_and_times_out_once() -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    arbiter.set_manual_mode(True)
    manual = CmdVelFinal()
    manual.twist.linear.x = 0.5
    manual.brake_pct = 200
    accepted = arbiter.accept_manual(manual, 1.0)
    assert accepted.brake_pct == 100
    assert accepted.source == CmdVelFinal.SOURCE_MANUAL
    assert arbiter.automatic_output(Twist(), 1.1) == (None, "manual_enabled")
    stop = arbiter.manual_watchdog_output(1.5)
    assert stop is not None
    assert stop.source == CmdVelFinal.SOURCE_SAFETY
    assert stop.brake_pct == 100
    assert arbiter.manual_watchdog_output(1.6) is None


def test_path_health_stop_blocks_only_automatic_commands() -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    health = PathHealth(); health.state = PathHealth.STOP_AND_WAIT; health.reason = "costmap_stale"
    arbiter.set_scan_received(5.0, source_age_s=0.0); arbiter.set_path_health(health)
    command, reason = arbiter.automatic_output(Twist(), 5.1)
    assert reason == "path_health_stop"
    assert command.twist.linear.x == 0.0


@pytest.mark.parametrize("age", [1.1, -0.1, float("nan"), float("inf")])
def test_received_expired_or_invalid_stamp_cannot_renew_safety(age: float) -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    arbiter.set_scan_received(5.0, source_age_s=0.0)
    arbiter.set_scan_received(5.0, source_age_s=age)
    twist = Twist()
    twist.linear.x = 1.0
    command, reason = arbiter.automatic_output(twist, 5.0)
    assert reason == "scan_stale"
    assert command.source == CmdVelFinal.SOURCE_SAFETY
    assert command.twist.linear.x == command.twist.angular.z == 0.0


def test_source_age_preserves_remaining_watchdog_budget() -> None:
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    arbiter.set_scan_received(5.0, source_age_s=0.5)
    assert arbiter.scan_is_fresh(5.5)
    assert not arbiter.scan_is_fresh(5.500001)
    assert not arbiter.scan_is_fresh(4.4)


def test_maneuver_stop_applies_brake_and_manual_still_precedes_it():
    arbiter = CommandArbiter(manual_timeout_s=.4, monitor_timeout_s=1,
                             obstacle_detection_required=False)
    arbiter.set_path_health(PathHealth(state=2, reason='maneuver:WAITING_REPLAN:PLANNER_LOOP'))
    command, reason = arbiter.automatic_output(Twist(), 1)
    assert reason == 'path_health_stop' and command.brake_pct == 100
    arbiter.set_manual_mode(True)
    manual = CmdVelFinal()
    manual.twist.linear.x = .25
    assert arbiter.accept_manual(manual, 1).source == CmdVelFinal.SOURCE_MANUAL
    assert arbiter.automatic_output(Twist(), 1) == (None, 'manual_enabled')


def test_predicted_collision_hold_rejects_recorded_retry_pulse_and_plan_health():
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    arbiter.set_scan_received(10.0, source_age_s=0.0)
    assert arbiter.latch_predicted_collision()
    assert not arbiter.latch_predicted_collision()
    arbiter.set_path_health(PathHealth(state=PathHealth.KEEP_PATH))
    arbiter.set_monitor_state(CollisionMonitorState(action_type=CollisionMonitorState.DO_NOTHING))
    for speed, now in ((0.0, 10.048), (1.2, 10.182), (0.0, 10.279), (1.2, 12.0)):
        twist = Twist()
        twist.linear.x = speed
        command, reason = arbiter.automatic_output(twist, now)
        assert reason == "predicted_collision_latched"
        assert command.twist.linear.x == 0.0
        assert command.brake_pct == 100
        assert command.source == CmdVelFinal.SOURCE_SAFETY


def test_manual_takeover_suspends_hold_without_reauthorizing_autonomy():
    arbiter = CommandArbiter(manual_timeout_s=0.4, monitor_timeout_s=1.0)
    assert arbiter.latch_predicted_collision()
    arbiter.set_manual_mode(True)
    assert arbiter.collision_hold_output() is None
    assert arbiter.accept_manual(CmdVelFinal(), 10.0) is not None
    arbiter.set_manual_mode(False)
    assert arbiter.collision_hold_output().brake_pct == 100


def test_manual_watchdog_zero_only_when_not_braking():
    arbiter = CommandArbiter(manual_timeout_s=.4, monitor_timeout_s=1.)
    arbiter.set_manual_mode(True)
    arbiter.accept_manual(CmdVelFinal(brake_pct=100), 1.)
    arbiter.accept_manual(CmdVelFinal(), 1.1)
    stop = arbiter.manual_watchdog_output(1.6)
    assert stop.source == CmdVelFinal.SOURCE_SAFETY and stop.brake_pct == 0
