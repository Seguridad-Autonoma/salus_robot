from types import SimpleNamespace as Msg

import pytest

from salus_control.continuous_patrol import ContinuousPatrol


def nav(active=True, event=1, result=0, **kwargs):
    return Msg(goal_active=active, nav_result_event_id=event, nav_result_status=result,
               active_action="NavigateThroughPoses" if active else "none",
               auto_mode="navigation" if active else "safety_arbitration",
               failure_code="", manual_enabled=kwargs.get("manual", False),
               collision_stop_active=False, cmd_vel_safe_fresh=True)


def cmd(speed, source=1, brake=0):
    return Msg(source=source, brake_pct=brake, twist=Msg(linear=Msg(x=speed), angular=Msg(z=0.)))


def drive(speed=1., brake=0, stop=False):
    return Msg(fresh=True, ready=True, speed_valid=True, steer_valid=True, estop=stop,
               drive_enabled=True, control_source="PI", reverse_requested=False,
               speed_mps_measured=speed, steer_deg_measured=0., brake_applied_pct=brake)


def segment():
    p = ContinuousPatrol("route")
    p.navigation(0, nav())
    p.command(0, cmd(1.))
    p.drive(0, drive())
    p.link(.2, dict(pi_fresh=True, estop_active=False, failsafe_active=False))
    p.navigation(.1, nav(False, 2, 4))
    p.command(.12, cmd(0.))
    p.command(.3, cmd(0., 3))
    p.drive(.32, drive(0., 30))
    return p


def test_successful_waypoint_requires_new_forward_window():
    p = segment()
    assert p.stopping
    for i in range(18):
        t = .5+i*.1
        p.link(t, dict(pi_fresh=True, estop_active=False, failsafe_active=False))
        p.navigation(t, nav(event=2))
        p.drive(t, drive())
        p.command(t, cmd(1.))
        p.plan("accepted", t)
        assert p.ready(t) == (i >= 12)
    p.validate("route", 42, dict(mode=0, reason=5, version=4, token=43))


@pytest.mark.parametrize("bad", ["estop", "manual", "brake", "reverse", "cancel", "gap"])
def test_veto_latches(bad):
    p = segment()
    if bad == "estop":
        p.drive(.4, drive(stop=True))
    elif bad == "manual":
        p.navigation(.4, nav(manual=True))
    elif bad == "cancel":
        p.navigation(.4, nav(False, 2, 5))
    elif bad == "gap":
        p.drive(1., drive())
    else:
        p.command(.4, cmd(-1.) if bad == "reverse" else cmd(0., 3, 100))
    with pytest.raises(RuntimeError):
        p.check(.41)


@pytest.mark.parametrize("reason,token,mission", [(2, 43, "route"), (4, 43, "route"),
                         (3, 43, "route"), (5, 44, "route"), (5, 43, "other")])
def test_no_restart_without_exact_authorization(reason, token, mission):
    with pytest.raises(RuntimeError):
        segment().validate(mission, 42, dict(mode=0, reason=reason, version=4, token=token))


def test_idle_only_between_segments_with_live_link():
    p = segment()
    msg = drive(0.)
    msg.drive_enabled = False
    msg.control_source = "NONE"
    p.drive(.35, msg)
    assert not p.ready(.35)
    p.link(.38, dict(pi_fresh=False, estop_active=False, failsafe_active=False))
    with pytest.raises(RuntimeError):
        p.check(.38)


def loop_state(**changes):
    state = dict(ok=True, error="", active=True, loop=True, paused=False,
                 parent_patrol_id="", status="ACTIVE", mission_id="test",
                 action_active=False, blocked_reason_code="", low_battery_active=False,
                 return_home_requested=False, return_home_active=False)
    return Msg(**{**state, **changes})


def test_loop_identity_is_pinned_and_namespaced():
    from salus_control.continuous_patrol import loop_identity
    assert loop_identity(loop_state(), "test") == "loop:test"


@pytest.mark.parametrize("field,value", [
    ("mission_id", "other"), ("active", False), ("ok", False), ("parent_patrol_id", "p"),
    ("loop", False), ("paused", True), ("action_active", True), ("status", "IDLE"),
    ("error", "fault"), ("blocked_reason_code", "blocked"), ("low_battery_active", True),
    ("return_home_requested", True), ("return_home_active", True),
])
def test_loop_must_be_active_and_unblocked(field, value):
    from salus_control.continuous_patrol import loop_identity
    with pytest.raises(RuntimeError):
        loop_identity(loop_state(**{field: value}), "test")
