"""Exercise the supervised v4 expiry path with synthetic timing and safety events."""
import struct
from types import SimpleNamespace as Msg

import pytest

from salus_control import steering_observer as observer
from salus_control.steering_recovery import PatrolRecovery, expired_reply


def reply(result=1, mode=0, reason=3, token=43, version=4):
    return struct.pack("<BBBIB", result, mode, reason, token, version)


class Patrol:
    initial_revision = b'25a794a4'
    recover_plan = True

    def __init__(self):
        self.now = 0.
        self.recovery = PatrolRecovery()
        self.events = []
        self.raw = reply()
        self.status = reply(0, 0, 0, 42)
        self.rev = self.initial_revision
        self.pause = self.brake = self.manual = self.no_plan = False
        self.temp = 0

    def wait(self, duration):
        for _ in range(20):
            self.now += duration / 20
            guard = self.recovery
            if not guard:
                continue
            guard.drive(self.now, Msg(
                ready=True, fresh=True, steer_valid=True, speed_valid=True, drive_enabled=True,
                estop=False, reverse_requested=False, brake_applied_pct=int(self.brake),
                control_source="PI", steer_deg_measured=2., speed_mps_measured=1.3))
            guard.navigation(self.now, Msg(
                active_action="NavigateThroughPoses", nav_result_event_id=11, goal_active=True,
                auto_mode="navigation", manual_enabled=self.manual, collision_stop_active=False,
                cmd_vel_safe_fresh=True, cmd_vel_safe_age_s=.01, failure_code=""))
            guard.command(self.now, Msg(
                source=1, brake_pct=0, twist=Msg(linear=Msg(x=1.6), angular=Msg(z=.1))))
            guard.plan("duplicate_or_old" if self.no_plan else "accepted", self.now)
            self.brake = self.manual = False

    def active_code(self):
        return 255 if self.pause else 128

    def check_autonomous(self, *, start):
        if len(self.events) >= 5:
            raise AssertionError("unbounded retry")

    def request(self, op, payload=b""):
        if op == 11:
            return self.rev
        if op == 0:
            return bytes(7) + bytes([self.temp])
        if op == 13:
            return self.status
        if op == 15:
            self.status = reply(0, 0, 2, 45)
            return self.status
        token, seq, mode, code = struct.unpack("<IHBB", payload)
        self.events.append((token, seq))
        if seq == 1:
            self.status = reply(0, 5, 1, token)
            return self.status
        self.status = reply(0, 0, 3, token+1)
        return self.raw if token == 42 else reply(token=token+1)


def test_clustered_expiry_stops_after_one_recovery():
    client = Patrol()
    with pytest.raises(RuntimeError, match="repeated patrol expiry"):
        observer.observe(client, "patrulla", None, lambda: client.now)
    assert client.events == [(42, 1), (42, 2), (43, 1), (43, 2)]


@pytest.mark.parametrize("name,value", [
    ("raw", reply(reason=4)), ("raw", reply(reason=2)), ("raw", reply(version=3)),
    ("raw", reply(token=44)), ("raw", b""), ("raw", reply(result=2)),
    ("manual", True), ("brake", True), ("pause", True), ("no_plan", True),
    ("rev", b'bad'), ("temp", 1), ("recovery", None),
])
def test_veto(name, value):
    client = Patrol()
    setattr(client, name, value)
    with pytest.raises((RuntimeError, ValueError)):
        observer.observe(client, "patrulla", None, lambda: client.now)
    assert client.events == [(42, 1), (42, 2)]


def test_no_recovery_on_stream_gap_or_changed_token():
    client = Patrol()
    client.wait(.2)
    client.now += .25
    client.wait(.1)
    with pytest.raises(RuntimeError):
        client.recovery.begin(client.now)
    assert expired_reply(reply(token=1), 0xffffffff)
    assert not expired_reply(reply(token=0), 0xffffffff)


def test_spaced_expiries_require_new_plans_each_time():
    client = Patrol()
    g = client.recovery
    client.wait(.2)
    for _ in range(3):
        g.begin(client.now)
        assert g.plans == 0
        client.wait(1.3)
        g.verify(client.now)
        g.confirmed(client.now)
        for _ in range(61):
            client.wait(1.0)


def test_stop_during_handshake_vetoes_restart():
    client = Patrol()
    original = client.request

    def request(op, data=b""):
        if op == 11:
            client.status = reply(0, 0, 2, 44)
        return original(op, data)

    client.request = request
    with pytest.raises(RuntimeError, match="no longer confirmed"):
        observer.observe(client, "patrulla", None, lambda: client.now)
    assert client.events == [(42, 1), (42, 2)]


@pytest.mark.parametrize("fault", [
    "unsent", "timeout", "wrong_token", "brake", "paused", "initial",
])
def test_dispatch_recovery(fault):
    client = Patrol()
    request = client.request

    def dispatch(op, payload=b""):
        result = request(op, payload)
        if op == 14 and len(client.events) == (1 if fault == "initial" else 2):
            if fault == "timeout":
                raise RuntimeError("no acknowledgement before timeout")
            if fault == "wrong_token":
                client.status = reply(0, 0, 3, 44)
            client.brake = fault == "brake"
            raise observer.NotDispatched("dispatch deadline")
        return result

    client.pause = fault == "paused"
    client.request = dispatch
    with pytest.raises(RuntimeError):
        observer.observe(client, "patrulla", None, lambda: client.now)
    assert ((43, 1) in client.events) == (fault == "unsent")


def test_recorded_jitter_requires_fresh_command_without_permanent_veto():
    client = Patrol()
    client.wait(.2)
    guard = client.recovery
    client.now += .20034
    with pytest.raises(RuntimeError, match="continuity"):
        guard.check(client.now)
    client.wait(.01)
    guard.begin(client.now)
    client.wait(1.25)
    guard.verify(client.now)


def test_ack_pacing_and_visible_intervals(capsys):
    client = Patrol()
    original = client.request
    sent = []

    def request(op, data=b""):
        if op != 14:
            return original(op, data)
        sent.append(client.now)
        if len(sent) == 5:
            raise RuntimeError("test complete")
        client.wait(.27 if len(sent) == 2 else .09)
        return reply(0, 5, 1, 42)

    client.request = request
    with pytest.raises(RuntimeError, match="test complete"):
        observer.observe(client, "patrulla", None, lambda: client.now)
    assert [b-a for a, b in zip(sent, sent[1:])] == pytest.approx([.2, .27, .2, .2])
    log = capsys.readouterr().err
    assert "ACTIVA" in log and "FIN" in log and "0.67 s" in log


def test_recorded_command_gap_pauses_until_new_evidence():
    client = Patrol()
    client.wait(.2)
    g = client.recovery
    g.enable_command_pause()
    last = client.now
    assert g.command_paused(last + .248)
    g.record("command", last + .370, True)
    g.record("command", last + .380, True)
    assert g.command_paused(last + .39)
    g.record("drive", last + .39, True)
    g.record("nav", last + .42, True)
    g.record("command", last + .49, True)
    assert g.command_paused(last + .50)
    g.plan("accepted", last + .495)
    assert not g.command_paused(last + .51)
    g.check(last + .51)


@pytest.mark.parametrize("stream", ["command", "drive", "nav"])
def test_gap_does_not_hide_veto(stream):
    client = Patrol()
    client.wait(.2)
    g = client.recovery
    g.enable_command_pause()
    assert g.command_paused(.43)
    g.record(stream, .44, False)
    with pytest.raises(RuntimeError):
        g.command_paused(.45)


def test_command_silence_cannot_extend_session():
    client = Patrol()
    client.wait(.2)
    g = client.recovery
    g.enable_command_pause()
    with pytest.raises(RuntimeError):
        g.command_paused(.601)
    g.record("command", .62, True)
    with pytest.raises(RuntimeError):
        g.command_paused(.63)


def test_repeated_gaps_do_not_restart_timer():
    client = Patrol()
    client.wait(.2)
    g = client.recovery
    g.enable_command_pause()
    for t in (.45, .7, .95, 1.2, 1.45):
        g.record("command", t, True)
        assert g.command_paused(t)
    with pytest.raises(RuntimeError, match="timed out"):
        g.command_paused(1.61)


def test_brake_during_gap_stays_terminal_after_forward_resumes():
    client = Patrol()
    client.wait(.2)
    g = client.recovery
    g.enable_command_pause()
    client.now += .24
    client.brake = True
    client.wait(.15)
    with pytest.raises(RuntimeError):
        g.command_paused(client.now)


def test_command_pause_reaches_real_client_and_resumes(monkeypatch):
    from salus_control import steering_maintenance_cli as cli
    client = Patrol()
    client.wait(.2)
    g = client.recovery
    g.enable_command_pause()
    reader = Msg(final=[(0, 1.6, .03, 0, 1)], recovery=g, plan=Msg(code=lambda t: 128))
    monkeypatch.setattr(cli, "time", Msg(monotonic=lambda: client.now))
    client.now += .248
    assert cli.Observer.active_code(reader) == 255
    client.now += .11
    client.wait(.18)
    g.plan("accepted", client.now)
    assert cli.Observer.active_code(reader) == 128


@pytest.mark.parametrize("fault", ["isolated", "mission", "stale", "token", "manual", "paused"])
def test_continuous_late_wakeup_requires_positive_expiry_and_same_mission(fault):
    client = Patrol()
    client.continuous = Msg(stopping=False, braking=False, mission="A", check=lambda now: None)
    client.patrol_identity = lambda: "B" if fault == "mission" else "A"
    request = client.request
    wait = client.wait
    reads = []

    def acknowledged(op, payload=b""):
        if op == 13 and len(client.events) == 2:
            reads.append(client.now)
        result = request(op, payload)
        if op == 14 and len(client.events) == 2:
            return reply(0, 5, 1, 42)
        return result

    def late(seconds):
        if len(client.events) == 2 and client.recovery.start is None and seconds <= .2 + 1e-8:
            client.status = reply(0, 0, 3, 44 if fault == "token" else 43)
            client.manual = fault == "manual"
            if fault == "stale":
                client.now += .41
                return
            wait(.41)
            return
        wait(seconds)

    client.request = acknowledged
    client.wait = late
    client.pause = fault == "paused"
    with pytest.raises(RuntimeError):
        observer.observe(client, "patrulla", None, lambda: client.now)
    assert ((43, 1) in client.events) == (fault == "isolated")
    if fault == "isolated":
        assert len(reads) >= 2 and reads[1] - reads[0] >= .25
