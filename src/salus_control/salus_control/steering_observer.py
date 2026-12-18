"""Leased friction diagnostics over the existing serialized maintenance channel."""
import struct
import sys
import time

from .steering_recovery import PatrolRecovery, SensorPause, expired_reply

MODES = {"simple": 1, "doble": 2, "suave": 3}
STATUS, CONFIGURE, STOP = 13, 14, 15


def decode_state(raw):
    if len(raw) != 8:
        raise ValueError("truncated observer state")
    result, mode, reason, token, version = struct.unpack("<BBBIB", raw)
    if (result or version not in (1, 2, 3, 4) or not token
            or mode > (5 if version == 4 else 4 if version >= 2 else 3)
            or reason > (5 if version == 4 else 4)
            or bool(mode) != (reason == 1)):
        raise ValueError(f"unsupported or rejected observer state {raw.hex()}")
    return dict(mode=mode, reason=reason, token=token, version=version)


def state(request):
    return decode_state(request(STATUS))


def stop(request, token=None):
    before = state(request)
    if token is not None and before["token"] != token:
        if before["mode"]:
            raise RuntimeError("observer session changed, refusing to stop another session")
        return before
    ack = decode_state(request(STOP))
    after = state(request)
    if (after != ack or after["mode"] or after["reason"] != 2
            or after["token"] == before["token"]):
        raise RuntimeError("observer stop not confirmed")
    return after


class MotionIneligible(RuntimeError):
    """The paired transmitter withheld the ticket before writing it."""


def _next_segment(client, token, clock):
    guard = client.continuous
    client.wait(.25)
    guard.check(clock())
    if not guard.zero:
        raise RuntimeError("missing normal stop command")
    print("PID original, esperando avance de la misma patrulla", file=sys.stderr, flush=True)
    last_check = float("-inf")
    while True:
        guard.check(clock())
        ready = guard.ready(clock())
        if ready or clock() - last_check >= 2:
            if client.request(11) != client.initial_revision:
                raise RuntimeError("firmware changed during stop")
            status = client.request(0)
            if len(status) != 8 or status[0] or status[7]:
                raise RuntimeError("base profile not confirmed")
            mission = client.patrol_identity()
            current = state(client.request)
            guard.validate(mission, token, current)
            last_check = clock()
            if ready and guard.ready(last_check):
                client.check_autonomous(start=True)
                if client.plan.code(last_check) != 255:
                    break
        client.wait(.1)
    previous = client.recovery.last_recovery
    client.recovery = PatrolRecovery()
    client.recovery.last_recovery = previous
    client.sensor_pause = SensorPause()
    guard.stopping = guard.zero = guard.completed = False
    guard.reset_window()
    return current["token"]


class NotDispatched(RuntimeError):
    """Controller retired this ticket before any UART write."""


def _recover(client, token, clock, *, unsent=False):
    guard = client.recovery
    guard.begin(clock())
    client.wait(1.25)
    client.check_autonomous(start=True)
    guard.verify(clock())
    if client.request(11) != client.initial_revision:
        raise RuntimeError("firmware changed during patrol")
    status = client.request(0)
    if len(status) != 8 or status[0] or status[7]:
        raise RuntimeError("cannot verify base profile")
    successor = (token + 1) & 0xffffffff or 1
    if state(client.request) != dict(mode=0, reason=3, token=successor, version=4):
        raise RuntimeError("expiry no longer confirmed")
    if unsent:
        # No rejection frame. Require two matching independent expiry reads.
        client.wait(0.26)
        if state(client.request) != dict(mode=0, reason=3, token=successor, version=4):
            raise RuntimeError("dispatch expiry changed during verification")
    guard.verify(clock())
    client.check_autonomous(start=True)
    if client.active_code() == 255:
        raise RuntimeError("no valid plan after expiry")
    return successor


class PatrolDisplay:
    """Measure only consecutive confirmed active settings, never arm or pause."""

    def __init__(self):
        self.first = self.last = self.report = None

    def update(self, now):
        if self.first is None:
            self.first = self.report = now
            self.show("ACTIVA", 0)
        elif now - self.report >= 5:
            self.report = now
            self.show("ACTIVA", now - self.first)
        self.last = now

    def end(self):
        if self.first is not None:
            self.show("FIN", self.last - self.first)
            self.first = None

    @staticmethod
    def show(label, duration):
        print(time.strftime("%H:%M:%S %z"), "Compensación", label,
              f"{duration:.2f} s entre confirmaciones", file=sys.stderr, flush=True)


def observe(client, mode, seconds, clock=time.monotonic):
    patrol = mode == "patrulla"
    # Firmware replies at most every 250 ms. Keep one request in flight.
    interval = 0.260 if patrol else 0.280 if mode == "adaptativa" else 0.750
    active = patrol or mode == "adaptativa"
    if patrol and seconds is not None:
        raise ValueError("patrol has no fixed duration")
    if (not active and mode not in MODES) or (not patrol and not 1 <= seconds <= 60):
        raise ValueError("invalid observer mode or duration")
    client.wait(1.2)
    initial = state(client.request)
    if initial["mode"]:
        raise RuntimeError("observer already running")
    if patrol and initial["version"] != 4:
        raise RuntimeError("patrol requires capability v4")
    if active and initial["version"] < 2:
        raise RuntimeError("active compensation requires capability v2")
    if active and getattr(client, "recover_plan", False) and initial["version"] < 3:
        raise RuntimeError("plan recovery requires capability v3")
    recovery = getattr(client, "recovery", None) if patrol else None
    sensor = getattr(client, "sensor_pause", None) if patrol else None
    continuous = getattr(client, "continuous", None) if patrol else None
    display = getattr(client, "display", None) or PatrolDisplay()
    if recovery:
        # One outstanding request. The ESP32 throttles replies, not renewals.
        interval = 0.200
    token = initial["token"]
    start = clock()
    deadline = float("inf") if patrol else start + seconds
    last = start
    seq = 0
    pauses = resumes = 0
    paused = False
    client.check_autonomous(start=True)
    try:
        while not seq or clock() < deadline:
            if continuous:
                continuous.check(clock())
                if continuous.stopping:
                    if (not seq or sensor.since is not None
                            or recovery.start is not None):
                        raise RuntimeError("stop during arming or sensor recovery")
                    display.end()
                    token = _next_segment(client, token, clock)
                    recovery, sensor = client.recovery, client.sensor_pause
                    seq, paused, last = 0, False, clock()
                    continue
            if seq:
                client.check_autonomous(start=False)
            if clock() - last >= (0.38 if active else 1.8):
                # The prior sequence was acknowledged. No new ticket exists,
                # so never transmit its now-stale adjustment or retry an ACK.
                if (not continuous or not recovery or seq < 2 or paused
                        or continuous.braking or recovery.start is not None
                        or (sensor and sensor.since is not None)):
                    raise RuntimeError("observer renewal late")
                display.end()
                print("Late wakeup, checking patrol expiry", file=sys.stderr, flush=True)
                recovery.check(clock())
                if client.patrol_identity() != continuous.mission:
                    raise RuntimeError("patrol changed during late wakeup")
                continuous.check(clock())
                token = _recover(client, token, clock, unsent=True)
                seq = 0
                last = clock()
                continue
            last = clock()
            code = client.active_code() if active else 0
            if sensor is not None:
                holding = sensor.paused(clock())
                if not seq:
                    if holding or code == 255:
                        raise RuntimeError("cannot arm sensor recovery while paused")
                    code = 253 if continuous else 254
                elif holding or (continuous and continuous.braking):
                    code = 255
            if code == 255 and not paused:
                pauses += 1
                paused = True
            elif code != 255 and paused:
                resumes += 1
                paused = False
            profile = 5 if patrol else 4 if active else MODES[mode]
            seq = seq % 65535 + 1
            payload = struct.pack("<IHBB", token, seq, profile, code)
            try:
                raw = client.request(CONFIGURE, payload)
            except MotionIneligible:
                if not continuous or seq == 1:
                    raise
                client.wait(.1)
                if not continuous.zero:
                    raise
                continue
            except NotDispatched:
                if not recovery or seq <= 1 or paused:
                    raise
                print("Patrol renewal unsent, checking expiry", file=sys.stderr, flush=True)
                display.end()
                token = _recover(client, token, clock, unsent=True)
                seq = 0
                last = clock()
                continue
            if (recovery and seq > 1 and not paused
                    and expired_reply(raw, token)):
                display.end()
                token = _recover(client, token, clock)
                seq = 0
                last = clock()
                continue
            if continuous and seq > 1 and raw == struct.pack(
                    "<BBBIB", 1, 0, 5, (token + 1) & 0xffffffff or 1, 4):
                client.wait(.1)
                if continuous.zero:
                    continue
            reply = decode_state(raw)
            if patrol and seq == 65535:
                token = (token + 1) & 0xffffffff or 1
            if (reply["token"] != token or reply["mode"] != profile
                    or reply["version"] != initial["version"]):
                raise RuntimeError("unexpected observer acknowledgement")
            if recovery and sensor and code in (253, 254):
                recovery.enable_command_pause()
            if recovery and recovery.start is not None and seq == 1:
                recovery.confirmed(clock())
                print("Patrol recovery acknowledged", file=sys.stderr, flush=True)
            if patrol:
                if code in (253, 254, 255):
                    display.end()
                else:
                    display.update(clock())
            client.wait(max(0, min(last + interval, deadline) - clock()))
    finally:
        display.end()
        if seq:
            original = sys.exc_info()[1]
            try:
                final = stop(client.request, token)
            except (RuntimeError, ValueError, OSError) as exc:
                cause = f"{original}; " if original else ""
                raise RuntimeError(
                    f"{cause}observer stop unconfirmed, recheck status: {exc}"
                ) from exc
    if (final["reason"] not in (2, 3)
            or (active and final["reason"] == 3 and (patrol or seconds < 60))):
        raise RuntimeError(f"observer interrupted, final state {final}")
    raw = client.request(STATUS, b"\x01")
    expected = bytes([0, 0, final["reason"]])
    if len(raw) != 8 or raw[:3] != expected or state(client.request) != final:
        raise RuntimeError("observer counters no longer match stopped session")
    samples, proposals, last_pwm = struct.unpack_from("<HHb", raw, 3)
    return dict(final=final, profile=mode, samples=samples, proposals=proposals,
                last_proposal=last_pwm, pauses=pauses, resumes=resumes)
