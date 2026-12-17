"""Leased friction diagnostics over the existing serialized maintenance channel."""
import struct
import sys
import time

MODES = {"simple": 1, "doble": 2, "suave": 3}
STATUS, CONFIGURE, STOP = 13, 14, 15


def decode_state(raw):
    if len(raw) != 8:
        raise ValueError("truncated observer state")
    result, mode, reason, token, version = struct.unpack("<BBBIB", raw)
    if (result or version not in (1, 2, 3, 4) or not token
            or mode > (5 if version == 4 else 4 if version >= 2 else 3) or reason > 4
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
            if seq:
                client.check_autonomous(start=False)
            if clock() - last >= (0.38 if active else 1.8):
                raise RuntimeError("observer renewal late")
            last = clock()
            code = client.active_code() if active else 0
            if code == 255 and not paused:
                pauses += 1
                paused = True
            elif code != 255 and paused:
                resumes += 1
                paused = False
            profile = 5 if patrol else 4 if active else MODES[mode]
            seq = seq % 65535 + 1
            payload = struct.pack("<IHBB", token, seq, profile, code)
            reply = decode_state(client.request(CONFIGURE, payload))
            if patrol and seq == 65535:
                token = (token + 1) & 0xffffffff or 1
            if (reply["token"] != token or reply["mode"] != profile
                    or reply["version"] != initial["version"]):
                raise RuntimeError("unexpected observer acknowledgement")
            client.wait(max(0, min(last + interval, deadline) - clock()))
    finally:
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
