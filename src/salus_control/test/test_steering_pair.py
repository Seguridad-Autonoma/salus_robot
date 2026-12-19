"""Paired PI trial readback and cleanup without a running ROS graph."""
import struct
from types import SimpleNamespace

import pytest

from salus_control.steering_maintenance_cli import run_trial


@pytest.mark.parametrize("fault", ["none", "wrong", "cancel", "restore", "old"])
@pytest.mark.parametrize("absolute", [False, True])
def test_pair_trial_restores_previous_profile(fault, absolute):
    calls = []
    base = struct.pack("<BHHHB", 0, 600, 650, 0, 0)
    applied = struct.pack("<BHHHB", 0, 660, 600 if fault == "wrong" else 585, 0, 1)

    def request(operation, payload=b""):
        calls.append(operation)
        if operation == 5:
            if 6 not in calls or fault == "old" or (7 in calls and fault != "restore"):
                return base
            return applied
        if operation == 6:
            if absolute:
                assert payload == struct.pack("<BHHB2s", 3, 660, 585, 20, b"PA")
            else:
                assert payload == b"\x02\x0a\x14\xf6PI\0\0"
            if fault == "old":
                return bytes([1]) + bytes(7)
        if operation == 0:
            return bytes(7) + bytes([1])
        if operation == 9:
            return bytes([3]) + bytes(7)
        return bytes(8)

    def check(start=False):
        if not start and fault == "cancel":
            raise RuntimeError("lost autonomy")

    client = SimpleNamespace(request=request, wait=lambda _: None, check_autonomous=check)
    args = SimpleNamespace(operation="probar-par", kp=10, ki=-10, seconds=20, capture=None)
    if absolute:
        args.operation, args.kp, args.ki = "probar-pi", 660, 585
    if fault == "none":
        run_trial(client, args)
    else:
        with pytest.raises(RuntimeError):
            run_trial(client, args)
    assert calls.count(6) == 1 and calls[-2:] == [7, 5] and 8 not in calls


@pytest.mark.parametrize("fault", ["none", "busy", "lost", "wrong", "gap", "short", "occupied"])
def test_pair_pwm(monkeypatch, tmp_path, fault):
    import json
    from salus_control import steering_maintenance_cli as cli

    calls = []
    clock = [0.]
    path = tmp_path / "pair.json"
    if fault == "occupied":
        path.write_text("keep")
    monkeypatch.setattr(cli, "time", SimpleNamespace(
        monotonic=lambda: clock[0], time=lambda: 1000 + clock[0]))
    monkeypatch.setattr(cli.steering_observer, "state", lambda request: {"mode": 0})

    def request(op, payload=b""):
        calls.append(op)
        trial = 6 in calls and 7 not in calls
        if op == 11:
            return b"deb5dc58"
        if op == 0:
            frozen = fault == "busy" or 2 in calls
            return struct.pack("<BBBBHBB", 0, 3 if frozen else 0, 128, 64, 100, 0, trial)
        if op in (5, 10):
            gain = 660 if trial or (op == 10 and fault != "wrong") else 600
            return struct.pack("<BHHHB", 0, gain, gain, 0, trial)
        if op == 1:
            assert payload == b"\0" and trial
        if op == 2:
            assert clock[0] >= 3.3 and trial
        if op == 9 and fault == "lost":
            return bytes([3]) + bytes(7)
        if op == 3:
            assert not trial and 7 in calls
            i = payload[0]
            return struct.pack("<HHHbB", (65500 + i + (fault == "gap" and i == 21)) % 65536,
                               18000, 17900, -21, 3)
        return bytes(8)

    client = SimpleNamespace(request=request, commands=[], final=[],
                             check_autonomous=lambda **k: None,
                             wait=lambda s: clock.__setitem__(0, clock[0] + s))
    args = SimpleNamespace(operation="probar-par", kp=10, ki=10,
                           seconds=3 if fault == "short" else 8, capture=path)
    if fault == "none":
        run_trial(client, args)
        data = json.loads(path.read_text())
        assert len(data["samples"]) == 128 and data["samples"][0]["pwm_percent"] == -21
        assert data["profile_at_trigger"]["temporary"]
        assert data["pair_trial"]["restored"]["kp"] == 6
        assert data["clock_anchor_reply_unix_s"] < 1008
    else:
        with pytest.raises((RuntimeError, ValueError, FileExistsError)):
            run_trial(client, args)
        if fault in ("busy", "short", "occupied"):
            assert 6 not in calls
        if fault == "occupied":
            assert path.read_text() == "keep"
    if 6 in calls:
        assert calls[calls.index(7) + 1] == 5
    assert 8 not in calls and 4 not in calls


def test_detail_wrap_and_legacy_rejection():
    from salus_control.steering_maintenance_cli import add_detail
    samples = [dict(cycle=65535), dict(cycle=0)]

    def request(op, payload):
        assert op == 3 and payload[1:] == b"DT"
        i = payload[0] - 128
        return struct.pack("<HIh", samples[i]["cycle"], [2**32 - 30, 29999][i], -1250)

    add_detail(SimpleNamespace(request=request), samples)
    assert samples[1]["interval_us"] == 30029
    assert samples[0]["requested_pwm_percent"] == -12.5
    with pytest.raises(RuntimeError):
        add_detail(SimpleNamespace(request=lambda *_: bytes(7) + b"\x80"), samples)


@pytest.mark.parametrize("fault", ["none", "moving", "manual", "old", "different", "restore"])
def test_absolute_commit_checks_stop_and_readback(fault):
    from salus_control import steering_maintenance_cli as cli
    from time import monotonic
    calls = []
    restore = fault == "restore"
    args = SimpleNamespace(operation="restaurar-fabrica" if restore else "guardar-pi",
                           kp=888, ki=900)

    def request(op, payload=b""):
        calls.append(op)
        if op == 5:
            tag = 78 if payload == b"NV" and fault != "old" else 0
            kp, ki = (888, 900) if (6 in calls) != restore else (600, 600)
            if fault == "different":
                ki = 600
            return struct.pack("<BHHHB", 0, kp, ki, 0, tag)
        if op == 6:
            assert payload[0] == (5 if restore else 4) and payload[5:] == b"\0PA"
        return bytes(8)

    d = SimpleNamespace(fresh=True, speed_valid=True, drive_enabled=False, estop=True,
                        brake_applied_pct=100, speed_mps_measured=int(fault == "moving"))
    nav = SimpleNamespace(goal_active=False, manual_enabled=fault == "manual")
    client = SimpleNamespace(request=request, wait=lambda _: None, drive=(monotonic(), d),
                             navigation=(monotonic(), nav))
    if fault in ("none", "restore"):
        cli.persist_pi(client, args)
    else:
        with pytest.raises(RuntimeError):
            cli.persist_pi(client, args)
    assert calls.count(6) == int(fault in ("none", "restore", "different"))
    assert 8 not in calls
