"""Paired PI trial readback and cleanup without a running ROS graph."""
import struct
from types import SimpleNamespace

import pytest

from salus_control.steering_maintenance_cli import run_trial


@pytest.mark.parametrize("fault", ["none", "wrong", "cancel", "restore", "old"])
def test_pair_trial_restores_previous_profile(fault):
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
