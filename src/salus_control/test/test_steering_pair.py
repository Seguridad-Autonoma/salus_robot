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
