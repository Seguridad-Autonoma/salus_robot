from unittest.mock import patch

from salus_control.rpy_esp32_comms.transport import CommsClient


def test_frozen_producer_cannot_refresh_motion_or_release_stop():
    c = CommsClient(port="memory")
    with patch("time.monotonic", return_value=5):
        c.apply_drive_command(drive_enabled=True, estop=False, speed_mps=1.2,
                              steer_pct=10, brake_pct=0)
        assert c._state_snapshot().speed_mps == 1.2
    with patch("time.monotonic", return_value=6):
        assert not c._state_snapshot().drive_enabled
        assert c._state_snapshot().speed_mps == 0
        c.apply_drive_command(drive_enabled=False, estop=True, speed_mps=0,
                              steer_pct=0, brake_pct=100)
    with patch("time.monotonic", return_value=9):
        assert c._state_snapshot().estop
        assert c._state_snapshot().brake_pct == 100


def test_history_replay_timestamps_expiry_reboot_and_bound():
    from salus_control.rpy_esp32_comms.sensor_history import History
    h = History()
    assert h.snapshot(0)["active"] is None
    h.receive((1, 100, 2, 0xffffff9c, 0, 4, 0, 3), 10, 1000)
    assert h.snapshot(10, True)["missing_in_window"] == [1]
    h.receive((1, 600, 1, 0xffffff38, 0, 0, 4, 3), 10.5, 1000.5)
    r = h.snapshot(11, True)
    assert not r["missing_in_window"]
    assert [e["estimated_unix_s"] for e in r["events"]] == [999.7, 999.8]
    assert r["events"][1]["cleared"] == ["hall_invalid_jump"]
    assert h.snapshot(13)["active"] is None
    h.receive((2, 50, 1, 40, 8, 0, 8, 0x25), 14, 1004)
    assert len(h.snapshot(14, True)["events"]) == 3
    assert h.events[-1]["traction_reason"] == "pulses_lost_in_motion"
    assert h.events[-1]["hall_mask"] == 5
    for i in range(2, 1000):
        h.receive((2, i, i, i, 0, 1, 0, 2), 14, 1004)
    assert len(h.snapshot(14, True)["events"]) == 64


def test_service_read_only_on_sim_and_uart():
    import json
    from types import SimpleNamespace
    from std_srvs.srv import Trigger
    from salus_control.controller_server_node import ControllerServerNode

    obj = SimpleNamespace(_client=object())

    def read():
        return ControllerServerNode._get_sensor_history(obj, None, Trigger.Response())

    assert not read().success
    c = obj._client = CommsClient(port="memory")
    with patch("time.monotonic", return_value=3):
        assert not read().success
        c._history.receive((3, 500, 1, 400, 64, 0, 64, 1), 3, 1200)
        assert read().success
        assert json.loads(read().message)["events"][0]["raised"] == ["steering_stale"]
        assert c.next_sensor_event() and not c.next_sensor_event()
        assert read().success
    with patch("time.monotonic", return_value=6):
        assert read().success and json.loads(read().message)["active"] is None
