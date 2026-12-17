"""Exercise a pause within one explicitly armed sensor recovery session."""
import struct
from types import SimpleNamespace as Msg

import pytest

from salus_control import steering_observer as observer
from salus_control.steering_recovery import SensorPause


def drive(valid=True, brake=0, stamp=1, **changes):
    m = Msg(ready=True, fresh=True, drive_enabled=True, estop=False, reverse_requested=False,
            control_source="PI", speed_valid=True, speed_mps_measured=1.3, steer_valid=valid,
            brake_applied_pct=brake, steer_deg_measured=2, stamp=Msg(sec=stamp, nanosec=0))
    vars(m).update(changes)
    return m


def test_isolated_sensor_fault_waits_for_brake_and_distinct_valid_samples():
    guard = SensorPause()
    guard.drive(0, drive(False))
    guard.drive(.1, drive(True, 9))
    for t in (.2, .3, .4):
        guard.drive(t, drive())
    assert guard.paused(.4)
    guard.drive(.5, drive(stamp=2))
    assert guard.paused(.5)
    guard.drive(.6, drive(stamp=3))
    assert not guard.paused(.6)


@pytest.mark.parametrize("field", [
    dict(estop=True), dict(ready=False), dict(fresh=False), dict(control_source="RC"),
    dict(speed_valid=False), dict(drive_enabled=False), dict(reverse_requested=True),
    dict(speed_mps_measured=0),
])
def test_no_recovery_after_loss_of_authority(field):
    guard = SensorPause()
    guard.drive(0, drive(False))
    guard.drive(.1, drive(**field))
    guard.drive(.2, drive())
    with pytest.raises(RuntimeError):
        guard.paused(.2)


def test_no_permanent_hold():
    guard = SensorPause()
    guard.drive(0, drive(False))
    with pytest.raises(RuntimeError):
        guard.paused(2)


def test_one_token_through_arming_pause_and_resume():
    class Client:
        now = 0
        codes = []
        sensor_pause = SensorPause()
        status = struct.pack("<BBBIB", 0, 0, 0, 5, 4)

        def request(self, op, payload=b''):
            if op == 14:
                key, seq, mode, code = struct.unpack("<IHBB", payload)
                assert (key, seq, mode) == (5, len(self.codes)+1, 5)
                self.codes.append(code)
                self.status = struct.pack("<BBBIB", 0, 5, 1, 5, 4)
            if op == 15:
                self.status = struct.pack("<BBBIB", 0, 0, 2, 6, 4)
            return self.status

        def active_code(self):
            return 128

        def check_autonomous(self, *, start):
            if len(self.codes) == 5:
                raise RuntimeError("test end")

        def wait(self, duration):
            self.now += duration
            k = len(self.codes)
            if k == 2:
                self.sensor_pause.drive(self.now, drive(False))
            elif k == 3:
                for i in range(3):
                    self.sensor_pause.drive(self.now-.22+.11*i, drive(stamp=i+1))

    c = Client()
    with pytest.raises(RuntimeError, match="test end"):
        observer.observe(c, "patrulla", None, lambda: c.now)
    assert c.codes == [254, 128, 255, 128, 128]


def test_transient_brake_command_and_goal_change_are_latched():
    guard = SensorPause()
    guard.command(Msg(source=1, brake_pct=1))
    guard.command(Msg(source=1, brake_pct=0, twist=Msg(linear=Msg(x=1.), angular=Msg(z=0.))))
    with pytest.raises(RuntimeError):
        guard.paused(1)
    guard = SensorPause()
    for event in (5, 6):
        guard.navigation(Msg(active_action="NavigateThroughPoses", nav_result_event_id=event,
                             goal_active=True, manual_enabled=False,
                             collision_stop_active=False, failure_code=""))
    with pytest.raises(RuntimeError):
        guard.paused(1)
