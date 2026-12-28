"""Offline UART command tests. No serial port or ROS graph."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from salus_control.control_logic import safe_command
from salus_control.controller_server_node import ControllerServerNode
from salus_control.rpy_esp32_comms.protocol import encode_pi_frame
from salus_control.rpy_esp32_comms.telemetry import Telemetry
from salus_control.transport_backends import UartTransportBackend
from salus_interfaces.msg import CmdVelFinal as Cmd


class Bench:
    _on_cmd_vel_final = ControllerServerNode._on_cmd_vel_final
    _control_tick = ControllerServerNode._control_tick
    _path_brake_confirmed = ControllerServerNode._path_brake_confirmed
    _apply_to_controller = ControllerServerNode._apply_to_controller
    _remote_stop_command = staticmethod(ControllerServerNode._remote_stop_command)

    def __init__(self):
        self._client = UartTransportBackend(
            port='/dev/null', baud=115200, tx_hz=50, max_speed_mps=2., max_reverse_mps=1.)
        self._client.get_latest_telemetry = Mock(return_value=None)
        self._remote_stop_active = self._remote_link_motion_hold = False
        self._canonical_consumer = self._path_brake_sent_at = None
        self._command_input_mode = 'legacy_cmd_vel'
        self._path_brake_enabled = self._auto_drive_enabled = True
        self._status_pub = SimpleNamespace(publish=lambda msg: None)
        self.get_logger = Mock()
        self._auto_cmd = safe_command()
        self._auto_timeout_s = .7
        self._auto_stamp_s = 0.
        self._last_steer_saturated = self._invert_steer_from_cmd_vel = False
        self._max_speed_mps, self._max_reverse_mps = 2., 1.
        self._vx_deadband_mps, self._vx_min_effective_mps = .01, .1
        self._wheelbase_m, self._steering_limit_rad = 1., .5
        self._operational_steering_limit_rad = .4
        self._manual_operational_steering_limit_rad = .45
        self._estop_brake_pct = self._reverse_brake_pct = 100
        self._telemetry_stale_timeout_s = .15

    def frame(self):
        return encode_pi_frame(self._client._client._state_snapshot())

    def tick(self):
        self._control_tick()
        return self.frame()

    def receive(self, source=Cmd.SOURCE_PATH_BRAKE, brake=100, speed=0., turn=0.):
        msg = Cmd(source=source, brake_pct=brake)
        msg.twist.linear.x, msg.twist.angular.z = speed, turn
        self._on_cmd_vel_final(msg)

    def auto(self):
        self.receive(Cmd.SOURCE_AUTO, 0, 1.6)


@pytest.fixture
def rig(monkeypatch):
    b = Bench()
    b.now = 100.
    monkeypatch.setattr('time.monotonic', lambda: b.now)
    return b


def test_no_neutral_or_queued_restart(rig):
    rig.receive()
    rig.auto()
    assert rig.tick()[1:6] == bytes([32, 0, 0, 0, 100])
    rig.now += .04
    rig.auto()
    rig._client.get_latest_telemetry.return_value = Telemetry(
        9, 1.4, 0., 100, 140, 0, rig.now)
    assert rig.tick()[5] == 100
    rig.receive(Cmd.SOURCE_SAFETY, 0)
    assert rig.tick()[5] == 100
    rig.auto()
    assert rig.tick()[1:6] == bytes([34, 0, 160, 0, 0])


@pytest.mark.parametrize('flags,age,brake,speed', [
    (9, .25, 100, 1.), (9, .18, 100, 1.), (9, -.01, 100, 1.),
    (1, 0, 100, 1.), (8, 0, 100, 1.), (11, 0, 100, 1.),
    (13, 0, 100, 1.), (73, 0, 100, 1.), (41, 0, 100, 1.),
    (9, 0, 0, 1.), (9, 0, 100, None), (9, 0, 100, float('nan')),
])
def test_invalid_feedback_cannot_start(rig, flags, age, brake, speed):
    rig.receive()
    rig.tick()
    rig.now += .25
    rig._client.get_latest_telemetry.return_value = Telemetry(
        flags, speed, 0., brake, 0, 0, rig.now-age)
    rig.auto()
    assert rig.tick()[1:6] == bytes([32, 0, 0, 0, 100])


@pytest.mark.parametrize('case', [
    'off', 'motion', 'turn', 'partial', 'safety', 'manual', 'remote',
    'link', 'timeout', 'shutdown',
])
def test_hard_stop_wins(rig, case):
    rig._path_brake_enabled = case != 'off'
    rig.receive(brake=99 if case == 'partial' else 100,
                speed=1. if case == 'motion' else 0., turn=.1 if case == 'turn' else 0.)
    rig.tick()
    if case == 'safety':
        rig.receive(Cmd.SOURCE_SAFETY)
    if case == 'manual':
        rig.receive(Cmd.SOURCE_MANUAL)
    rig._remote_stop_active = case == 'remote'
    rig._remote_link_motion_hold = case == 'link'
    if case == 'timeout':
        rig.now += .71
    if case == 'shutdown':
        rig._client._client._set_safe_state(preserve_estop=True)
        result = rig.frame()
    else:
        result = rig.tick()
    assert result[1:6] == bytes([33, 0, 0, 0, 100])


@pytest.mark.parametrize('origin,velocity', [
    (Cmd.SOURCE_MANUAL, 1.0), (Cmd.SOURCE_UNKNOWN, 1.0),
    (Cmd.SOURCE_AUTO, 0.), (Cmd.SOURCE_AUTO, -1.), (Cmd.SOURCE_AUTO, float('inf')),
])
def test_only_fresh_forward_auto_can_recover(rig, origin, velocity):
    rig.receive()
    rig.tick()
    rig.now += .03
    rig._client.get_latest_telemetry.return_value = Telemetry(
        9, 1.4, 0., 100, 140, 0, rig.now)
    rig.receive(origin, 0, velocity)
    assert rig.tick()[1:6] == bytes([32, 0, 0, 0, 100])
