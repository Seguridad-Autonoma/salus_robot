"""Check reception and diagnostics independently of UART and the ROS graph."""

from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from rclpy.logging import LoggingSeverity

from salus_control.control_logic import safe_command
from salus_control.controller_server_node import ControllerServerNode
from salus_interfaces.msg import CmdVelFinal


@pytest.fixture
def controller():
    logger = Mock()
    logger.is_enabled_for.return_value = False
    return SimpleNamespace(
        _remote_stop_active=False, _auto_cmd=safe_command(), _auto_stamp_s=0.,
        _auto_timeout_s=0.7, _last_steer_saturated=False,
        _max_speed_mps=2., _max_reverse_mps=1., _vx_deadband_mps=.01,
        _vx_min_effective_mps=.1, _wheelbase_m=1., _steering_limit_rad=.5,
        _invert_steer_from_cmd_vel=False, _auto_drive_enabled=True,
        _reverse_brake_pct=100, _operational_steering_limit_rad=.4,
        _manual_operational_steering_limit_rad=.45, get_logger=lambda: logger,
    )


def receive(node, speed=1., turn=0., source=CmdVelFinal.SOURCE_AUTO, brake=0):
    msg = CmdVelFinal(source=source, brake_pct=brake)
    msg.twist.linear.x = speed
    msg.twist.angular.z = turn
    ControllerServerNode._on_cmd_vel_final(node, msg)
    return node._auto_cmd


def test_steady_commands_refresh_without_formatting_and_resume_after_gap(controller):
    logger = controller.get_logger()
    with patch('salus_control.controller_server_node.time.monotonic',
               side_effect=[10., 10.1, 11.]):
        receive(controller)
        with patch('salus_control.controller_server_node.math.degrees',
                   side_effect=AssertionError('unexpected formatting')):
            cmd = receive(controller, 1.4, .2)
        assert controller._auto_stamp_s == 10.1
        assert cmd.speed_mps == 1.4 and cmd.steer_pct != 0
        assert logger.info.call_count == 1
        logger.debug.assert_not_called()
        receive(controller, 1.4, .2)
        assert logger.info.call_count == 2


def test_source_brake_stop_reverse_and_saturation_remain_visible(controller):
    logger = controller.get_logger()
    for speed, source, brake in [
        (1., 1, 0), (1., 2, 0), (0., 2, 0), (-.4, 2, 0), (0., 3, 20),
        (0., 3, 100), (0., 3, 0), (1., 1, 0),
    ]:
        for _ in range(2):
            receive(controller, speed, source=source, brake=brake)
    assert logger.info.call_count == 8
    for _ in range(2):
        receive(controller, turn=2.)
    logger.warning.assert_called_once()
    receive(controller)
    logger.info.assert_any_call('Ackermann steer saturation cleared')


def test_debug_can_be_enabled_between_samples_without_losing_command_detail(controller):
    logger = controller.get_logger()
    first = receive(controller, turn=.1)
    detail = logger.info.call_args.args[0]
    logger.is_enabled_for.return_value = True
    assert receive(controller, turn=.1) == first
    logger.is_enabled_for.assert_called_with(LoggingSeverity.DEBUG)
    logger.debug.assert_called_once_with(detail)
    assert detail.startswith('cmd_vel_final rx ')
    assert 'steer_deg=' in detail and 'curvature=' in detail


def test_speed_limit_entry_and_exit_visible_with_same_applied_speed(controller):
    logger = controller.get_logger()
    for requested in (2., 2.1, 2.3, 2.):
        assert receive(controller, requested).speed_mps == 2.
    assert logger.info.call_count == 3
