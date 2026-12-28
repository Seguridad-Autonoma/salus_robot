"""Inert UART adapter tests. Never open the physical port."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy

import salus_control.controller_server_node as controller
from salus_control.rpy_esp32_comms.telemetry import Telemetry
from salus_control.rpy_esp32_comms.transport import CommsStats


def sample(rx):
    return Telemetry(0x27, 1.25, -3.0, 100, 125, -300, rx)


@pytest.fixture
def wheel(monkeypatch):
    client = Mock()
    client.take_traction.return_value = []
    client.take_steering.return_value = []
    client.sensor_history.return_value = {"fresh": False, "active": None}
    client.next_sensor_event.return_value = None
    client.get_command_state.return_value = {'speed_mps': -1.0}
    client.get_latest_telemetry.return_value = None
    client.get_stats.return_value = CommsStats()
    monkeypatch.setattr(controller, 'create_transport_backend', lambda **kw: client)
    monkeypatch.setattr(controller, 'resolve_serial_port',
                        lambda _: SimpleNamespace(port='/dev/inert', reason='test'))
    rclpy.init(args=['--ros-args', '-p', 'battery_source:=external',
                     '-p', 'enable_wheel_samples:=true'])
    node = controller.ControllerServerNode()
    try:
        node._wheel_pub = Mock()
        node._drive_telemetry_pub = Mock()
        node._telemetry_pub = Mock()
        yield node, client
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_fast_path_does_not_run_general_telemetry_or_command(wheel):
    node, client = wheel
    periods = [timer.timer_period_ns for timer in node.timers]
    assert 50_000_000 in periods and 100_000_000 in periods
    for _ in range(20):
        client.get_latest_telemetry.return_value = sample(controller.time.monotonic())
        node._wheel_tick()
    assert node._wheel_pub.publish.call_count == 20
    node._drive_telemetry_pub.publish.assert_not_called()
    node._telemetry_pub.publish.assert_not_called()
    client.get_stats.assert_not_called()
    client.sensor_history.assert_not_called()
    client.take_steering.assert_not_called()
    client.next_sensor_event.assert_not_called()
    client.apply_command.assert_not_called()
    msg = node._wheel_pub.publish.call_args.args[0]
    assert msg.fresh and msg.speed_valid and msg.steer_valid
    assert msg.reverse_requested and msg.estop and msg.control_source == 'RC'
    assert msg.speed_mps_measured == 1.25 and msg.steer_deg_measured == -3.0
    node._telemetry_tick()
    client.sensor_history.assert_called_once_with()
    client.take_steering.assert_called_once_with()
    assert 'steering_samples' not in json.loads(node._telemetry_pub.publish.call_args.args[0].data)
    client.next_sensor_event.assert_called_once_with()
    node._drive_telemetry_pub.publish.assert_called_once()
    node._telemetry_pub.publish.assert_called_once()
    assert node._wheel_pub.publish.call_count == 20


def test_no_duplicate_motion_and_stale_recovery(wheel):
    node, client = wheel
    node._wheel_tick()
    node._wheel_pub.publish.assert_not_called()
    rx = controller.time.monotonic()
    client.get_latest_telemetry.return_value = sample(rx)
    node._wheel_tick()
    node._wheel_tick()
    client.get_latest_telemetry.return_value = sample(rx - 0.01)
    node._wheel_tick()
    node._wheel_pub.publish.assert_called_once()
    client.get_latest_telemetry.return_value = sample(rx - 1.0)
    node._wheel_tick()
    assert not node._wheel_pub.publish.call_args.args[0].fresh
    client.get_latest_telemetry.return_value = sample(controller.time.monotonic())
    node._wheel_tick()
    assert node._wheel_pub.publish.call_args.args[0].fresh


def test_invalid_rx_clocks_do_not_publish_and_age_is_preserved(wheel, monkeypatch):
    node, client = wheel
    monkeypatch.setattr(controller, 'time', SimpleNamespace(monotonic=lambda: 10.0))
    for invalid in (float('nan'), float('inf'), 11.0):
        client.get_latest_telemetry.return_value = sample(invalid)
        node._wheel_tick()
    node._wheel_pub.publish.assert_not_called()
    before = node.get_clock().now().nanoseconds
    client.get_latest_telemetry.return_value = sample(9.875)
    node._wheel_tick()
    after = node.get_clock().now().nanoseconds
    stamp = node._wheel_pub.publish.call_args.args[0].stamp
    assert before <= stamp.sec * 10**9 + stamp.nanosec + 125_000_000 <= after


def test_gazebo_samples_new_odometry_once_using_sim_clock(monkeypatch):
    from nav_msgs.msg import Odometry
    from rclpy.time import Time

    rclpy.init(args=['--ros-args', '-p', 'transport_backend:=sim_gazebo',
                     '-p', 'serial_port:=/dev/null',
                     '-p', 'enable_wheel_samples:=true', '-p', 'use_sim_time:=true'])
    node = controller.ControllerServerNode()
    try:
        assert node._wheel_pub.topic_name == '/controller/wheel_samples'
        node._wheel_pub = Mock()
        node._drive_telemetry_pub = Mock()
        node._wheel_tick()
        node._wheel_pub.publish.assert_not_called()
        msg = Odometry()
        msg.twist.twist.linear.x = 1.2
        node._client._on_odom(msg)
        clock = Mock()
        clock.now.return_value = Time(seconds=42)
        monkeypatch.setattr(node, 'get_clock', lambda: clock)
        node._wheel_tick()
        node._wheel_tick()
        node._wheel_pub.publish.assert_called_once()
        sample_msg = node._wheel_pub.publish.call_args.args[0]
        assert sample_msg.stamp == Time(seconds=42).to_msg()
        assert sample_msg.fresh and sample_msg.speed_mps_measured == pytest.approx(1.2)
        node._drive_telemetry_pub.publish.assert_not_called()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_steering_observations_only_in_general_telemetry(wheel):
    node, client = wheel
    rows = [{'seq': 1, 'age_us': 5500, 'angle_cdeg': None}]
    client.take_steering.side_effect = [rows, []]
    node._telemetry_tick()
    payload = json.loads(node._telemetry_pub.publish.call_args.args[0].data)
    assert payload['steering_samples'] == rows
    assert payload['telemetry'] is None
    node._telemetry_tick()
    assert 'steering_samples' not in json.loads(node._telemetry_pub.publish.call_args.args[0].data)
    node._wheel_pub.publish.assert_not_called()
    client.apply_command.assert_not_called()
