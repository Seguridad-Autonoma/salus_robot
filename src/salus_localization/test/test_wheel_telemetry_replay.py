"""Replay measured steering through the real adapter without sending commands."""
import math
from unittest.mock import Mock

import pytest
import rclpy
from salus_interfaces.msg import DriveTelemetry

from salus_localization.ackermann_odometry import AckermannOdometryNode


@pytest.fixture
def adapter():
    rclpy.init()
    node = AckermannOdometryNode()
    node._odom_pub = Mock()
    node._twist_pub = Mock()
    node._invert_measured_steer_sign = True  # real profile, read during construction
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def replay(node, ms, angle, **flags):
    fields = dict(fresh=True, steer_valid=True, speed_valid=True, speed_mps_measured=1.0)
    fields.update(flags)
    msg = DriveTelemetry(steer_deg_measured=float(angle), **fields)
    msg.stamp.sec = 10 + ms // 1000
    msg.stamp.nanosec = (ms % 1000) * 1_000_000
    node._odom_pub.reset_mock()
    node._on_telemetry(msg)
    assert msg.steer_deg_measured == angle
    if node._odom_pub.publish.called:
        return node._odom_pub.publish.call_args.args[0]
    return None


@pytest.mark.parametrize('angle, reverse, expected', [
    (0, False, 0), (-15, False, 15), (15, False, -15),
    (45, False, -30), (-45, False, 30), (-15, True, -15),
])
def test_real_sensor_degrees_to_yaw_rate(adapter, angle, reverse, expected):
    odom = replay(adapter, 0, angle, reverse_requested=reverse)
    assert odom.twist.twist.angular.z == pytest.approx(math.tan(math.radians(expected)) / 0.94)


def test_invalid_angle_uses_zero_or_rejects_sample(adapter):
    fallback = replay(adapter, 0, 15, steer_valid=False)
    assert fallback.twist.twist.angular.z == 0.0
    assert fallback.twist.twist.linear.x == 1.0
    adapter._require_steer_valid = True
    assert replay(adapter, 50, 15, steer_valid=False) is None
    assert replay(adapter, 100, 15).pose.pose.position.x == 0.0


def test_stale_invalid_and_missing_telemetry_do_not_bridge_pose(adapter):
    replay(adapter, 0, 0)
    start = replay(adapter, 50, 0).pose.pose.position.x
    assert start == pytest.approx(0.05)
    stale = replay(adapter, 100, -20, fresh=False)
    assert stale.twist.twist.linear.x == stale.twist.twist.angular.z == 0.0
    assert replay(adapter, 150, 0).pose.pose.position.x == start
    assert replay(adapter, 200, 0, speed_valid=False) is None
    assert replay(adapter, 250, 0).pose.pose.position.x == start
    assert replay(adapter, 600, 0).pose.pose.position.x == start
    assert replay(adapter, 650, 0).pose.pose.position.x == pytest.approx(start + 0.05)
