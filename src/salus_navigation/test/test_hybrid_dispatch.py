"""Exercise the installed hybrid with isolated names and intercepted output."""

import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from salus_navigation.hybrid_dispatch import HybridSimServer


def until(condition):
    deadline = time.monotonic() + 4
    while not condition():
        assert time.monotonic() < deadline
        time.sleep(.002)


@pytest.mark.parametrize("settings", [
    ["use_sim_time:=false", "sim_motion_guard:=true"],
    ["use_sim_time:=true", "sim_motion_guard:=false"],
    ["use_sim_time:=true", "sim_motion_guard:=true", "obstacle_detection_required:=false"],
])
def test_reject_unsupported_profile(settings):
    rclpy.init(args=["--ros-args", *(part for value in settings for part in ("-p", value))])
    try:
        with pytest.raises(RuntimeError, match="requires"):
            HybridSimServer()
    finally:
        rclpy.shutdown()


@pytest.fixture
def hybrid():
    rclpy.init(args=[
        "--ros-args", "-p", "use_sim_time:=true", "-p", "sim_motion_guard:=true",
        "-p", "experimental_collision_hold:=true",
        "-r", "/clock:=/hybrid_test/time", "-r", "/odometry/local:=/hybrid_test/odom",
        "-r", "/cmd_vel_safe:=/hybrid_test/safe", "-r", "/cmd_vel_final:=/hybrid_test/unused",
    ])
    server = HybridSimServer()
    outputs = []
    server._final_pub.publish = outputs.append
    source = Node("hybrid_source", use_global_arguments=False)
    try:
        yield server, source, outputs
    finally:
        server.destroy_node()
        assert not any(t.is_alive() for t in server.dispatch.workers)
        assert not server._clock_thread.is_alive()
        source.destroy_node()
        rclpy.shutdown()


def test_watchdog_without_python_pool(hybrid):
    server, source, outputs = hybrid
    clock = source.create_publisher(Clock, "/hybrid_test/time", qos_profile_sensor_data)
    odom = source.create_publisher(Odometry, "/hybrid_test/odom", 1)
    safe = source.create_publisher(Twist, "/hybrid_test/safe", 10)
    server.start_odometry_receiver()
    until(lambda: all(pub.get_subscription_count() == 1 for pub in (clock, odom, safe)))
    stamp = Time(seconds=10).to_msg()
    clock.publish(Clock(clock=stamp))
    until(lambda: server.get_clock().now().nanoseconds == 10**10)
    sample = Odometry()
    sample.header.stamp = stamp
    odom.publish(sample)
    until(lambda: server._latest_odometry() is not None)
    server._arbiter.set_scan_received(server._now_s(), source_age_s=0.)
    command = Twist()
    command.linear.x = 1.6
    safe.publish(command)
    until(lambda: outputs)
    assert outputs[-1].twist.linear.x == 1.6
    # No more velocity or odometry callbacks. Only the steady timer can brake.
    clock.publish(Clock(clock=Time(nanoseconds=10_250_000_001).to_msg()))
    until(lambda: outputs[-1].brake_pct == 100)
    assert outputs[-1].source == outputs[-1].SOURCE_SAFETY
    assert outputs[-1].twist.linear.x == 0
    server.check_workers()


def test_worker_exception_latches_stop(hybrid):
    server, _, outputs = hybrid
    fail = threading.Event()

    class BrokenWorker:
        def next(self):
            fail.wait(2)
            raise RuntimeError("lost watchdog")

    server.dispatch.watch = BrokenWorker()
    server.start_odometry_receiver()
    fail.set()
    until(lambda: outputs)
    with pytest.raises(RuntimeError, match="dispatch failed"):
        server.check_workers()
    with server._lock:
        server._publish(server._arbiter.command(1.6, .1, 0, outputs[0].SOURCE_AUTO))
    assert len(outputs) == 2
    for command in outputs:
        assert command.source == command.SOURCE_SAFETY and command.brake_pct == 100
        assert command.twist.linear.x == command.twist.angular.z == 0
