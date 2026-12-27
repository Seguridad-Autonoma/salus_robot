"""Exercise the installed hybrid with isolated names and intercepted output."""

import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from salus_navigation.hybrid_dispatch import HybridRealServer, HybridSimServer
from sensor_msgs.msg import LaserScan, NavSatFix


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


@pytest.fixture(params=[HybridSimServer, HybridRealServer], ids=["sim", "real"])
def hybrid(request):
    simulated = request.param is HybridSimServer
    rclpy.init(args=[
        "--ros-args", "-p", f"use_sim_time:={str(simulated).lower()}",
        "-p", "sim_motion_guard:=true" if simulated else "real_rolling_horizon:=true",
        "-p", "gps_topic:=/hybrid_test/gps", "-p", "safety_scan_topic:=/hybrid_test/scan",
        "-p", "experimental_collision_hold:=true",
        "-r", "/clock:=/hybrid_test/time", "-r", "/odometry/local:=/hybrid_test/odom",
        "-r", "/cmd_vel_safe:=/hybrid_test/safe", "-r", "/cmd_vel_final:=/hybrid_test/unused",
    ])
    server = request.param()
    outputs = []
    server._final_pub.publish = outputs.append
    source = Node("hybrid_source", use_global_arguments=False)
    try:
        yield server, source, outputs
    finally:
        server.destroy_node()
        assert not any(t.is_alive() for t in server.dispatch.workers)
        if simulated:
            assert not server._clock_thread.is_alive()
        source.destroy_node()
        rclpy.shutdown()


def test_watchdog_without_python_pool(hybrid):
    server, source, outputs = hybrid
    simulated = isinstance(server, HybridSimServer)
    scan = source.create_publisher(LaserScan, "/hybrid_test/scan", qos_profile_sensor_data)
    gps = source.create_publisher(NavSatFix, "/hybrid_test/gps", qos_profile_sensor_data)
    odom = source.create_publisher(Odometry, "/hybrid_test/odom", 1)
    safe = source.create_publisher(Twist, "/hybrid_test/safe", 10)
    server.start_odometry_receiver()
    until(lambda: all(pub.get_subscription_count() == 1 for pub in (scan, gps, odom, safe)))
    if simulated:
        clock = source.create_publisher(Clock, "/hybrid_test/time", qos_profile_sensor_data)
        until(lambda: clock.get_subscription_count() == 1)
        clock.publish(Clock(clock=Time(seconds=10).to_msg()))
        until(lambda: server.get_clock().now().nanoseconds == 10**10)
    else:
        assert server._odom_stop_event == "ROLLING_ODOM_STOP"
        assert not hasattr(server, "_clock_thread")
        assert server._odom_receiver is None
        assert any(s.srv_name.endswith("/rolling_goal_ll") for s in server.services)
        result = server.set_parameters([Parameter("use_sim_time", value=True)])
        assert not result[0].successful and not server.get_clock().ros_time_is_active
    gps.publish(NavSatFix(latitude=1.))
    until(lambda: server._last_fix is not None)
    assert server._last_fix.latitude == 1.
    stamp = server.get_clock().now().to_msg()
    laser = LaserScan()
    laser.header.stamp = stamp
    scan.publish(laser)
    until(lambda: server._arbiter.scan_is_fresh(server._now_s()))
    sample = Odometry()
    sample.header.stamp = stamp
    odom.publish(sample)
    until(lambda: server._latest_odometry() is not None)
    command = Twist()
    command.linear.x = 1.6
    safe.publish(command)
    until(lambda: outputs)
    assert outputs[-1].twist.linear.x == 1.6
    # No more velocity or odometry callbacks. Only the steady timer can brake.
    if simulated:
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


@pytest.mark.parametrize("override", [
    "real_rolling_horizon:=false", "experimental_collision_hold:=false",
    "obstacle_detection_required:=false", "use_sim_time:=true",
])
def test_real_rejects_incompatible_configuration(override):
    settings = {"real_rolling_horizon": "true", "experimental_collision_hold": "true",
                "sim_motion_guard": "true"}
    key, value = override.split(":=")
    settings[key] = value
    rclpy.init(args=["--ros-args", *(a for k, v in settings.items() for a in ("-p", f"{k}:={v}"))])
    try:
        with pytest.raises((RuntimeError, ValueError), match="requires"):
            HybridRealServer()
    finally:
        rclpy.shutdown()
