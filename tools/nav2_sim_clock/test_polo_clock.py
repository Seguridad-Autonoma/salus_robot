"""Run in a network-isolated ROS container with the simulation overlay sourced."""

import os
import threading
import time
from unittest.mock import Mock

import pytest

if os.getenv("SALUS_ISOLATED_CLOCK_TEST") != "1":
    pytest.skip("requires isolated simulation domain", allow_module_level=True)

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from polo_clock import PoloClockServer


def until(condition):
    deadline = time.monotonic() + 2
    while not condition():
        assert time.monotonic() < deadline, "ROS callback timed out"
        time.sleep(.001)


def test_reject_wall_clock():
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=false"])
    try:
        with pytest.raises(RuntimeError, match="requires simulated ROS time"):
            PoloClockServer()
    finally:
        rclpy.shutdown()


def test_busy_workers_and_watchdog():
    rclpy.init(args=[
        "--ros-args", "-p", "use_sim_time:=true", "-p", "sim_motion_guard:=true",
        "-r", "/clock:=/test_polo/clock", "-r", "/odometry/local:=/test_polo/odom",
        "-r", "/cmd_vel_final:=/test_polo/final"])
    server = PoloClockServer()
    server._final_pub = Mock()
    source = Node("test_source", use_global_arguments=False)
    clock = source.create_publisher(Clock, "/test_polo/clock", qos_profile_sensor_data)
    odom = source.create_publisher(Odometry, "/test_polo/odom", 1)
    pool = MultiThreadedExecutor(num_threads=3)
    pool.add_node(server)
    server.start_odometry_receiver()
    thread = threading.Thread(target=pool.spin)
    thread.start()
    release = threading.Event()
    entered = threading.Barrier(4, timeout=3)

    def busy():
        entered.wait()
        release.wait(10)

    def tick(ns):
        clock.publish(Clock(clock=Time(nanoseconds=ns).to_msg()))
        until(lambda: server.get_clock().now().nanoseconds == ns)

    def check_brake():
        server._motion_armed = True
        publish = server._final_pub.publish
        publish.reset_mock()
        server._watch_motion()
        publish.assert_called_once()
        command = publish.call_args.args[0]
        assert command.source == command.SOURCE_SAFETY
        assert command.brake_pct == 100
        assert command.twist.linear.x == 0

    try:
        until(lambda: clock.get_subscription_count() and odom.get_subscription_count())
        tick(46_464_000_000)
        for _ in range(3):
            pool.create_task(busy)
        entered.wait()
        stamp = 46_473_000_000
        tick(stamp)
        message = Odometry()
        message.header.stamp = Time(nanoseconds=stamp).to_msg()
        odom.publish(message)
        until(lambda: server._latest_odometry() is not None)
        assert server._odom_received_ns == stamp
        assert server._motion_odom_fault() is None

        # A genuine negative age after a rewind must still trigger a stop.
        tick(stamp - 9_000_000)
        check_brake()
        tick(stamp + 250_000_000)
        assert server._motion_odom_fault() is None
        tick(stamp + 250_000_001)
        check_brake()
    finally:
        release.set()
        pool.shutdown()
        thread.join(2)
        server.destroy_node()
        source.destroy_node()
        rclpy.shutdown()
