"""Distinguish a missing publication from a delayed take with isolated DDS."""
import time
from unittest.mock import Mock

import pytest
import rclpy
from nav_msgs.msg import Odometry

from salus_navigation.hybrid_dispatch import HybridRealServer
from salus_navigation.nav_command_server import NavCommandServer, OdometryExecutor


@pytest.mark.parametrize("server", [NavCommandServer, HybridRealServer])
@pytest.mark.parametrize("queued", [True, False])
def test_first_sample_after_odom_stop(server, queued, monkeypatch):
    topic = "/test_438/local"
    rclpy.init(args=["--ros-args", "-p", "real_rolling_horizon:=true",
                     "-p", "experimental_collision_hold:=true",
                     "-r", "/odometry/local:=" + topic])
    node = server()
    executor = OdometryExecutor()
    try:
        if server is NavCommandServer:
            executor.add_node(node._odom_receiver)
        commands = []
        monkeypatch.setattr(node._final_pub, "publish", commands.append)
        logger = Mock()
        monkeypatch.setattr(node, "get_logger", lambda: logger)
        pub = node.create_publisher(Odometry, topic, 1)
        deadline = time.monotonic() + 3
        while not pub.get_subscription_count():
            assert time.monotonic() < deadline
            time.sleep(.005)

        def send():
            msg = Odometry()
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            return msg

        def take(expected):
            deadline = time.monotonic() + 1
            while node._latest_odometry() != expected:
                assert time.monotonic() < deadline
                if server is HybridRealServer:
                    node.dispatch.odom.next()
                else:
                    executor.spin_once(timeout_sec=.01)

        first = send()
        take(first)
        assert (node._stamp_ns(first.header.stamp) <= node._odom_source_ns
                <= node._odom_entry_ns <= node._odom_received_ns)
        node._motion_armed = True
        if queued:
            following = send()
        time.sleep(.278)
        node._watch_motion()
        assert len(commands) == 1 and commands[0].brake_pct == 100
        assert commands[0].source == commands[0].SOURCE_SAFETY
        stop = logger.warning.call_args.args[0]
        assert stop.startswith("ROLLING_ODOM_STOP ")
        values = dict(part.split("=") for part in stop.split()[1:])
        decision = int(values["ros_ns"])
        assert decision - int(values["stamp_ns"]) == int(values["age_ns"]) > 250_000_000
        if not queued:
            following = send()
        take(following)
        take(send())  # refresh again before the telemetry timer reports
        assert not logger.info.called
        node._report_odom_followup()
        node._report_odom_followup()
        logger.info.assert_called_once()
        line = logger.info.call_args.args[0]
        sample = {k: int(v) for k, v in (part.split("=") for part in line.split()[1:])}
        assert sample["decision_ns"] == decision
        assert sample["stamp_ns"] == node._stamp_ns(following.header.stamp)
        assert sample["stamp_ns"] <= sample["dds_ns"] <= sample["entry_ns"] <= sample["callback_ns"]
        assert sample["entry_ns"] > decision
        assert (sample["dds_ns"] < decision) == queued
        assert len(commands) == 1
        print(server.__name__, "queued" if queued else "late_publication", stop, line)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
