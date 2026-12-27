"""Exercise the existing guard with native DDS reception and exact ROS timestamps."""

import math
import os
from types import SimpleNamespace
from unittest.mock import patch

import rclpy
from hybrid import Hybrid
from nav_msgs.msg import Odometry

from salus_interfaces.msg import CmdVelFinal


def main():
    if set(os.listdir("/sys/class/net")) != {"lo"} or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("isolated benchmark required")
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "real_rolling_horizon:=true",
            "-p",
            "experimental_collision_hold:=true",
            "-p",
            "cmd_vel_safe_topic:=/bench439/safe",
            "-p",
            "safety_scan_topic:=/bench439/scan",
            "-p",
            "gps_topic:=/bench439/gps",
            "-p",
            "cmd_vel_final_topic:=/bench439/unused",
            "-r",
            "/odometry/local:=/bench439/odom",
        ]
    )
    node = Hybrid()
    outputs = []
    node._final_pub.publish = lambda m: outputs.append((m.source, m.brake_pct, m.twist.linear.x))
    emitter = rclpy.create_node("limits")
    pub = emitter.create_publisher(Odometry, "/bench439/odom", 1)
    try:
        for _ in range(40):
            if pub.get_subscription_count() == 1:
                break
            node.dispatch.odom.next()
        assert pub.get_subscription_count() == 1
        for i, (age, speed, stop) in enumerate(
            [
                (None, 1.6, True),
                (0, 1.6, False),
                (250_000_000, 1.6, False),
                (250_000_001, 1.6, True),
                (-1, 1.6, True),
                (10, math.nan, True),
                (10, math.inf, True),
                (100, 1.6, False),
            ]
        ):
            now = (1_700_000_000 + i) * 10**9
            if age is not None:
                msg = Odometry()
                msg.twist.twist.linear.x = speed
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now - age, 10**9)
                pub.publish(msg)
                for _ in range(20):
                    node.dispatch.odom.next()
                    latest = node._latest_odometry()
                    if latest and node._stamp_ns(latest.header.stamp) == now - age:
                        break
                else:
                    raise AssertionError("missing native sample")
            outputs.clear()
            clock = SimpleNamespace(now=lambda now=now: SimpleNamespace(nanoseconds=now))
            with patch.object(node, "get_clock", return_value=clock):
                cmd = CmdVelFinal()
                cmd.source = CmdVelFinal.SOURCE_AUTO
                cmd.twist.linear.x = 1.6
                node._publish(cmd)
                node._watch_motion()
            assert outputs == ([(3, 100, 0)] * 2 if stop else [(1, 0, 1.6)]), outputs
            print("PASS", age, speed, outputs)
    finally:
        emitter.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
