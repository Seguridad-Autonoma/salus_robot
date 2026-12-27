"""Run the installed arbitration logic. Intercept the final output in memory."""

import os
import sys
import threading
import time
from time import monotonic_ns as mono

import rclpy
from rclpy.executors import MultiThreadedExecutor

if set(os.listdir("/sys/class/net")) != {"lo"} or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
    raise SystemExit("isolated benchmark required")
mode = sys.argv[1]
if mode not in ("full", "native"):
    raise ValueError(mode)
rows = []


def stamp(kind, m):
    stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
    rows.append((kind, mono(), time.time_ns() - stamp, stamp))


def safe(m):
    rows.append(("safe", mono(), 0, int(m.linear.x * 1000)))


def pulse():
    rows.append(("tick", mono(), 0, 0))


from salus_navigation.nav_command_server import NavCommandServer

if mode == "native":
    from hybrid import Hybrid as NavCommandServer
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


class Probe(NavCommandServer):
    def _on_restart_odometry(self, msg):
        stamp("odom", msg)
        super()._on_restart_odometry(msg)

    def _on_scan(self, msg):
        stamp("scan", msg)
        super()._on_scan(msg)

    def _on_gps(self, msg):
        stamp("gps", msg)
        super()._on_gps(msg)

    def _on_safe(self, msg):
        safe(msg)
        super()._on_safe(msg)

    def _watch_motion(self):
        pulse()
        super()._watch_motion()

    def _motion_odom_fault(self):
        result = super()._motion_odom_fault()
        if result:
            rows.append(
                ("fault", mono(), int(result.split("age_ns=")[1]) if "age_ns=" in result else -1, 0)
            )
        return result


node = Probe()
assert node._motion_guard and (mode == "native" or node._odom_receiver)
node._final_pub.publish = lambda m: rows.append(
    ("out", mono(), int(m.source), m.brake_pct, m.twist.linear.x, m.twist.angular.z)
)
ex = MultiThreadedExecutor(num_threads=3)
node.start_odometry_receiver()
ex.add_node(node)


def spin():
    print("ready", flush=True)
    ex.spin()


task = threading.Thread(target=spin)
task.start()
sys.stdin.readline()
ex.shutdown()
task.join()
if hasattr(ex, "_executor"):
    ex._executor.shutdown(wait=True)
node.destroy_node()
if getattr(node, "dispatch_error", None) is not None:
    raise node.dispatch_error
rclpy.shutdown()
for row in rows:
    print(*row)
