"""One isolated ROS emitter, one server process and a deliberate loss of inputs."""

import json
import os
import select
import subprocess
import sys
import time
from pathlib import Path
from time import monotonic_ns as mono

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, NavSatFix


def measure(folder, mode):
    if set(os.listdir("/sys/class/net")) != {"lo"} or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("isolated benchmark required")
    folder.mkdir()
    rclpy.init(args=[])
    node = Node("bench439_source", enable_rosout=False, start_parameter_services=False)
    topics = {"odom": Odometry, "scan": LaserScan, "safe": Twist, "gps": NavSatFix}
    pubs = {k: node.create_publisher(cls, "/bench439/" + k, 10) for k, cls in topics.items()}
    sent, windows = [], []

    def send(topic, msg, stamp=0):
        if stamp:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        sent.append((topic, mono(), stamp))
        pubs[topic].publish(msg)

    with (
        (folder / "full.err").open("w") as err,
        subprocess.Popen(
            [sys.executable, "server.py", mode],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            stderr=err,
        ) as process,
    ):
        try:
            if (
                not select.select([process.stdout], [], [], 10)[0]
                or process.stdout.readline().strip() != "ready"
            ):
                raise RuntimeError("server startup failed")
            deadline = time.monotonic() + 5
            while any(pub.get_subscription_count() != 1 for pub in pubs.values()):
                if time.monotonic() >= deadline:
                    raise RuntimeError("expected exactly one subscription per topic")
                time.sleep(0.02)
            time.sleep(0.25)
            # Linux process CPU clock includes all threads and excludes the emitter.
            cpu_clock = (~process.pid << 3) | 2
            start = mono()
            for i in range(721):
                time.sleep(max(0, (start + i * 10**9 // 60 - mono()) / 1e9))
                if i in (120, 420, 720):
                    windows.append(
                        {"stamp": mono(), "cpu": {"full": [time.clock_gettime_ns(cpu_clock)]}}
                    )
                if i == 720:
                    break
                if i % 2 == 0:
                    odom = Odometry()
                    odom.twist.twist.linear.x = 1.6
                    send("odom", odom, time.time_ns())
                if i % 6 == 0:
                    scan = LaserScan()
                    scan.ranges = [9.0] * 720
                    stamp = time.time_ns()
                    send("scan", scan, stamp)
                    send("gps", NavSatFix(latitude=1.0, longitude=2.0), stamp)
                if i % 3 == 0 and i >= 60:
                    msg = Twist()
                    msg.linear.x = 1.6
                    send("safe", msg)
            loss = mono()
            time.sleep(0.40)
            (folder / "meta.json").write_text(
                json.dumps({"sent": sent, "windows": windows, "loss": loss})
            )
        finally:
            try:
                data, _ = process.communicate(input="stop\n", timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise
            finally:
                node.destroy_node()
                rclpy.shutdown()
            (folder / "full.dat").write_text(data)
            if process.returncode:
                raise RuntimeError(f"server failed, see {folder}/full.err")


if __name__ == "__main__":
    measure(Path(sys.argv[1]), sys.argv[2])
