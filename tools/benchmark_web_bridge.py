"""Offline CPU and payload comparison for salus_web, with no ROS graph or sockets."""

from hashlib import sha256
import json
import math
from statistics import median
from threading import Lock
from time import process_time_ns
from types import SimpleNamespace

from sensor_msgs.msg import LaserScan

from salus_web.compact_telemetry import CompactTelemetryPolicy
from salus_web.ros_gateway import CockpitRosGateway, scan_preview_payload
from salus_web.websocket_server import _json_safe


def compact():
    cache = {
        "drive_telemetry": {"estop": False, "drive_enabled": True},
        "capabilities": {
            str(i): {"enabled": True, "state": 8, "state_label": "READY"}
            for i in range(12)
        },
        "robot_pose": {},
        **{str(i): i for i in range(40)},
    }
    frames = []
    now = 0.0
    gateway = SimpleNamespace(
        _compact_policy=CompactTelemetryPolicy(2, lambda: now),
        _cache=cache, _telemetry_profile="compact", _lock=Lock(),
        _emit=frames.append, _has_listeners=lambda: True,
    )
    start = process_time_ns()
    for index in range(3000):
        now = index / 60
        cache["robot_pose"]["x"] = index
        cache["drive_telemetry"]["estop"] = index % 701 == 700
        CockpitRosGateway._on_cached_telemetry_change(gateway)
        CockpitRosGateway._on_compact_telemetry_timer(gateway)
    return (process_time_ns() - start) / 3000, frames


def preview():
    scan = LaserScan()
    scan.header.frame_id = "laser"
    scan.range_min, scan.range_max, scan.angle_increment = 0.5, 12.0, 0.1
    scan.ranges = [1.0, math.nan, math.inf, 12.0] * 180
    start = process_time_ns()
    for _ in range(1000):
        frame = scan_preview_payload(scan)
    return (process_time_ns() - start) / 1000, [frame]


if __name__ == "__main__":
    for scenario in (compact, preview):
        timings = []
        hashes = set()
        for _ in range(5):
            elapsed_ns, frames = scenario()
            timings.append(elapsed_ns / 1000)
            data = json.dumps(_json_safe(frames), allow_nan=False).encode()
            hashes.add(sha256(data).hexdigest())
        if len(hashes) != 1:
            raise RuntimeError(f"Non-deterministic output for {scenario.__name__}")
        print(scenario.__name__, f"{median(timings):.2f} us", len(frames), hashes.pop())
