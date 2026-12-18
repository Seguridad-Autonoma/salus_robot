"""Extract local scan points and commands from one ROS bag segment, offline."""
import json
import math
import sqlite3
import sys
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

db = sqlite3.connect(Path(sys.argv[1]).resolve().as_uri() + "?mode=ro", uri=True)


def read(name):
    key, typ = db.execute("SELECT id,type FROM topics WHERE name=?", (name,)).fetchone()
    cls = get_message(typ)
    for ts, data in db.execute(
            "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp", (key,)):
        yield ts, deserialize_message(data, cls)


scans = list(read("/scan_clean"))
for ts, cmd in read("/cmd_vel"):
    if not 1797474977880000000 <= ts <= 1797474993399000000 or cmd.linear.x <= 0:
        continue
    stamp, scan = next(pair for pair in reversed(scans) if pair[0] <= ts)
    assert scan.header.frame_id == "base_footprint"
    points = []
    for i, r in enumerate(scan.ranges):
        if scan.range_min <= r <= scan.range_max and r < 8:
            angle = scan.angle_min + i * scan.angle_increment
            points.append((r * math.cos(angle), r * math.sin(angle)))
    print(json.dumps([ts, (ts-stamp)*1e-9, cmd.linear.x, cmd.angular.z, points]))
