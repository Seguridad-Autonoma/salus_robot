"""Compare EKF source stamps in one closed ROS 2 SQLite segment at a time."""

import argparse
from bisect import bisect_left, bisect_right
from contextlib import closing
import json
from pathlib import Path
import sqlite3

LOCAL = "/odometry/local"
RELAY = "/odometry/local_global"
TF = "/tf"


def gaps(local, relay, transforms):
    """Count other evidence strictly inside gaps, never infer missing publications."""
    local = sorted(set(local))
    relay = sorted(set(relay))
    transforms = sorted(set(transforms))
    for left, right in zip(local, local[1:]):
        if right - left <= 100_000_000:
            continue
        indirect = relay[bisect_right(relay, left):bisect_left(relay, right)]
        tf = transforms[bisect_right(transforms, left):bisect_left(transforms, right)]
        yield {
            "start_ns": left,
            "end_ns": right,
            "gap_ms": (right - left) / 1e6,
            "relay_stamps": len(indirect),
            "tf_stamps": len(tf),
            "distinct_intermediate_stamps": len(set(indirect).union(tf)),
        }


def read_segment(path):
    """Use the ROS types for CDR, without initializing a node or replaying topics."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    def ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    stamps = {LOCAL: [], RELAY: [], TF: []}
    query = """
        SELECT name, type, serialization_format, data
        FROM messages JOIN topics ON topic_id=topics.id
        WHERE name IN (?, ?, ?) ORDER BY timestamp, messages.id
    """
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        for name, kind, fmt, data in db.execute(query, tuple(stamps)):
            expected = "tf2_msgs/msg/TFMessage" if name == TF else "nav_msgs/msg/Odometry"
            if fmt != "cdr" or kind != expected:
                raise ValueError(f"Unexpected contract for {name}: {kind} ({fmt})")
            if name == TF:
                for item in deserialize_message(data, TFMessage).transforms:
                    if item.header.frame_id == "odom" and item.child_frame_id == "base_footprint":
                        stamps[name].append(ns(item.header))
            else:
                stamps[name].append(ns(deserialize_message(data, Odometry).header))
    local = stamps[LOCAL]
    if len(local) < 2 or any(a > b for a, b in zip(local, local[1:])):
        raise ValueError(f"{path.name}: missing or non-monotonic local odometry")
    return {
        "segment": path.name,
        "samples": {name: len(values) for name, values in stamps.items()},
        "gaps": list(gaps(local, stamps[RELAY], stamps[TF])),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("segments", nargs="+", type=Path)
    for segment in parser.parse_args().segments:
        print(json.dumps(read_segment(segment)))
