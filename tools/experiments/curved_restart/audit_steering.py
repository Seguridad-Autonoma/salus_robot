"""Measure requested and clipped Ackermann curvature in recorded Polo launches."""
import argparse
import math
import re
from collections import Counter
from pathlib import Path

from zone import in_slow_zone


def curvature_limit(wheelbase_m, steering_deg):
    if not (math.isfinite(wheelbase_m) and wheelbase_m > 0 and 0 < steering_deg < 90):
        raise ValueError("invalid Ackermann geometry")
    return math.tan(math.radians(steering_deg)) / wheelbase_m


def compare_zones(points, requested, limit):
    """Count each return once even when the two swept zones overlap."""
    if not math.isfinite(requested) or abs(requested) > .4:
        raise ValueError("outside the existing restart validator")
    clipped = max(-limit, min(requested, limit))
    original = combined = 0
    for x, y in points:
        raw = in_slow_zone(x, y, requested, held=True, stopped=True, validated=True)
        original += raw
        combined += raw or in_slow_zone(x, y, clipped, held=True, stopped=True, validated=True)
    return original, combined


def recorded_scans(directory):
    import struct

    with (directory / "scan_clean.cdr").open("rb") as stream:
        while header := stream.read(12):
            received, size = struct.unpack("<QI", header)
            yield received / 1e9, stream.read(size)


def audit(directory, limit, laps):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan

    boundaries = []
    with (directory / "bypass.log").open() as events:
        for line in events:
            if "ROUTE_CHECKPOINT_REACHED" in line and "'input_index': '0'," in line:
                boundaries.append(float(line.split()[1]))
    if len(boundaries) < laps or laps < 1:
        raise ValueError("requested laps incomplete")
    counts = [Counter() for _ in range(laps)]
    lap = 0
    with (directory / "watch.log").open() as stream:
        for line in stream:
            wall, topic, *values = line.split()
            if topic == "/simulation/ground_truth":
                if float(values[0]) >= boundaries[lap]:
                    lap += 1
                    if lap == laps:
                        break
            if topic == "nav" and float(values[0]) > 0:
                k = abs(float(values[1]) / float(values[0]))
                counts[lap]["forward"] += 1
                counts[lap]["above_steering_limit"] += k > limit
                counts[lap]["above_arc_limit"] += k > .4
    if lap != laps:
        raise ValueError("missing ground truth at end of lap")
    for index, count in enumerate(counts, 1):
        print(index, dict(count))
    end = float(wall)
    scans = recorded_scans(directory)
    stamp, scan = next(scans)
    last = None
    result = Counter()
    with (directory / "full.log").open() as log:
        for line in log:
            match = re.search(r"\[([0-9.]+)\].*PHASE speed=.* k=([^ ]+)", line)
            if not match:
                continue
            t, k = map(float, match.groups())
            if t >= end:
                break
            if abs(k) <= limit:
                continue
            if abs(k) > .4:
                result["outside_arc_limit"] += 1
                continue
            while stamp <= t:
                last = scan
                stamp, scan = next(scans)
            sample = deserialize_message(last, LaserScan) if last else None
            if sample is None or sample.header.frame_id != "base_footprint":
                raise ValueError("missing base-frame scan")
            points = []
            for i, r in enumerate(sample.ranges):
                if sample.range_min <= r <= min(8., sample.range_max):
                    a = sample.angle_min + i * sample.angle_increment
                    points.append((r * math.cos(a), r * math.sin(a)))
            raw, union = compare_zones(points, k, limit)
            result["compared"] += 1
            result["extra_slowdowns"] += raw < 3 <= union
    print(dict(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--laps", type=int, required=True)
    parser.add_argument("--wheelbase-m", type=float, required=True)
    parser.add_argument("--steering-deg", type=float, required=True)
    args = parser.parse_args()
    audit(args.directory, curvature_limit(args.wheelbase_m, args.steering_deg), args.laps)
