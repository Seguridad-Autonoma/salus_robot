"""Offline simulation only. No ROS publishers or actuator access."""
import math


def in_slow_zone(x, y, curvature, *, held, stopped, validated):
    """Sweep the normal 1.18 m half-width along 5.35 m of the requested arc."""
    rectangle = -.30 <= x <= 5.35 and abs(y) <= 1.18
    if not (held and stopped and validated and math.isfinite(curvature)
            and 1e-5 < abs(curvature) <= .4):
        return rectangle
    if x <= 1.05:
        return rectangle or (x >= 0 and on_arc(x, y, curvature))
    return on_arc(x, y, curvature)


def on_arc(x, y, curvature):
    radius = 1 / abs(curvature)
    lateral = y if curvature > 0 else -y
    angle = math.atan2(x, radius - lateral)
    distance = abs(math.hypot(x, radius - lateral) - radius)
    return 0 <= angle * radius <= 5.35 and distance <= 1.18


def simulate(points, speed, curvature, *, curved, age, other_limit, held=True,
             stopped=True, validated=True):
    """Apply the strictest limit. other_limit represents independent protections."""
    if (not points or not 0 <= age <= .25 or not math.isfinite(speed)
            or not math.isfinite(curvature) or abs(curvature) > .4
            or not math.isfinite(other_limit) or min(speed, other_limit) <= 0
            or any(not math.isfinite(x+y) for x, y in points)):
        return 0.
    limit = min(speed, other_limit)
    if sum(-.12 <= x <= 1.05 and abs(y) <= .38 for x, y in points) >= 3:
        return 0.
    if sum(-.30 <= x <= 3.50 and abs(y) <= .98 for x, y in points) >= 3:
        limit = min(limit, speed * .4375)
    if sum(in_slow_zone(x, y, curvature, held=held and curved, stopped=stopped,
                        validated=validated) for x, y in points) >= 3:
        limit = min(limit, speed * .75)
    return limit


def scan_hits(scan, age_ns, curvature, *, held, stopped, validated):
    """Return None when the current scan cannot authorize a decision."""
    if (scan is None or scan.header.frame_id != "base_footprint" or not scan.ranges
            or not 0 <= age_ns <= 250_000_000 or not math.isfinite(curvature)):
        return None
    hits = 0
    for i, r in enumerate(scan.ranges):
        if not scan.range_min <= r <= min(8., scan.range_max):
            continue
        angle = scan.angle_min + i * scan.angle_increment
        if in_slow_zone(r * math.cos(angle), r * math.sin(angle), curvature,
                        held=held, stopped=stopped, validated=validated):
            hits += 1
    return hits
