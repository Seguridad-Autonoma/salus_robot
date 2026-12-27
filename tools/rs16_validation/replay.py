"""Read-only reconstruction of the three #429 events. No rclpy.init or ROS traffic."""
from collections import defaultdict
import ctypes as ct
import json
import math
from pathlib import Path
import sqlite3
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from salus_navigation.path_health import CostmapView, PathHealthPolicy
from salus_perception.scan_filters import clean_ranges

NAV = '/nav_command_server/events'
HEALTH = '/path_health'
ARC = '/lookahead_collision_arc'
EVENT = '/controller_server/path_events'
LOCAL = '/local_costmap/costmap'
GLOBAL = '/global_costmap/costmap'
TOPICS = {'/odometry/local', NAV, HEALTH, ARC, EVENT, LOCAL, GLOBAL, '/scan', '/scan_clean', '/tf', '/plan',
          '/cmd_vel_final', '/cmd_vel_safe', '/cmd_vel'}
TARGETS = (1798329382.943, 1798329641.252, 1798329651.244)


def read(file):
    db = sqlite3.connect(file.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)
    cols = {i: (n, get_message(typ)) for i, n, typ in db.execute(
        'select id,name,type from topics') if n in TOPICS}
    data = defaultdict(list)
    for i, t, blob in db.execute('select topic_id,timestamp,data from messages order by timestamp'):
        if i in cols:
            topic, cls = cols[i]
            data[topic].append((t * 1e-9, deserialize_message(blob, cls)))
    db.close()
    return data


def sec(s):
    return s.sec + s.nanosec * 1e-9


def stamp(m):
    return sec(m.header.stamp if hasattr(m, 'header') else m.stamp)


def frame(data, parent, child):
    rows = {}
    for recv, m in data['/tf']:
        for tf in m.transforms:
            if (tf.header.frame_id, tf.child_frame_id) != (parent, child):
                continue
            p, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            rows[stamp(tf)] = (p.x, p.y, yaw, recv)
    a = np.array([(k, *v) for k, v in sorted(rows.items())])
    a[:, 3] = np.unwrap(a[:, 3])
    return a


def pose(tf, t):
    if not tf[0, 0] <= t <= tf[-1, 0]:
        raise ValueError('TF unavailable')
    return np.array([np.interp(t, tf[:, 0], tf[:, j]) for j in (1, 2, 3)])


def transform(xy, p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return xy @ np.array([[c, s], [-s, c]]) + p[:2]


def cloud(m):
    assert m.header.frame_id == 'base_footprint'
    angles = m.angle_min + np.arange(len(m.ranges))*m.angle_increment
    r = np.array(m.ranges)
    return np.column_stack((np.cos(angles), np.sin(angles))) * np.where(
        np.isfinite(r) & (r >= m.range_min) & (r < 15.), r, np.nan)[:, None]


def grid(xy, info, global_grid):
    """One scan, fixed lattice of the nearest snapshot. No old marks or other layers."""
    ox, oy = info.origin.position.x, info.origin.position.y
    res = info.resolution
    a = np.zeros((info.height, info.width), np.uint8)
    # Inscribed radius = rear edge + padding. Use the Humble inflation kernel.
    radius, scale = (1.5, 1.4) if global_grid else (1.4, 1.3)
    n = math.ceil(radius / res)
    axis = np.arange(-n, n+1)
    d = np.hypot(axis[:, None], axis)
    k = np.where(d == 0, 254, np.where(d*res <= .17, 253,
                 np.where(d <= n, 252*np.exp(-scale*(d*res-.17)), 0))).astype(np.uint8)
    for x, y in xy[np.isfinite(xy).all(axis=1)]:
        i, j = math.floor((x-ox)/res), math.floor((y-oy)/res)
        if n <= i < info.width-n and n <= j < info.height-n:
            patch = a[j-n:j+n+1, i-n:i+n+1]
            np.maximum(patch, k, out=patch)
    return CostmapView(res, info.width, info.height, ox, oy, 0., a.ravel())


def arc_costs(check, arc, g, yaw, mode="predicted"):
    xy = np.array([(p.pose.position.x, p.pose.position.y) for p in arc.poses])
    if len(xy) < 2:
        return []
    # RPP projects each step along the current heading, then advances yaw.
    # The recorded poses have identity orientation. Fit the constant increment
    # from consecutive tangents and also check sensitivity to the heading.
    delta = np.diff(xy, axis=0)
    headings = np.unwrap([yaw, *np.arctan2(delta[:, 1], delta[:, 0])])
    if mode == "predicted":
        headings += np.median(np.diff(headings))
    if mode == "fixed":
        headings[:] = yaw
    return [int(check(g.data.ctypes.data, g.width, g.height, g.resolution,
                      g.origin_x, g.origin_y, x, y, angle))
            for (x, y), angle in zip(xy, headings)]


def inspect(d, recv, m, check):
    t = stamp(m)
    od = frame(d, 'odom', 'base_footprint')
    mp = frame(d, 'map', 'odom')
    xyz = cloud(m)
    x, y = xyz.T
    ids = np.flatnonzero((x > 0) & (x < 2.1) & (abs(y) < 1.2))
    assert len(ids) in (2, 3)
    raw = next(s for _, s in d['/scan'] if stamp(s) == t)
    clean = np.array(clean_ranges(raw.ranges))
    od_points = transform(xyz, pose(od, t))
    center = od_points[ids].mean(axis=0)
    around = [s for _, s in d['/scan_clean'] if 0 < abs(stamp(s)-t) <= 2]
    distances = [np.nanmin(np.linalg.norm(transform(cloud(s), pose(od, stamp(s))) -
                                          center, axis=1)) for s in around]
    motion = min(d['/odometry/local'], key=lambda pair: abs(stamp(pair[1])-t))[1]
    assert abs(stamp(motion)-t) < .1
    out = dict(speed_m_s=round(motion.twist.twist.linear.x, 3),
               yaw_deg_s=round(math.degrees(motion.twist.twist.angular.z), 2), scan=t, indices=ids.tolist(), center=xyz[ids].mean(axis=0).round(3).tolist(),
               normal_filter_keeps=bool(np.allclose(clean[ids], np.array(m.ranges)[ids])),
               adjacent=len(around), adjacent_min_m=round(min(distances), 3),
               receipt_ms=round(1000*(recv-t)), health=[], arc=[])
    out['nav_events'] = [(round(1000*(u-t)), v.code) for u, v in d[NAV] if t < u < t+1]
    prev = max((s for s in around if stamp(s) < t), key=stamp)
    after = min((s for s in around if stamp(s) > t), key=stamp)
    controls = [transform(cloud(s), pose(od, stamp(s))) for s in (prev, after)]
    for k in ('/cmd_vel', '/cmd_vel_safe'):
        out[k] = next((round(1000*(u-t)) for u, v in d[k]
                       if t < u < t+1.5 and v.linear.x == 0), None)
    commands = [(u, v) for u, v in d['/cmd_vel_final'] if t < u < t+5]
    start, brake = next((u, v) for u, v in commands if v.brake_pct)
    end = next(u for u, v in commands if u > start and not v.brake_pct)
    out.update(brake_ms=round(1000*(start-t)), duration_ms=round(1000*(end-start)),
               brake_source=brake.source, brake_pct=brake.brake_pct)
    current = max((u, v) for u, v in d[EVENT] if u < recv and v.kind == 3)[1]
    plan = next(v for u, v in d['/plan'] if v.header.stamp == current.path_header.stamp)
    assert len(plan.poses) == current.pose_count and plan.header.frame_id == 'map'
    for key, points in ((GLOBAL, transform(od_points, pose(mp, t))), (LOCAL, od_points)):
        h = min(d[key], key=lambda z: abs(stamp(z[1])-t))[1].info
        g = grid(points, h, key == GLOBAL)
        other = grid(np.delete(points, ids, axis=0), h, key == GLOBAL)
        neighbors = [grid(transform(p, pose(mp, stamp(s))) if key == GLOBAL else p,
                          h, key == GLOBAL) for p, s in zip(controls, (prev, after))]
        if key == GLOBAL:
            for u, msg in d[HEALTH]:
                if not (0 < stamp(msg)-t < 1.15 and msg.reason in
                        ('clearance_degraded', 'path_collision')):
                    continue
                at = stamp(msg)
                latest = min(np.max(f[f[:, 4] <= at, 0]) for f in (od, mp))
                trials = []
                for a in od[:, 0]:
                    if not at-.35 <= a <= at:
                        continue
                    position = transform(pose(od, a)[:2], pose(mp, a))
                    def evaluate(view):
                        result = PathHealthPolicy().evaluate(
                            plan, robot_x=position[0], robot_y=position[1], costmap=view, now_s=0.)
                        return (result.reason, result.max_cost, result.checked_samples,
                                round(result.cross_track_error_m, 5))
                    trials.append((a, evaluate(g), evaluate(other), *map(evaluate, neighbors)))
                nearest = min(trials, key=lambda z: abs(z[0]-latest))
                match = min(trials, key=lambda z: abs(z[1][3]-msg.cross_track_error_m))
                out['health'].append(dict(ms=round(1000*(at-t)),
                    map_ms=round(1000*(at-t-msg.costmap_age_s)),
                    observed=[msg.reason, msg.max_cost, msg.checked_samples,
                              round(msg.cross_track_error_m, 5)],
                    last_tf=nearest[1:3], closest_cross_track=match[1:3],
                    neighbor_controls=match[3:],
                    lag_ms=round(1000*(at-match[0]))))
        else:
            for u, msg in d[EVENT]:
                if msg.kind == 2 and 0 < stamp(msg)-t < .5:
                    out['prediction_ms'] = round(1000*(stamp(msg)-t))
            for u, arc in d[ARC]:
                if not recv <= u <= min(start+.02, recv+.42) or arc.header.frame_id != 'odom':
                    continue
                yaw = pose(od, stamp(arc))[2]
                vals = [arc_costs(check, arc, a, yaw) for a in (g, other, *neighbors)]
                for mode in ("tangent", "fixed"):
                    vals.append(arc_costs(check, arc, g, yaw, mode))
                out['arc'].append([round((u-t)*1000),len(arc.poses),
                                   *[next((i+1 for i, c in enumerate(v) if c >= 254), 0)
                                     for v in vals]])
    return out


if __name__ == '__main__':
    fn = ct.CDLL(str(Path(sys.argv[1]).resolve())).arc_cost
    fn.restype = ct.c_double
    fn.argtypes = [ct.c_void_p, ct.c_uint, ct.c_uint] + [ct.c_double]*6
    rows = []
    for file in sys.argv[2:]:
        d = read(Path(file))
        for u, scan in d['/scan_clean']:
            if min(abs(stamp(scan)-ts) for ts in TARGETS) < .002:
                rows.append(inspect(d, u, scan, fn))
    assert all(sum(abs(r['scan']-ts) < .002 for r in rows) == 1 for ts in TARGETS)
    print(json.dumps(sorted(rows, key=lambda r: r['scan']), indent=2, allow_nan=False))
