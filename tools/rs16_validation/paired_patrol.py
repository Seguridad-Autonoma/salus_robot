"""Run the two RS16 perception policies on identical captured returns without ROS I/O."""
from collections import Counter, defaultdict
from contextlib import closing
from functools import partial
from pathlib import Path
import sqlite3
import sys
from time import thread_time_ns

import numpy as np
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Header
from tf2_py import BufferCore

from salus_perception.deskew import PointMotion, ns
from salus_perception.native_ground import classify
from salus_perception.radial_ground import RadialGroundConfig, non_ground_points
from salus_perception.ring_support import SupportCache, evidence, ring_rows, support_scan
from salus_perception.scan_filters import clean_ranges, rotate_translate_points
from salus_perception.scan_ground_filter import cloud_xyz_points

CONFIG = RadialGroundConfig()
CLOUD = '/scan_3d'
SUPPORT = '/perception/rs16_ring_support'


def records(db, topics):
    names = {k: (name, get_message(typ)) for k, name, typ in db.execute(
        'SELECT id,name,type FROM topics') if name in topics}
    query = 'SELECT topic_id,timestamp,data FROM messages WHERE topic_id in (' + ','.join(
        map(str, names)) + ') ORDER BY timestamp,id'
    for k, recv, data in db.execute(query):
        name, cls = names[k]
        yield name, recv, deserialize_message(data, cls)


def mount(db):
    buf = BufferCore()
    for _, _, msg in records(db, {'/tf_static'}):
        for tf in msg.transforms:
            buf.set_transform_static(tf, 'archive')
    tf = buf.lookup_transform_core('base_footprint', 'lidar_link', Time()).transform
    q, p = tf.rotation, tf.translation
    return dict(quaternion_xyzw=(q.x, q.y, q.z, q.w), translation_xyz=(p.x, p.y, p.z))


def project(points):
    # Same 32-bit XYZ payload and limits as the real projector.
    x, y, z = points.astype(np.float32).T
    r = np.hypot(x, y)
    bins = np.floor((np.arctan2(y, x).astype(float)+1.5707963)/.00872665).astype(int)
    valid = ((bins >= 0) & (bins < 360) & (r >= .4) & (r <= 20) & (z >= -.1) & (z <= 1.6))
    out = np.full(360, np.inf, dtype=np.float32)
    np.minimum.at(out, bins[valid], r[valid])
    return out


def evaluate(msg, xyz, motion=None):
    start = thread_time_ns()
    classifier, status, selected = classify, 'legacy', []
    if motion is not None:
        xyz, status = motion.apply(msg, xyz)
        if status in ('full', 'partial'):
            rings = ring_rows(msg, len(xyz))
            if rings is not None:
                classifier = partial(classify, selected=selected)
    obs = non_ground_points(xyz, CONFIG, classifier=classifier)
    raw = project(obs)
    cleaned = clean_ranges(raw.tolist())
    restored = 0
    if selected:
        proof = evidence(obs, rings[selected[0]])
        if proof:
            header = Header(frame_id='base_footprint', stamp=msg.header.stamp)
            cache = SupportCache()
            cache.receive(support_scan(header, proof))
            scan = support_scan(header, {})
            scan.ranges = raw.tolist()
            restored = cache.restore(scan, cleaned)
    return raw, cleaned, status, restored, (thread_time_ns()-start)*1e-6


def paired(file, output):
    with closing(sqlite3.connect(file.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)) as db:
        replay(db, output)


def replay(db, output):
    fixed = mount(db)
    print('static TF', fixed, flush=True)
    motion, status = PointMotion(), Counter()
    stamps = defaultdict(dict)
    arrays = defaultdict(list)
    transforms, odom = [], []
    selected = {CLOUD, '/tf', '/odometry/local', '/scan_clean', '/scan', SUPPORT}
    for name, recv, msg in records(db, selected):
        if name == '/tf':
            for tf in msg.transforms:
                if (tf.header.frame_id, tf.child_frame_id) == ('odom', 'base_footprint'):
                    motion.observe(type(msg)(transforms=[tf]))
                    transforms.append(motion.history[-1])
            continue
        t = ns(msg.header.stamp)
        if name == '/odometry/local':
            tw = msg.twist.twist
            odom.append((t, tw.linear.x, tw.angular.z))
        elif name != CLOUD:
            if (msg.header.frame_id != 'base_footprint' or len(msg.ranges) != 360
                    or not np.allclose([msg.angle_min, msg.angle_increment],
                                       [-1.5707963, .00872665], rtol=1e-6)):
                raise ValueError(f'Unexpected scan geometry on {name}')
            stamps[name][t] = (recv, np.array(msg.ranges))
        else:
            if msg.header.frame_id != 'lidar_link' or msg.point_step != 26:
                raise ValueError('Expected RS16 XYZIRT in lidar_link')
            xyz = rotate_translate_points(cloud_xyz_points(msg), **fixed)
            arrays['time'].append(t)
            arrays['input_recv'].append(recv)
            arrays['width'].append(len(xyz))
            # Alternate order. CPU covers the filter and projection only.
            for profile in (['legacy', 'enhanced'] if len(arrays['time']) % 2
                            else ['enhanced', 'legacy']):
                raw, clean, state, restored, ms = evaluate(
                    msg, xyz, motion if profile == 'enhanced' else None)
                arrays[profile].append(clean)
                arrays[profile+'_ms'].append(ms)
                if profile == 'enhanced':
                    arrays['status'].append(state)
                    arrays['projected'].append(raw)
                    arrays['restored'].append(restored)
                    status[state] += 1
    if not arrays['time'] or len(transforms) < 2 or len(odom) < 2:
        raise ValueError('Replay requires XYZIRT clouds, odom TF and local odometry')
    if not any(t in stamps['/scan_clean'] for t in arrays['time']):
        raise ValueError('No matching /scan_clean stamps for XYZIRT clouds')
    for topic, key in [('/scan_clean', 'field'), ('/scan', 'raw'), (SUPPORT, 'support')]:
        print(topic, len(stamps[topic]))
        for t in arrays['time']:
            recv, r = stamps[topic].get(t, (0, np.full(360, np.nan)))
            arrays[key].append(r)
            arrays[key+'_recv'].append(recv)
    print('clouds', len(arrays['time']), 'motion', status)
    np.savez(output, tf=transforms, odom=odom, **arrays)


if __name__ == '__main__':
    paired(Path(sys.argv[1]), sys.argv[2])
