"""Convert finalized SALUS incident segments into chronological EKF inputs."""

import argparse
import math
import sqlite3
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = {
    '/odometry/local_global': 'V',
    '/odometry/global': 'S',
    '/localization/gnss_guarded': 'P',
    '/localization/heading_guarded': 'H',
}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def inputs(paths):
    for path in sorted(paths):
        uri = path.resolve().as_uri() + '?mode=ro&immutable=1'
        db = sqlite3.connect(uri, uri=True)
        try:
            topics = {
                i: (TOPICS[name], get_message(msg_type))
                for i, name, msg_type in db.execute('SELECT id,name,type FROM topics')
                if name in TOPICS
            }
            if not topics:
                continue
            ids = ','.join('?' for _ in topics)
            query = f'SELECT topic_id,data FROM messages WHERE topic_id IN ({ids}) ORDER BY timestamp'
            for i, blob in db.execute(query, tuple(topics)):
                kind, msg_type = topics[i]
                msg = deserialize_message(blob, msg_type)
                stamp = msg.header.stamp
                t = stamp.sec * 10**9 + stamp.nanosec
                if kind == 'H':
                    if msg.header.frame_id != 'base_footprint':
                        raise ValueError('Unexpected heading frame')
                    yield t, kind, [yaw(msg.orientation), msg.orientation_covariance[8]]
                    continue
                v = msg.twist.twist
                if kind == 'V':
                    if msg.child_frame_id != 'base_footprint':
                        raise ValueError('Unexpected twist frame')
                    c = msg.twist.covariance
                    yield t, kind, [v.linear.x, v.linear.y, v.angular.z,
                                    *(c[j] for j in (0, 1, 5, 7, 11, 35))]
                    continue
                if msg.header.frame_id != 'map':
                    raise ValueError('Unexpected position frame')
                p, c = msg.pose.pose, msg.pose.covariance
                if kind == 'P':
                    yield t, kind, [p.position.x, p.position.y, c[0], c[1], c[7]]
                else:
                    # Odometry does not expose pose-to-twist covariances or acceleration.
                    yield t, kind, [
                        p.position.x, p.position.y, yaw(p.orientation),
                        v.linear.x, v.linear.y, v.angular.z,
                        c[0], c[1], c[5], 0, 0, 0, c[7], c[11], 0, 0, 0,
                        c[35], 0, 0, 0, .01, 0, 0, .01, 0, .0005,
                    ]
        finally:
            db.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='+', type=Path)
    parser.add_argument('--delay-ms', type=int, help='model antenna feedback with this delay')
    args = parser.parse_args()
    if args.delay_ms is not None and args.delay_ms <= 0:
        parser.error('delay must be positive')
    rows = sorted(inputs(args.paths), key=lambda r: r[0])
    if not {'P', 'S', 'V'} <= {r[1] for r in rows}:
        parser.error('expected global pose, gated velocities and guarded GNSS positions')
    poses = [(t, data) for t, kind, data in rows if kind == 'S']
    start, initial = poses[0]
    times = [t - start for t, _ in poses]
    headings = np.unwrap([data[2] for _, data in poses])
    print(start, 'S', 0, 0, *initial[2:])
    for stamp, kind, values in rows:
        if stamp <= start or kind == 'S':
            continue
        if kind == 'P':
            values[0] -= initial[0]
            values[1] -= initial[1]
            if args.delay_ms and stamp - start > args.delay_ms * 10**6:
                sample = stamp - args.delay_ms * 10**6
                angle = np.interp(sample - start, times, headings)
                kind = 'G'
                values.extend([sample, angle, .66, .20])
        print(stamp, kind, *values)


if __name__ == '__main__':
    main()
