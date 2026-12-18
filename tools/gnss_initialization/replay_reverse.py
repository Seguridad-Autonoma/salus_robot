"""Replay a short, heading-free reverse segment on isolated robot_localization EKFs.

Use the private SQLite bag directory, starting five seconds before reverse.
Only publishes estimates and test measurements under /scenario. Recorded GPS
already includes the original projection. This is not a closed-loop road test.
"""
import argparse
from copy import deepcopy
import math
from pathlib import Path
import sqlite3
import time

from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import Imu
from rclpy.serialization import deserialize_message
from salus_interfaces.msg import DriveTelemetry
from salus_localization.gnss_initialization_policy import (
    GnssInitializationPolicy, State,
)
from salus_localization.reverse_heading import ReverseHeading
from compare_ekf_2hz import KINDS, isolated_filters, stamp_s, yaw


def read_window(directory, start, duration):
    samples = []
    for path in sorted(directory.glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True) as db:
            rows = db.execute("""
                SELECT timestamp, name, data FROM messages JOIN topics ON topic_id=topics.id
                WHERE timestamp BETWEEN ? AND ? AND name IN
                ('/odometry/global','/odometry/local_global','/odometry/gps',
                 '/controller/drive_telemetry','/localization/orientation')
                ORDER BY timestamp""", (int(start*1e9), int((start+duration)*1e9)))
            for ns, name, data in rows:
                if name == '/localization/orientation':
                    raise ValueError('This experiment requires a segment without course input')
                cls = DriveTelemetry if name == '/controller/drive_telemetry' else Odometry
                samples.append((ns*1e-9-start, name, deserialize_message(data, cls)))
    return sorted(samples, key=lambda row: row[0])


def replay(samples, start, variance, local_turn=False):
    reference = deepcopy(next(m.pose.pose for _, name, m in samples if name == '/odometry/global'))
    initial = math.degrees(yaw(reference.orientation))
    policies = {k: GnssInitializationPolicy() for k in ('previous', 'corrected')}
    for policy in policies.values():
        policy.state = State.TRACKING
        policy.position_established = policy.heading_established = True
    baseline = []
    reverse_start = None
    tracker = ReverseHeading()
    reverse = False
    with isolated_filters(initial) as (fixture, processes):
        epoch = time.time() + .3
        print('seconds,kind,yaw_deg,position_difference_m')
        for elapsed, name, msg in samples:
            while time.time() < epoch + elapsed:
                rclpy.spin_once(fixture, timeout_sec=.005)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('EKF exited')
            if name == '/controller/drive_telemetry':
                reverse = msg.reverse_requested and msg.fresh
                if not reverse:
                    tracker = ReverseHeading()
                if reverse:
                    reverse_start = reverse_start or elapsed
                    policies['corrected'].observe_reverse(msg.stamp.sec + msg.stamp.nanosec*1e-9)
                continue
            stamp = stamp_s(msg.header)
            shifted = epoch + (stamp-start)
            msg.header.stamp.sec = int(shifted)
            msg.header.stamp.nanosec = int(shifted % 1 * 1e9)
            if name == '/odometry/local_global':
                fixture.odom_pub.publish(msg)
                if reverse and local_turn:
                    local = yaw(msg.pose.pose.orientation)
                    angle = tracker.update(stamp, local, yaw(fixture.estimates['corrected'].pose.pose.orientation))
                    if angle is None or msg.twist.twist.linear.x > .03:
                        continue
                    heading = Imu()
                    heading.header.stamp = msg.header.stamp
                    heading.header.frame_id = 'base_footprint'
                    heading.orientation.z = math.sin(angle/2)
                    heading.orientation.w = math.cos(angle/2)
                    heading.orientation_covariance[8] = .01
                    fixture.heading_pub['corrected'].publish(heading)
                continue
            point = msg.pose.pose.position
            point.x -= reference.position.x
            point.y -= reference.position.y
            for kind in KINDS:
                estimate = fixture.estimates[kind].pose.pose
                pred = estimate.position
                if name == '/odometry/global':
                    angle = math.degrees(yaw(estimate.orientation))
                    if 2 <= elapsed < 4:
                        baseline.append(abs((angle-initial+180) % 360 - 180))
                    print(f'{elapsed:.3f},{kind},{angle:.4f},{math.hypot(point.x-pred.x,point.y-pred.y):.4f}')
                    continue
                out = deepcopy(msg)
                if kind in policies:
                    policy = policies[kind]
                    cov = out.pose.covariance
                    decision = policy.position(stamp, point.x, point.y, (pred.x, pred.y), cov[0], cov[7])
                    if not decision.accepted:
                        continue
                    out.pose.pose.position.x, out.pose.pose.position.y = decision.value
                    if not local_turn and policy.last_reverse_stamp is not None and stamp <= policy.last_reverse_stamp + 1.:
                        for i in (0, 7):
                            cov[i] = max(cov[i], variance)
                fixture.position_pub[kind].publish(out)
    if not reverse_start or reverse_start < 4 or len(baseline) < 30 or max(baseline) > 1:
        raise ValueError('Missing reverse or unstable initial yaw')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--duration', type=float, default=23.)
    parser.add_argument('--variance', type=float, default=4., help='Experimental horizontal floor in m²')
    parser.add_argument('--local-turn', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.variance) or args.variance < 0:
        parser.error('Invalid variance')
    replay(read_window(args.directory, args.start, args.duration), args.start, args.variance, args.local_turn)
