#!/usr/bin/env python3
"""Compare three isolated robot_localization EKFs on identical synthetic inputs.

Run in the built Humble workspace with ROS_LOCALHOST_ONLY=1 and a dedicated
ROS_DOMAIN_ID. This harness publishes no robot command or TF.
"""
import argparse
import csv
from contextlib import contextmanager
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from robot_localization.srv import SetPose
from sensor_msgs.msg import Imu
import yaml

from salus_localization.gnss_initialization_policy import GnssInitializationPolicy
from salus_localization.gnss_recapture_policy import GnssRecapturePolicy, angle_delta
from salus_localization.gps_course_heading import CourseHeadingEstimator


KINDS = ('direct', 'previous', 'corrected')
LAT, LON = -31.4858037, -64.2410570


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec/1e9


class Fixture(Node):
    def __init__(self):
        super().__init__('gnss_comparison_fixture')
        self.estimates = {}
        self.odom_pub = self.create_publisher(Odometry, '/scenario/odom', 10)
        self.position_pub = {k: self.create_publisher(Odometry, f'/scenario/{k}/gps', 10) for k in KINDS}
        self.heading_pub = {k: self.create_publisher(Imu, f'/scenario/{k}/heading', 10) for k in KINDS}
        self.subscriptions_ = [self.create_subscription(Odometry, f'/scenario/{k}/estimate',
                                lambda msg, key=k: self.estimates.__setitem__(key, msg), 10) for k in KINDS]
        self.pose_clients = {k: self.create_client(SetPose, f'/scenario/{k}/set_pose') for k in KINDS}
        self.previous = GnssRecapturePolicy()
        self.corrected = GnssInitializationPolicy()
        self.course = CourseHeadingEstimator()
        self.rows = []
        self.last_fix_elapsed = -1.0

    def initialize(self, error_deg):
        deadline = time.monotonic()+20
        while time.monotonic() < deadline and not all(c.service_is_ready() for c in self.pose_clients.values()):
            rclpy.spin_once(self, timeout_sec=.1)
        if not all(c.service_is_ready() for c in self.pose_clients.values()):
            raise RuntimeError('EKF set_pose services did not become ready')
        # A discovered service can precede the first EKF update.
        while len(self.estimates) < len(KINDS):
            if time.monotonic() >= deadline:
                raise RuntimeError('Missing EKF output before set_pose')
            seed = Odometry()
            seed.header.stamp = self.get_clock().now().to_msg()
            seed.header.frame_id = 'map'
            seed.child_frame_id = 'base_footprint'
            seed.pose.pose.orientation.w = 1.
            for i in (0, 7, 35):
                seed.twist.covariance[i] = .01
            self.odom_pub.publish(seed)
            rclpy.spin_once(self, timeout_sec=.05)
        requests = []
        for client in self.pose_clients.values():
            request = SetPose.Request()
            request.pose.header.stamp = self.get_clock().now().to_msg()
            request.pose.header.frame_id = 'map'
            request.pose.pose.pose.orientation.z = math.sin(math.radians(error_deg)/2)
            request.pose.pose.pose.orientation.w = math.cos(math.radians(error_deg)/2)
            for i in (0, 7, 14, 21, 28, 35):
                request.pose.pose.covariance[i] = .1
            requests.append(client.call_async(request))
        while not all(f.done() for f in requests) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
        if not all(f.done() and f.exception() is None for f in requests):
            raise RuntimeError('EKF pose initialization failed')

    def step(self, elapsed, velocity, *, speed, heading_delay, curve_duration,
             outage_start, outage_duration, projected_gap):
        now = self.get_clock().now().to_msg()
        now_s = now.sec + now.nanosec/1e9
        distance = max(0., min(15., (elapsed-10)*speed))
        curvature = .15 if curve_duration else 0.
        curved_distance = min(distance, speed * curve_duration)
        truth_yaw = curvature * curved_distance
        remaining = distance - curved_distance
        if curvature:
            x = math.sin(truth_yaw)/curvature + remaining*math.cos(truth_yaw)
            y = (1-math.cos(truth_yaw))/curvature + remaining*math.sin(truth_yaw)
        else:
            x, y = distance, 0.
        turning = velocity > 0 and distance < speed * curve_duration
        yaw_rate = velocity*curvature if turning else 0.
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, 'map', 'base_footprint'
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = velocity
        odom.twist.twist.angular.z = yaw_rate
        odom.twist.covariance[0] = .01
        odom.twist.covariance[7] = .01
        odom.twist.covariance[35] = .01
        self.odom_pub.publish(odom)
        self.course.update_motion(stamp_s=now_s, now_s=now_s, speed_mps=velocity,
                                  steer_deg=5. if turning else 0., valid=True, yaw_rate_rps=yaw_rate)
        if elapsed - self.last_fix_elapsed < .49:
            return
        self.last_fix_elapsed = elapsed
        rtk_fixed = not (outage_start <= elapsed < outage_start + outage_duration)
        projected_available = not (10.0 <= elapsed < 10.0 + projected_gap)
        self.course.add_fix(LAT+y/111320., LON+x/(111320.*math.cos(math.radians(LAT))), now_s, now_s=now_s)
        course = self.course.estimate(now_s=now_s, speed_mps=velocity,
                                      steer_deg=5. if turning else 0.,
                                      steer_valid=True, yaw_rate_rps=yaw_rate)
        for k in KINDS:
            estimate = self.estimates.get(k)
            prediction = None
            predicted_yaw = None
            if estimate is not None and 0 <= now_s-stamp_s(estimate.header) <= .5:
                pose = estimate.pose.pose
                prediction = (pose.position.x, pose.position.y)
                predicted_yaw = yaw(pose.orientation)
            position = (x, y)
            heading_valid = course.valid and rtk_fixed and elapsed >= 10.0 + heading_delay
            heading = course.yaw_rad if heading_valid else None
            reason = 'direct'
            if k == 'previous':
                position = self.previous.position(now_s, x, y, prediction, .01 if rtk_fixed else 10.8, .01 if rtk_fixed else 10.8) if projected_available else None
                if heading is not None:
                    heading = self.previous.heading(heading, predicted_yaw, True)
            elif k == 'corrected':
                if heading is not None:
                    heading = self.corrected.heading(now_s, heading, predicted_yaw, quality=True).value
                if projected_available:
                    result = self.corrected.position(now_s, x, y, prediction, .01, .01, quality=rtk_fixed,
                                                     stationary=velocity == 0.)
                    position, reason = result.value, result.reason
                else:
                    position, reason = None, 'projected_gps_unavailable'
            if not projected_available:
                position = None
            if position is not None:
                msg = Odometry()
                msg.header.stamp, msg.header.frame_id, msg.child_frame_id = now, 'map', 'base_footprint'
                msg.pose.pose.orientation.w = 1.
                msg.pose.pose.position.x, msg.pose.pose.position.y = position
                msg.pose.covariance[0] = msg.pose.covariance[7] = .01 if rtk_fixed else 10.8
                self.position_pub[k].publish(msg)
            if heading is not None:
                msg = Imu()
                msg.header.stamp, msg.header.frame_id = now, 'base_footprint'
                msg.orientation.z, msg.orientation.w = math.sin(heading/2), math.cos(heading/2)
                msg.orientation_covariance[8] = .05
                self.heading_pub[k].publish(msg)
            self.rows.append(dict(t=elapsed, mode=k, gps_x=x, gps_y=y, truth_yaw_deg=math.degrees(truth_yaw), estimated_x=prediction[0] if prediction else '',
                                  estimated_y=prediction[1] if prediction else '',
                                  yaw_deg=math.degrees(predicted_yaw) if predicted_yaw is not None else '',
                                  course_valid=heading_valid, rtk_fixed=rtk_fixed, projected_available=projected_available, position_accepted=position is not None,
                                  heading_accepted=heading is not None, reason=reason,
                                  state=self.corrected.state.value if k == 'corrected' else ''))


@contextmanager
def isolated_filters(initial_yaw):
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or not os.getenv('ROS_DOMAIN_ID'):
        raise SystemExit('Set ROS_LOCALHOST_ONLY=1 and a dedicated ROS_DOMAIN_ID')
    config = yaml.safe_load(Path('src/salus_localization/config/localization_global_real.yaml').read_text())['salus_global_ekf']['ros__parameters']
    processes, logs = [], []
    rclpy.init()
    fixture = Fixture()
    try:
        with tempfile.TemporaryDirectory(prefix='salus-gnss-ekf-') as tmp:
            for kind in KINDS:
                params = dict(config)
                params.update(publish_tf=False, use_sim_time=False, odom0='/scenario/odom',
                              odom1=f'/scenario/{kind}/gps', imu1=f'/scenario/{kind}/heading')
                path = Path(tmp)/f'{kind}.yaml'
                path.write_text(yaml.safe_dump({f'ekf_{kind}': {'ros__parameters': params}}))
                log = open(Path(tmp)/f'{kind}.log', 'w+')
                logs.append(log)
                processes.append(subprocess.Popen(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args',
                    '-r', f'__node:=ekf_{kind}', '-r', f'odometry/filtered:=/scenario/{kind}/estimate',
                    '-r', f'set_pose:=/scenario/{kind}/set_pose', '--params-file', str(path)], stdout=log, stderr=subprocess.STDOUT))
            fixture.initialize(initial_yaw)
            yield fixture, processes
    finally:
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.close()
        fixture.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--yaw-error', type=float, default=180.)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--outage-start', type=float, default=1000.)
    parser.add_argument('--outage-duration', type=float, default=0.)
    parser.add_argument('--projected-gap', type=float, default=0.)
    parser.add_argument('--speed', type=float, default=1.2)
    parser.add_argument('--heading-delay', type=float, default=0.,
                        help='Suppress course output until this many seconds after starting motion')
    parser.add_argument('--curve-duration', type=float, default=0.,
                        help='Initial curve duration in seconds; synthetic curvature 0.15 1/m')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed < 1.2 or not math.isfinite(args.heading_delay) or args.heading_delay < 0 or not math.isfinite(args.curve_duration) or args.curve_duration < 0:
        parser.error('speed must be >= 1.2 m/s and heading delay must be nonnegative')
    with isolated_filters(args.yaw_error) as (fixture, processes):
        started, next_sample = time.monotonic(), time.monotonic()
        motion_end = 10.0 + 15.0/args.speed
        while time.monotonic()-started < motion_end + 3.5:
            elapsed = time.monotonic()-started
            if time.monotonic() >= next_sample:
                fixture.step(elapsed, args.speed if 10 <= elapsed < motion_end else 0.,
                             speed=args.speed, heading_delay=args.heading_delay, curve_duration=args.curve_duration,
                             outage_start=args.outage_start, outage_duration=args.outage_duration,
                             projected_gap=args.projected_gap)
                next_sample += .1
            rclpy.spin_once(fixture, timeout_sec=.01)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('EKF process exited early')
        for kind in KINDS:
            baseline = [r for r in fixture.rows if r['mode'] == kind
                        and 2 <= r['t'] < 10 and r['yaw_deg'] != '']
            if len(baseline) < 10 or any(
                    abs(angle_delta(math.radians(r['yaw_deg']), math.radians(args.yaw_error)))
                    > math.radians(1) for r in baseline):
                raise RuntimeError(f'{kind}: initial yaw not confirmed before motion')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(fixture.rows[0]))
            writer.writeheader()
            writer.writerows(fixture.rows)
        for k in KINDS:
            rows = [r for r in fixture.rows if r['mode'] == k and r['estimated_x'] != '']
            last = rows[-1]
            print(k, 'last x/y/yaw', last['estimated_x'], last['estimated_y'], last['yaw_deg'],
                  'position rejects', sum(not r['position_accepted'] for r in rows), 'state', last['state'])


if __name__ == '__main__':
    main()
