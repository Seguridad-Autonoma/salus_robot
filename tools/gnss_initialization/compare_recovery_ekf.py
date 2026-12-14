#!/usr/bin/env python3
"""Compare three isolated robot_localization EKFs on identical synthetic inputs.

Run in the built Humble workspace with ROS_LOCALHOST_ONLY=1 and a dedicated
ROS_DOMAIN_ID. This harness publishes no robot command or TF.
"""
import argparse
import csv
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
from recovery_variant import limit_with_uncertainty


KINDS = ('direct', 'previous', 'corrected', 'uncertainty')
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
        self.uncertainty = GnssInitializationPolicy()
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

    def step(self, elapsed, velocity, *, outage_start, outage_duration, projected_gap, offset_start, offset_duration, offset_m):
        now = self.get_clock().now().to_msg()
        now_s = now.sec + now.nanosec/1e9
        x = max(0., min(15., (elapsed-10)*1.2))
        true_x = x
        x += offset_m if offset_start <= elapsed < offset_start + offset_duration else 0.
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, 'map', 'base_footprint'
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = velocity
        odom.twist.covariance[0] = .01
        odom.twist.covariance[7] = .01
        odom.twist.covariance[35] = .01
        self.odom_pub.publish(odom)
        self.course.update_motion(stamp_s=now_s, now_s=now_s, speed_mps=velocity,
                                  steer_deg=0., valid=True, yaw_rate_rps=0.)
        if elapsed - self.last_fix_elapsed < .49:
            return
        self.last_fix_elapsed = elapsed
        rtk_fixed = not (outage_start <= elapsed < outage_start + outage_duration)
        projected_available = not (10.0 <= elapsed < 10.0 + projected_gap)
        self.course.add_fix(LAT, LON+x/(111320.*math.cos(math.radians(LAT))), now_s, now_s=now_s)
        course = self.course.estimate(now_s=now_s, speed_mps=velocity, steer_deg=0.,
                                      steer_valid=True, yaw_rate_rps=0.)
        for k in KINDS:
            estimate = self.estimates.get(k)
            prediction = None
            predicted_yaw = None
            if estimate is not None and 0 <= now_s-stamp_s(estimate.header) <= .5:
                pose = estimate.pose.pose
                prediction = (pose.position.x, pose.position.y)
                predicted_yaw = yaw(pose.orientation)
            position = (x, 0.)
            heading = course.yaw_rad if course.valid and rtk_fixed else None
            reason = 'direct'
            output_covariance = (.01, 0., 0., .01)
            if k == 'previous':
                position = self.previous.position(now_s, x, 0., prediction, .01 if rtk_fixed else 10.8, .01 if rtk_fixed else 10.8) if projected_available else None
                if heading is not None:
                    heading = self.previous.heading(heading, predicted_yaw, True)
            elif k in ('corrected', 'uncertainty'):
                policy = self.corrected if k == 'corrected' else self.uncertainty
                if heading is not None:
                    heading = policy.heading(now_s, heading, predicted_yaw, quality=True).value
                if projected_available:
                    result = policy.position(now_s, x, 0., prediction, .01, .01, quality=rtk_fixed,
                                             stationary=velocity == 0.)
                    position, reason = result.value, result.reason
                    if k == 'uncertainty' and reason == 'limited_recovery':
                        position, output_covariance = limit_with_uncertainty((x, 0.), prediction, (.01, 0., 0., .01), .5)
                else:
                    position, reason = None, 'projected_gps_unavailable'
            if not projected_available:
                position = None
            if position is not None:
                msg = Odometry()
                msg.header.stamp, msg.header.frame_id, msg.child_frame_id = now, 'map', 'base_footprint'
                msg.pose.pose.orientation.w = 1.
                msg.pose.pose.position.x, msg.pose.pose.position.y = position
                msg.pose.covariance[0] = output_covariance[0] if rtk_fixed else 10.8
                msg.pose.covariance[1] = output_covariance[1]
                msg.pose.covariance[6] = output_covariance[2]
                msg.pose.covariance[7] = output_covariance[3] if rtk_fixed else 10.8
                self.position_pub[k].publish(msg)
            if heading is not None:
                msg = Imu()
                msg.header.stamp, msg.header.frame_id = now, 'base_footprint'
                msg.orientation.z, msg.orientation.w = math.sin(heading/2), math.cos(heading/2)
                msg.orientation_covariance[8] = .05
                self.heading_pub[k].publish(msg)
            self.rows.append(dict(t=elapsed, mode=k, truth_x=true_x, gps_x=x, estimated_x=prediction[0] if prediction else '',
                                  estimated_y=prediction[1] if prediction else '',
                                  yaw_deg=math.degrees(predicted_yaw) if predicted_yaw is not None else '',
                                  course_valid=course.valid and rtk_fixed, rtk_fixed=rtk_fixed, projected_available=projected_available, position_accepted=position is not None,
                                  heading_accepted=heading is not None, reason=reason,
                                  state=(self.corrected if k == 'corrected' else self.uncertainty).state.value if k in ('corrected', 'uncertainty') else ''))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--yaw-error', type=float, default=180.)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--outage-start', type=float, default=1000.)
    parser.add_argument('--outage-duration', type=float, default=0.)
    parser.add_argument('--projected-gap', type=float, default=0.)
    parser.add_argument('--offset-start', type=float, default=18.)
    parser.add_argument('--offset-duration', type=float, default=2.)
    parser.add_argument('--offset-m', type=float, default=2.39)
    args = parser.parse_args()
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
            fixture.initialize(args.yaw_error)
            started, next_sample = time.monotonic(), time.monotonic()
            while time.monotonic()-started < 26.0:
                elapsed = time.monotonic()-started
                if time.monotonic() >= next_sample:
                    fixture.step(elapsed, 1.2 if 10 <= elapsed < 22.5 else 0., outage_start=args.outage_start, outage_duration=args.outage_duration, projected_gap=args.projected_gap, offset_start=args.offset_start, offset_duration=args.offset_duration, offset_m=args.offset_m)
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


if __name__ == '__main__':
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or not os.getenv('ROS_DOMAIN_ID'):
        raise SystemExit('Set ROS_LOCALHOST_ONLY=1 and a dedicated ROS_DOMAIN_ID')
    main()
