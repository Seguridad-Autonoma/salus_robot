"""Validate the real EKF's absolute position and heading inputs."""
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

from .gnss_recapture_policy import GnssRecapturePolicy, good_fix


def stamp_s(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
        return float("nan")
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GnssRecaptureGuard(Node):
    def __init__(self):
        super().__init__("gnss_recapture_guard")
        self.policy = GnssRecapturePolicy()
        self.estimate = None
        self.fix = None
        self.position_pub = self.create_publisher(Odometry, "/localization/gnss_guarded", 10)
        self.heading_pub = self.create_publisher(Imu, "/localization/heading_guarded", 10)
        self.create_subscription(Odometry, "/odometry/global", self.on_estimate, 10)
        self.create_subscription(NavSatFix, "/salus/gps/fix", self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/gps", self.on_position, 10)
        self.create_subscription(Imu, "/localization/orientation", self.on_heading, 10)

    def on_estimate(self, message):
        if message.header.frame_id == "map":
            self.estimate = message

    def on_fix(self, message):
        self.fix = message
        if not self.fix_is_valid(stamp_s(message)):
            self.policy.invalidate_position()

    def fix_is_valid(self, stamp):
        fix = self.fix
        return (fix is not None and -0.05 <= stamp - stamp_s(fix) <= 0.6
                and fix.status.status >= NavSatStatus.STATUS_FIX
                and good_fix(fix.position_covariance[0], fix.position_covariance[4]))

    def prediction(self, stamp):
        estimate = self.estimate
        if estimate is None or not -0.15 <= stamp - stamp_s(estimate) <= 0.35:
            return None
        return estimate.pose.pose

    def on_position(self, message):
        if message.header.frame_id != "map":
            return
        stamp = stamp_s(message)
        pose = self.prediction(stamp)
        predicted = (pose.position.x, pose.position.y) if pose is not None else None
        p, c = message.pose.pose.position, message.pose.covariance
        correction = self.policy.position(stamp, p.x, p.y, predicted, c[0], c[7])
        if correction is not None:
            p.x, p.y = correction
            self.position_pub.publish(message)

    def on_heading(self, message):
        stamp = stamp_s(message)
        pose = self.prediction(stamp)
        predicted = yaw(pose.orientation) if pose is not None else None
        heading = self.policy.heading(
            yaw(message.orientation), predicted, self.fix_is_valid(stamp))
        if heading is not None:
            q = message.orientation
            q.x = q.y = 0.0
            q.z, q.w = math.sin(heading * 0.5), math.cos(heading * 0.5)
            self.heading_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = GnssRecaptureGuard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
