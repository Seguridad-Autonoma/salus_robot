import math
from types import SimpleNamespace

import rclpy
from nav_msgs.msg import Odometry
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_srvs.srv import Trigger
from std_msgs.msg import String

from salus_localization.gnss_initialization_guard import GnssInitializationGuard
from salus_localization.gnss_initialization_policy import State


class Capture:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def stamp(message, t):
    time = message.header.stamp
    time.sec = int(t)
    time.nanosec = int(round((t-int(t))*1e9))


def feed(node, t, *, x=0, predicted_x=0, measured_heading=None, predicted_yaw=0,
         rtk_fixed=True, stationary=True):
    node.now = lambda: t
    odom = Odometry()
    stamp(odom, t)
    odom.header.frame_id = 'map'
    odom.pose.pose.position.x = float(predicted_x)
    odom.pose.pose.orientation.z = math.sin(predicted_yaw/2)
    odom.pose.pose.orientation.w = math.cos(predicted_yaw/2)
    node.on_estimate(odom)
    fix = NavSatFix()
    stamp(fix, t)
    fix.latitude, fix.longitude = -31.4, -64.2
    fix.status.status = NavSatStatus.STATUS_FIX
    fix.position_covariance[0] = fix.position_covariance[4] = .01
    node.on_fix(fix)
    rtk = GnssRtkStatus()
    stamp(rtk, t)
    rtk.fix_quality = rtk.RTK_FIXED if rtk_fixed else rtk.RTK_FLOAT
    node.on_rtk(rtk)
    drive = DriveTelemetry()
    drive.stamp.sec, drive.stamp.nanosec = fix.header.stamp.sec, fix.header.stamp.nanosec
    drive.fresh = drive.speed_valid = True
    drive.speed_mps_measured = 0.0 if stationary else 1.2
    node.on_drive(drive)
    if measured_heading is not None:
        imu = Imu()
        stamp(imu, t)
        imu.header.frame_id = 'base_footprint'
        imu.orientation.z = math.sin(measured_heading/2)
        imu.orientation.w = math.cos(measured_heading/2)
        imu.orientation_covariance[8] = .05
        node.on_heading(imu)
    gps = Odometry()
    stamp(gps, t)
    gps.header.frame_id = 'map'
    gps.pose.pose.position.x = float(x)
    gps.pose.covariance[0] = gps.pose.covariance[7] = .01
    node.on_position(gps)
    return gps


def test_adapter_quality_alignment_and_no_input_mutation():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1.0, 1.1, 1.2):
            feed(node, t, predicted_yaw=math.pi)
        assert node.policy.state == State.WAIT_HEADING
        for t in (1.3, 1.4, 1.5):
            feed(node, t, x=4, predicted_x=-4, measured_heading=0, predicted_yaw=math.pi)
        assert len(node.heading_pub.messages) == 3
        assert node.policy.state == State.ALIGNING
        for t in (1.6, 1.7, 1.8):
            feed(node, t, x=4, predicted_x=4, measured_heading=0)
        assert node.policy.state == State.TRACKING
        before = len(node.position_pub.messages)
        feed(node, 1.9, x=4, predicted_x=4, rtk_fixed=False)
        assert node.policy.state == State.DEGRADED
        assert len(node.position_pub.messages) == before
        assert not node.pause_pub.messages  # shadow never commands a stop
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_loss_of_global_estimate_after_tracking_latches_active_fault():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.mode = 'active'
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1., 1.1, 1.2):
            feed(node, t)
        for t in (1.3, 1.4, 1.5):
            feed(node, t, measured_heading=0)
        assert node.policy.state == State.TRACKING
        node.now = lambda: 3.0
        node.tick()
        assert node.policy.state == State.FAULT
        assert node.policy.last_reason == 'estimate_timeout'
        assert node.pause_pub.messages[-1].data
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_future_measurements_do_not_block_later_fresh_measurements():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        feed(node, 1.0)
        node.now = lambda: 1.1
        future = Odometry()
        stamp(future, 100.0)
        future.header.frame_id = 'map'
        node.on_position(future)
        heading = Imu()
        stamp(heading, 100.0)
        node.on_heading(heading)
        assert node.policy.last_position_stamp == 1.0
        assert node.policy.last_heading_stamp is None
        feed(node, 1.1)
        feed(node, 1.2)
        assert node.policy.state == State.WAIT_HEADING
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_simulated_legacy_rtk_requires_a_recent_fixed_status():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.rtk_wire = 'legacy_string'
        node.now = lambda: 10.0
        node.fix = NavSatFix()
        stamp(node.fix, 10.0)
        node.fix.latitude, node.fix.longitude = -31.4, -64.2
        node.fix.status.status = NavSatStatus.STATUS_FIX
        node.fix.position_covariance[0] = node.fix.position_covariance[4] = .01
        node.on_rtk(String(data='RTK_FIXED'))
        assert node.quality(10.0, 10.0)
        node.on_rtk(String(data='RTK_FLOAT'))
        assert not node.quality(10.0, 10.0)
        node.on_rtk(String(data='RTK_FIXED'))
        assert not node.quality(13.0, 13.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_ros_clock_reset_after_tracking_latches_fault_and_clears_samples():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.policy.position_established = node.policy.heading_established = True
        node.policy.state = State.TRACKING
        node.last_clock = 100.0
        node.fix = NavSatFix()
        node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
        assert node.now() == 10.0
        assert node.policy.state == State.FAULT
        assert node.policy.last_reason == 'ros_clock_reset'
        assert node.fix is None
        assert not node.policy.heading_established
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_fault_is_latched_and_relocalization_needs_stopped_fix_history():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.mode = 'active'
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1., 1.1, 1.2):
            feed(node, t)
        for t in (1.3, 1.4, 1.5):
            feed(node, t, measured_heading=0)
        assert node.policy.state == State.TRACKING
        for i in range(10):
            feed(node, 1.6+i*.1, x=3.53, stationary=False)
        assert node.policy.state == State.FAULT
        assert node.pause_pub.messages[-1].data
        assert not node.relocalize(None, Trigger.Response()).success
        for i in range(10):
            feed(node, 2.6+i*.1, x=3.53, stationary=True)
        assert node.relocalize(None, Trigger.Response()).success
        assert node.pause_latched
        assert node.policy.state == State.WAIT_POSITION
    finally:
        node.destroy_node()
        rclpy.shutdown()
