import math
from types import SimpleNamespace

import pytest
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
         rtk_fixed=True, stationary=True, source='NONE', position_first=False):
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
    drive.control_source = source
    drive.steer_valid = source in ('PI', 'RC')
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
        if not position_first:
            node.on_heading(imu)
    gps = Odometry()
    stamp(gps, t)
    gps.header.frame_id = 'map'
    gps.pose.pose.position.x = float(x)
    gps.pose.covariance[0] = gps.pose.covariance[7] = .01
    node.on_position(gps)
    if position_first and measured_heading is not None:
        node.on_heading(imu)
    return gps


def test_final_heading_completes_alignment_without_another_fix():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1., 1.5, 2.):
            feed(node, t)
        for t, first in ((2.5, True), (3., False), (3.5, True)):
            imu = Imu()
            stamp(imu, t)
            node.now = lambda: t
            node.on_imu(imu)
            feed(node, t, measured_heading=0., position_first=first)
        status = {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}
        assert status['state'] == 'TRACKING'
        assert status['route_ready'] == 'True'
        assert len(node.heading_pub.messages) == 3
        assert len(node.position_pub.messages) == 4
    finally:
        node.destroy_node()
        rclpy.shutdown()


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
            feed(node, 1.6+i*.1, x=2., stationary=False)
        assert node.policy.state == State.FAULT
        assert node.pause_pub.messages[-1].data
        values = {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}
        assert values["stationary"] == "False"
        assert not node.relocalize(None, Trigger.Response()).success
        for i in range(10):
            feed(node, 2.6+i*.1, x=2., stationary=True)
        values = {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}
        assert values["stationary"] == "True"
        assert node.relocalize(None, Trigger.Response()).success
        assert node.pause_latched
        assert node.policy.state == State.WAIT_POSITION
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_preserves_alignment_without_altering_position_covariance():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1., 1.1, 1.2, 1.3, 1.4, 1.5):
            feed(node, t, measured_heading=0)
        drive = node.drive
        drive.reverse_requested = True
        node.on_drive(drive)
        assert node.reverse_coasting
        feed(node, 1.6, stationary=False)
        assert node.reverse_coasting and node.reverse is None
        gps = feed(node, 1.7)
        assert not node.reverse_coasting
        assert gps.pose.covariance[0] == .01
        assert node.position_pub.messages[-1].pose.covariance[0] == .01
        assert node.position_pub.messages[-1].pose.covariance[7] == .01
        assert node.policy.route_ready(1.71)
        for t in (2., 2.4, 2.8):
            feed(node, t)
        assert node.position_pub.messages[-1].pose.covariance[0] == .01
        assert not node.pause_pub.messages
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_watchdog_tolerates_one_late_fix_but_cannot_authorize_start_or_fusion():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1., 1.1, 1.2, 1.3, 1.4, 1.5):
            feed(node, t, measured_heading=0)
        node.now = lambda: 2.2
        node.tick()
        assert node.policy.state == State.TRACKING
        assert not node.quality(2.2, 2.2)
        values = {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}
        assert values['route_ready'] == 'False'
        node.now = lambda: 2.6
        stamp(node.estimate, 2.6)
        node.on_estimate(node.estimate)
        node.tick()
        assert node.policy.state == State.DEGRADED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_propagates_only_local_rotation_without_confirming_course():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for t in (1., 1.1, 1.2, 1.3, 1.4, 1.5):
            feed(node, t, predicted_yaw=.6, measured_heading=.6)
        drive = node.drive
        drive.reverse_requested = True
        node.on_drive(drive)
        n = node.policy.accepted_headings
        local = Odometry()
        local.header.frame_id, local.child_frame_id = 'odom', 'base_footprint'
        local.twist.twist.linear.x = -0.4

        def sample(t, angle):
            node.now = lambda: t
            stamp(local, t)
            local.pose.pose.orientation.z = math.sin(angle/2)
            local.pose.pose.orientation.w = math.cos(angle/2)
            node.on_local(local)

        sample(1.51, math.pi-.05)
        sample(1.61, -math.pi+.05)
        heading = node.heading_pub.messages[-1]
        assert math.isclose(heading.orientation.z, math.sin(.7/2))
        assert node.policy.accepted_headings == n
        assert node.policy.route_ready(1.61)
        size = len(node.heading_pub.messages)
        sample(1.62, 0.)  # local reset
        sample(2.2, 0.)   # telemetry expired
        drive.reverse_requested = False
        node.on_drive(drive)
        sample(2.3, 0.)
        assert len(node.heading_pub.messages) == size
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_admission_with_live_imu_and_after_gyro_interruption():
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))

        def observe(t, heading=None):
            node.now = lambda: t
            imu = Imu()
            stamp(imu, t)
            node.on_imu(imu)
            feed(node, t, measured_heading=heading)
            node.publish_state(t+.01)
            return {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}['route_ready']

        for t in (1., 1.1, 1.2, 1.3, 1.4, 1.5):
            observe(t, 0.)
        for i in range(2, 68):
            assert observe(1.+i*.5) == 'True'
        feed(node, 35.)
        feed(node, 35.5)
        assert observe(36.) == 'False'
        for t in (36.1, 36.2, 36.3):
            ready = observe(t, 0.)
        assert ready == 'True'
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("interruption", [None, "early_motion", "rtk", "jump"])
def test_auto_alignment_after_discrepancy_requires_stop_then_manual_course(interruption):
    from salus_interfaces.msg import NavTelemetry
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.mode = 'active'
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for i in range(6):
            feed(node, 1+i*.5, measured_heading=0.)
        assert node.policy.state == State.TRACKING

        def observe(i, moving=False, manual=False, active=False, offset=0., quality=True, jump=0.):
            t = 4.+i*.5
            node.now = lambda: t
            node.on_nav(NavTelemetry(manual_enabled=manual, goal_active=active))
            imu = Imu()
            stamp(imu, t)
            node.on_imu(imu)
            x = 2.63 + jump + max(0, i-33)*.6
            feed(node, t, x=x, predicted_x=x-offset, measured_heading=0. if moving else None,
                 stationary=not moving, rtk_fixed=quality, source='PI')

        for i in range(20):
            observe(i, offset=2.63, active=True)
        assert node.policy.state == State.FAULT
        assert node.pause_latched and not node.auto_alignment
        for i in range(20, 30):
            observe(i, offset=2.63)
        assert node.auto_alignment and node.policy.state == State.WAIT_POSITION
        if interruption:
            count = len(node.position_pub.messages)
            observe(30, moving=interruption == "early_motion", quality=interruption != "rtk")
            if interruption == "jump":
                observe(31, jump=1.)
            assert node.policy.state == State.FAULT
            assert node.pause_latched and not node.auto_alignment
            assert len(node.position_pub.messages) == count
            return
        for i in range(30, 33):
            observe(i, offset=2.63)
        assert not node.policy.position_established
        assert math.isclose(node.position_pub.messages[-1].pose.pose.position.x, 2.63)
        observe(33)
        assert node.policy.position_established and node.pause_latched
        for i in range(34, 37):
            observe(i, moving=True)
        assert not node.policy.heading_established
        for i in range(37, 40):
            observe(i, moving=True, manual=True)
        assert node.policy.state == State.TRACKING
        assert not node.pause_latched and not node.auto_alignment
        assert node.policy.route_ready(node.now())
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_float_course_is_visual_only_and_expires_before_next_fixed():
    from salus_interfaces.msg import NavTelemetry
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.mode = 'active'
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))

        def diagnostic(t):
            node.publish_state(t)
            return {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}

        for i in range(6):
            t = 1+i*.5
            node.now = lambda: t
            node.on_nav(NavTelemetry(manual_enabled=True))
            imu = Imu()
            stamp(imu, t)
            node.on_imu(imu)
            rtk = GnssRtkStatus(fix_quality=GnssRtkStatus.RTK_FLOAT)
            stamp(rtk, t)
            node.on_rtk(rtk)
            drive = DriveTelemetry(fresh=True, speed_valid=True, steer_valid=True,
                                   control_source='PI', speed_mps_measured=1.1)
            drive.stamp = imu.header.stamp
            node.on_drive(drive)
            local = Odometry()
            stamp(local, t)
            local.header.frame_id = 'odom'
            local.child_frame_id = 'base_footprint'
            local.twist.twist.linear.x = 1.1
            node.on_local(local)
            fix = NavSatFix(longitude=i*.55/111320)
            stamp(fix, t)
            node.on_fix(fix)
        values = diagnostic(t)
        assert float(values['visual_course_deg']) == pytest.approx(0.)
        assert values['route_ready'] == values['heading_confirmed'] == 'False'
        assert not node.heading_pub.messages and not node.position_pub.messages
        for j in range(1, 4):
            t = 3.5+j*.25
            node.on_nav(NavTelemetry(manual_enabled=True))
            stamp(imu, t)
            imu.angular_velocity.z = .03
            node.on_imu(imu)
            drive.stamp = imu.header.stamp
            node.on_drive(drive)
            stamp(local, t)
            local.twist.twist.angular.z = .03
            node.on_local(local)
        projected = diagnostic(t)
        assert projected['visual_propagated'] == 'True'
        assert 0.9 < float(projected['visual_course_deg']) < 1.2
        assert projected['route_ready'] == projected['heading_confirmed'] == 'False'
        assert not node.heading_pub.messages and not node.position_pub.messages
        assert diagnostic(t+.6)['visual_course_deg'] == 'None'
        rtk.fix_quality = GnssRtkStatus.RTK_FIXED
        node.on_rtk(rtk)
        assert not node.visual.samples
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('change', ['none', 'motion', 'turn', 'jump', 'stale', 'timeout', 'reverse'])
@pytest.mark.parametrize('enabled', [False, True])
def test_stopped_float_preserves_only_continuous_heading(change, enabled):
    rclpy.init()
    node = GnssInitializationGuard()
    try:
        node.mode = 'active'
        node.float_nav.enabled = enabled
        node.status_pub = Capture()
        for i in range(80):
            t = 1+i/10
            node.now = lambda: t
            imu = Imu()
            stamp(imu, t)
            if change == 'turn' and i == 32:
                imu.angular_velocity.z = .1
            if change != 'stale' or not 30 <= i <= 37:
                node.on_imu(imu)
            fixed = i < 25 or i >= (70 if change == 'timeout' else 45)
            feed(node, t, rtk_fixed=fixed, measured_heading=0. if i < 20 else None,
                 stationary=not (i == 32 and change == 'motion'),
                 x=.3 if i == 45 and change == 'jump' else 0.)
            if change == 'reverse' and i == 32:
                node.drive.reverse_requested = True
                node.on_drive(node.drive)
            node.tick()
            fields = {v.key: v.value for v in node.status_pub.messages[-1].status[0].values}
            if i == 24:
                assert fields['route_ready'] == 'True'
            if 25 <= i < 47:
                assert fields['route_ready'] == 'False'
        assert (fields['route_ready'] == 'True') == (change == 'none')
        assert not node.pause_latched
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('duration,age,projection_first', [
    (45, 1.6, False), (87, 1.6, True), (33, 1.6, True), (6, .1, False), (6, 2.6, True),
])
def test_moving_float_audit_records_publication_or_protective_pause(duration, age, projection_first):
    from rclpy.parameter import Parameter
    from salus_interfaces.msg import NavTelemetry
    rclpy.init()
    node = GnssInitializationGuard(parameter_overrides=[
        Parameter('mode', value='active'), Parameter('allow_float_navigation', value=True)])
    try:
        node.position_pub, node.heading_pub, node.status_pub, node.pause_pub = (Capture() for _ in range(4))
        for i in range(10):
            feed(node, 1.+i*.5, measured_heading=0.)
        assert node.policy.state == State.TRACKING
        node.position_pub.messages.clear()
        node.continuity.last = 5.9
        speed = 1.6
        for i in range(duration*10):
            t = 6.+i/10
            node.now = lambda: t
            x = i/10 * speed
            node.on_nav(NavTelemetry(goal_active=True))
            odom = Odometry()
            stamp(odom, t)
            odom.header.frame_id = 'map'
            odom.pose.pose.position.x = x
            odom.pose.covariance[0] = odom.pose.covariance[7] = .01
            node.on_estimate(odom)
            drive = DriveTelemetry(fresh=True, speed_valid=True, speed_mps_measured=speed)
            drive.stamp = odom.header.stamp
            node.on_drive(drive)
            if not i % 10:
                rtk = GnssRtkStatus()
                stamp(rtk, t)
                rtk.fix_quality = rtk.RTK_FLOAT
                rtk.acquisition_state = rtk.ACQUISITION_RECEIVING
                rtk.delivery_backend = rtk.BACKEND_PIXHAWK_MAVROS
                rtk.delivery_state = rtk.DELIVERY_DELIVERING
                rtk.source_id = 'private'
                rtk.received_count = 10+i
                rtk.corrections_fresh = True
                rtk.correction_age_s = 1.35 if age == 1.6 and i % 20 else age
                node.on_rtk(rtk)
            if not i % 5:
                fix = NavSatFix(longitude=x/111320)
                stamp(fix, t)
                fix.position_covariance[0] = fix.position_covariance[4] = .01
                if projection_first:
                    node.on_position(odom)
                    # Two absent fixes at the end of the longest outage.
                    if duration != 87 or i not in (855, 860):
                        node.on_fix(fix)
                else:
                    node.on_fix(fix)
                    node.on_position(odom)
                if i < 20:
                    assert not node.position_pub.messages
                    assert node.policy.state == State.DEGRADED
                if i == 20 and age < 2.5:
                    assert node.policy.state == State.TRACKING
                    assert len(node.position_pub.messages) == 1
                    assert node.position_pub.messages[0].header.stamp == odom.header.stamp
            node.tick()
            if i == 29 and age == 1.6:
                node.now = lambda: 8.95
                node.tick()
                assert not node.quality(8.95, 8.95)
                assert node.policy.state == State.DEGRADED
                assert not node.policy.route_ready(8.95)
                assert node.continuity.distance > 0.
                assert len(node.position_pub.messages) == 2
            if i == 30 and age == 1.6:
                assert node.policy.state == State.TRACKING
                assert len(node.position_pub.messages) == 3
        rtk = GnssRtkStatus(fix_quality=GnssRtkStatus.RTK_FIXED)
        stamp(rtk, t)
        node.on_rtk(rtk)
        reports = [{v.key: v.value for v in m.status[0].values} for m in node.status_pub.messages]
        events = {r['float_event']: r for r in reports if 'float_event' in r}
        assert 'private' not in str(events)
        assert events['START']['goal_active'] == 'True'
        assert events['END']['rtk_quality'] == '5'
        if age > 2.5:
            assert 'correction_age' in {r['float_reason'] for r in reports}
            assert events['PAUSE']['reason'] == 'dead_reckoning_limit'
            assert events['END']['ever_paused'] == 'True'
            assert not node.position_pub.messages
        else:
            assert 'PAUSE' not in events
            assert node.continuity.distance < 6.
            assert float(events['END']['peak_unverified_m']) < 6.
            assert int(events['END']['goal_positions']) > duration
            assert events['POSITION']['float_positions'] == '1'
            assert node.position_pub.messages[0].pose.covariance[0] == pytest.approx(.1225)
            assert int(events['END']['float_positions']) == len(node.position_pub.messages)
    finally:
        node.destroy_node()
        rclpy.shutdown()
