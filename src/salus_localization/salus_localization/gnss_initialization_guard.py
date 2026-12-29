"""ROS adapter for the GNSS acquisition policy, opt-in only."""
from copy import deepcopy
import json
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus, NavTelemetry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .gnss_initialization_policy import GnssInitializationPolicy, State, POSITION_REJECTION_M
from .gnss_recapture_guard import stamp_s, yaw
from .gnss_recapture_policy import good_fix
from .reverse_heading import ReverseHeading
from .gnss_continuity import Continuity
from .float_audit import FloatAudit
from .float_navigation import FloatNavigation
from .visual_course import VisualCourse
from .manual_alignment import StoppedFixes, straight_manual


class GnssInitializationGuard(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__('gnss_initialization_guard', parameter_overrides=parameter_overrides)
        self.declare_parameter('mode', 'shadow')
        self.declare_parameter('rtk_status_wire_type', 'gnss_rtk_status')
        self.mode = str(self.get_parameter('mode').value)
        self.rtk_wire = str(self.get_parameter('rtk_status_wire_type').value)
        if self.mode not in ('shadow', 'active'):
            raise ValueError('guard mode must be shadow or active')
        if self.rtk_wire not in ('gnss_rtk_status', 'legacy_string'):
            raise ValueError('invalid RTK status wire type')
        enabled = self.declare_parameter('allow_float_navigation', False).value
        if enabled and (self.mode != 'active' or self.rtk_wire != 'gnss_rtk_status'):
            raise ValueError('FLOAT requires the active typed guard')
        self.float_nav = FloatNavigation(enabled)
        self.pending_float_position = None
        self.audit = FloatAudit()
        self.policy = GnssInitializationPolicy()
        self.continuity = Continuity()
        self.visual = VisualCourse()
        self.estimate = self.fix = self.rtk = self.drive = None
        self.rtk_received_at = None
        self.last_clock = None
        self.reverse_coasting = False
        self.imu_stamp = None
        self.reverse = None
        self.last_estimate_stamp = None
        self.last_correction = None
        self.pause_latched = False
        self.relocalization_in_progress = False
        self.auto_alignment = False
        self.stopped_fixes = StoppedFixes()
        self.alignment_anchor = None
        self.retry_alignment = False
        self.nav = self.nav_at = None
        self.yaw_rate = math.nan
        self.transitions = 0
        self.recoveries = 0
        self.previous_state = self.policy.state
        self.position_pub = self.create_publisher(Odometry, '/localization/gnss_guarded', 10)
        self.heading_pub = self.create_publisher(Imu, '/localization/heading_guarded', 10)
        self.status_pub = self.create_publisher(DiagnosticArray, '/localization/gnss_guard/status', 10)
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pause_pub = self.create_publisher(Bool, '/localization/gnss_guard/pause_due', durable)
        self.create_subscription(Imu, '/salus/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/local_global', self.on_local, 10)
        self.create_subscription(Odometry, '/odometry/global', self.on_estimate, 10)
        self.create_subscription(NavSatFix, '/salus/gps/fix', self.on_fix, qos_profile_sensor_data)
        rtk_type = GnssRtkStatus if self.rtk_wire == 'gnss_rtk_status' else String
        self.create_subscription(rtk_type, '/salus/hardware/gnss_primary/rtk_status', self.on_rtk, 10)
        self.create_subscription(NavTelemetry, '/nav_command_server/telemetry', self.on_nav, 1)
        self.create_subscription(DriveTelemetry, '/controller/drive_telemetry', self.on_drive, 10)
        self.create_subscription(Odometry, '/odometry/gps', self.on_position, 10)
        self.create_subscription(Imu, '/localization/orientation', self.on_heading, 10)
        self.create_service(Trigger, '/localization/gnss_guard/relocalize', self.relocalize)
        self.create_timer(0.2, self.tick)

    def now(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last_clock is not None and now < self.last_clock - 0.05:
            established = self.policy.position_established and self.policy.heading_established
            self.visual.clear()
            self.float_nav = FloatNavigation(self.float_nav.enabled)
            self.pending_float_position = None
            self.audit = FloatAudit()
            self.policy.reset()
            self.continuity = Continuity()
            self.stopped_fixes.samples.clear()
            self.nav = self.nav_at = None
            self.auto_alignment = self.retry_alignment = False
            self.reverse_coasting = False
            self.imu_stamp = None
            self.reverse = None
            self.estimate = self.fix = self.rtk = self.drive = None
            self.rtk_received_at = None
            self.last_estimate_stamp = None
            self.last_correction = None
            if established or self.pause_latched:
                self.policy.fault('ros_clock_reset')
        self.last_clock = now
        return now

    @staticmethod
    def fresh(stamp, now, max_age):
        return math.isfinite(stamp) and stamp > 0 and -0.05 <= now-stamp <= max_age

    def on_estimate(self, message):
        now = self.now()
        stamp = stamp_s(message)
        q = message.pose.pose.orientation
        vals = (message.pose.pose.position.x, message.pose.pose.position.y, q.x, q.y, q.z, q.w)
        covariance = message.pose.covariance
        valid = (message.header.frame_id == 'map' and self.fresh(stamp, now, .5)
                 and all(math.isfinite(v) for v in vals)
                 and all(math.isfinite(covariance[i]) and covariance[i] >= 0 for i in (0, 7, 35))
                 and abs(sum(v*v for v in (q.x, q.y, q.z, q.w))-1) <= 1e-3)
        if not valid:
            self.continuity.anchor = None
            self.estimate = None
            return
        if self.last_estimate_stamp is not None and stamp <= self.last_estimate_stamp:
            # A delayed DDS packet is not proof that the EKF restarted. A real
            # output interruption is detected by tick; ROS clock jumps by now().
            return
        self.last_estimate_stamp = stamp
        self.estimate = message
        self.check_stop(now)

    def on_fix(self, msg):
        self.fix = msg
        now = self.now()
        if self.float_nav.enabled:
            d = self.drive
            valid = (d and d.fresh and d.speed_valid and self.fresh(
                d.stamp.sec+d.stamp.nanosec/1e9, now, .5))
            had_samples = bool(self.float_nav.samples)
            self.float_nav.fix(msg, now, d.speed_mps_measured if valid else math.nan)
            if had_samples and self.float_nav.samples <= 1:
                self.policy.invalidate('float_fix_inconsistent')
            pending = self.pending_float_position
            if pending and stamp_s(msg) >= stamp_s(pending) - .05:
                self.pending_float_position = None
                if abs(stamp_s(msg)-stamp_s(pending)) <= .05:
                    self.on_position(pending)
        if msg.status.status < NavSatStatus.STATUS_FIX or not self.visual_allowed(now):
            self.visual.clear()
            return
        d = self.drive
        self.visual.observe(stamp_s(msg), msg.latitude, msg.longitude,
                            speed=d.speed_mps_measured, steer=d.steer_deg_measured,
                            yaw_rate=self.yaw_rate, manual=self.nav.manual_enabled,
                            source=d.control_source, reverse=d.reverse_requested,
                            age=now-stamp_s(msg))

    def visual_allowed(self, now):
        return (self.mode == 'active' and self.rtk_wire == 'gnss_rtk_status'
                and self.rtk is not None and self.rtk.fix_quality == GnssRtkStatus.RTK_FLOAT
                and self.fresh(stamp_s(self.rtk), now, 2.5)
                and self.idle_navigation(now) and self.drive is not None
                and self.drive.fresh and self.drive.speed_valid and self.drive.steer_valid
                and not self.drive.reverse_requested and not self.reverse_coasting
                and (self.drive.control_source == 'RC'
                     or (self.drive.control_source == 'PI' and self.nav.manual_enabled))
                and self.fresh(self.drive.stamp.sec+self.drive.stamp.nanosec/1e9, now, .5)
                and self.imu_stamp is not None and self.fresh(self.imu_stamp, now, .5)
                and math.isfinite(self.drive.steer_deg_measured)
                and abs(self.drive.steer_deg_measured) <= 8
                and abs(self.yaw_rate) <= .18
                and math.isfinite(self.drive.speed_mps_measured)
                and self.drive.speed_mps_measured >= 0.)

    def check_visual(self, now):
        if self.visual.last_motion and (
                not self.visual_allowed(now)
                or not self.fresh(self.visual.last_motion[0], now, .5)
                or (self.visual.anchor is not None and now-self.visual.anchor > 2.)):
            self.visual.clear()

    def visual_motion(self, msg, now):
        stamp = stamp_s(msg)
        twist = msg.twist.twist
        if (not self.visual_allowed(now) or not self.fresh(stamp, now, .5)
                or msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                or abs(twist.linear.x-self.drive.speed_mps_measured) > .4):
            self.visual.clear()
            return
        self.visual.motion(stamp, twist.linear.x, self.yaw_rate, twist.angular.z)

    def check_stop(self, now):
        if self.continuity.anchor is None:
            return
        pose = self.prediction(now, now)
        xyh = (pose.position.x, pose.position.y, yaw(pose.orientation)) if pose else None
        velocity = self.estimate.twist.twist.linear if pose else None
        quiet = (velocity is not None and math.hypot(velocity.x, velocity.y) <= .03
                 and self.stationary(now) and not self.drive.reverse_requested
                 and not self.reverse_coasting and self.imu_stamp is not None
                 and self.fresh(self.imu_stamp, now, .5) and abs(self.yaw_rate) <= .02)
        self.continuity.check_stop(now, xyh, quiet)

    def on_rtk(self, msg):
        prior = self.rtk
        self.rtk = msg
        self.rtk_received_at = self.now()
        if self.rtk_wire == 'gnss_rtk_status':
            self.float_nav.observe(msg, self.rtk_received_at)
            if self.float_nav.count <= 1:
                self.pending_float_position = None
                if (self.float_nav.enabled and prior and prior.fix_quality == GnssRtkStatus.RTK_FLOAT
                        and msg.fix_quality == GnssRtkStatus.RTK_FLOAT):
                    self.policy.invalidate('float_status_discontinuity')
        self.check_visual(self.rtk_received_at)
        if self.rtk_wire == 'gnss_rtk_status' and (
                (msg.fix_quality != GnssRtkStatus.RTK_FIXED and not self.float_nav.ready(self.rtk_received_at))
                or not self.fresh(stamp_s(msg), self.rtk_received_at, 2.5)):
            now = self.rtk_received_at
            pose = self.prediction(now, now)
            if msg.fix_quality != GnssRtkStatus.RTK_FLOAT or not self.fresh(stamp_s(msg), now, .6):
                self.continuity.anchor = None
            elif (self.policy.route_ready(now) and pose is not None and prior is not None
                  and prior.fix_quality == GnssRtkStatus.RTK_FIXED
                  and self.fresh(stamp_s(prior), now, 2.5) and stamp_s(msg) > stamp_s(prior)):
                self.continuity.anchor = (now, pose.position.x, pose.position.y, yaw(pose.orientation))
                self.check_stop(now)
            if self.policy.state in (State.TRACKING, State.RECOVERING):
                self.policy.invalidate('invalid_quality')
            else:
                self.policy.lose_heading_confirmation()

        # Capture an existing stationary heading before invalidating the pair.
        if self.float_nav.enabled and prior and prior.fix_quality != msg.fix_quality:
            self.policy.invalidate('quality_transition')
        if (self.mode == 'active' and self.rtk_wire == 'gnss_rtk_status'
                and (msg.fix_quality == GnssRtkStatus.RTK_FLOAT
                     or (prior and prior.fix_quality == GnssRtkStatus.RTK_FLOAT))):
            self.publish_state(self.rtk_received_at)

    def on_nav(self, msg):
        self.nav_at = self.now()
        self.nav = msg
        self.check_visual(self.nav_at)

    def goal_active(self, now):
        if self.nav is not None and self.fresh(self.nav_at, now, .5):
            return self.nav.goal_active
        return None

    def idle_navigation(self, now):
        return (self.nav is not None and not self.nav.goal_active
                and self.fresh(self.nav_at, now, .5))

    def manual_straight(self, now):
        d = self.drive
        return (self.idle_navigation(now) and d is not None and d.fresh and d.speed_valid
                and d.steer_valid and not d.reverse_requested and not self.reverse_coasting
                and self.fresh(d.stamp.sec + d.stamp.nanosec / 1e9, now, .5)
                and self.imu_stamp is not None and self.fresh(self.imu_stamp, now, .5)
                and straight_manual(manual=self.nav.manual_enabled, source=d.control_source,
                                    speed=d.speed_mps_measured, steer=d.steer_deg_measured,
                                    yaw_rate=self.yaw_rate))

    def on_drive(self, msg):
        now = self.now()
        self.drive = msg
        self.check_visual(now)
        stamp = msg.stamp.sec + msg.stamp.nanosec / 1e9
        if msg.fresh and msg.reverse_requested and self.fresh(stamp, now, .5):
            self.policy.observe_reverse(stamp)
            self.reverse_coasting = True
            if self.reverse is None:
                self.reverse = ReverseHeading()
        elif msg.fresh and not msg.reverse_requested and self.fresh(stamp, now, .5):
            self.reverse = None
            if self.stationary(now):
                self.reverse_coasting = False
        stopped = self.stationary(now)
        if not stopped or msg.reverse_requested:
            self.stopped_fixes.samples.clear()
        self.policy.check_standstill(stopped)
        self.check_stop(now)

    def on_imu(self, msg):
        now, stamp = self.now(), stamp_s(msg)
        if not self.fresh(stamp, now, .5) or (self.imu_stamp is not None and stamp <= self.imu_stamp):
            return
        if self.imu_stamp is None or stamp - self.imu_stamp > .5:
            self.continuity.anchor = None
        if self.imu_stamp is None or stamp - self.imu_stamp > 1.:
            self.policy.lose_heading_confirmation()
        if not (math.isfinite(msg.angular_velocity.z) and msg.angular_velocity_covariance[0] >= 0):
            self.policy.lose_heading_confirmation()
            self.visual.clear()
            self.imu_stamp = None
            self.continuity.anchor = None
            return
        self.imu_stamp = stamp
        self.yaw_rate = msg.angular_velocity.z
        self.check_stop(now)
        self.check_visual(now)

    def on_local(self, msg):
        """Propagate heading without treating wheel/IMU turns as GNSS evidence."""
        now = self.now()
        self.visual_motion(msg, now)
        if self.reverse is None:
            return
        stamp = stamp_s(msg)
        drive = self.drive
        if (drive is None or not drive.fresh or not drive.reverse_requested
                or not drive.speed_valid or self.pause_latched
                or self.policy.state not in (State.TRACKING, State.RECOVERING)
                or not self.fresh(drive.stamp.sec + drive.stamp.nanosec / 1e9, now, .5)
                or not self.fresh(stamp, now, .25)
                or msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                or not math.isfinite(msg.twist.twist.linear.x) or msg.twist.twist.linear.x > .03):
            return
        q = msg.pose.pose.orientation
        if not math.isclose(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w, 1., abs_tol=1e-3):
            return
        pose = self.prediction(stamp, now)
        if pose is None:
            return
        angle = self.reverse.update(stamp, yaw(q), yaw(pose.orientation))
        if angle is None:
            return
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_footprint'
        out.orientation.z = math.sin(angle/2)
        out.orientation.w = math.cos(angle/2)
        out.orientation_covariance[8] = .01
        self.heading_pub.publish(out)

    def quality(self, stamp, now, *, watchdog=False):
        # At 2 Hz a delayed callback can exceed 600 ms between fixes.
        # Only the periodic liveness check shares the 1 s position timeout.
        fix_limit = 1.0 if watchdog else .6
        fix, rtk = self.fix, self.rtk
        rtk_stamp = (stamp_s(rtk) if rtk is not None and self.rtk_wire == 'gnss_rtk_status'
                     else self.rtk_received_at)
        rtk_fixed = (rtk is not None and
                     (rtk.fix_quality == GnssRtkStatus.RTK_FIXED if self.rtk_wire == 'gnss_rtk_status'
                      else rtk.data.strip().lower().replace('-', '_') in ('rtk_fixed', 'rtk_fix')))
        return bool(fix is not None and rtk is not None
                    and self.fresh(stamp, now, .6)
                    and self.fresh(stamp_s(fix), now, fix_limit)
                    and -0.05 <= stamp-stamp_s(fix) <= fix_limit
                    and rtk_stamp is not None and self.fresh(rtk_stamp, now, 2.5)
                    and (rtk_fixed or self.float_nav.ready(now))
                    and fix.status.status >= NavSatStatus.STATUS_FIX
                    and math.isfinite(fix.latitude) and math.isfinite(fix.longitude)
                    and -90 <= fix.latitude <= 90 and -180 <= fix.longitude <= 180
                    and good_fix(fix.position_covariance[0], fix.position_covariance[4]))

    def stationary(self, now):
        m = self.drive
        if m is None:
            return False
        stamp = m.stamp.sec + m.stamp.nanosec / 1e9
        return bool(self.fresh(stamp, now, .5) and m.fresh and m.speed_valid
                    and math.isfinite(m.speed_mps_measured) and abs(m.speed_mps_measured) <= .03)

    def prediction(self, stamp, now):
        m = self.estimate
        if m is None or not self.fresh(stamp_s(m), now, .5) or not -.15 <= stamp-stamp_s(m) <= .35:
            return None
        return m.pose.pose

    def try_auto_alignment(self, now, stamp, position, valid):
        p = self.policy
        eligible = (self.mode == 'active' and self.pause_latched and p.state == State.FAULT
                    and (self.retry_alignment or p.fault_reason in (
                        'persistent_discrepancy', 'persistent_heading_discrepancy', 'dead_reckoning_limit'))
                    and self.rtk_wire == 'gnss_rtk_status' and valid and p.last_fix is not None
                    and p.last_fix[0] == stamp and self.stationary(now) and not self.reverse_coasting
                    and not self.drive.reverse_requested and self.idle_navigation(now)
                    and self.imu_stamp is not None and self.fresh(self.imu_stamp, now, .5))
        if (self.stopped_fixes.observe(stamp, position.x, position.y, eligible)
                and p.authorize_relocalization(now=now, stationary=True, quality=self.quality(now, now))):
            p.last_reason = 'auto_alignment_stopped'
            self.auto_alignment = self.relocalization_in_progress = True
            self.alignment_anchor = position.x, position.y
            self.stopped_fixes.samples.clear()

    def check_auto_position(self, now, x, y, predicted, valid):
        p = self.policy
        if (not valid or predicted is None or not self.idle_navigation(now)
                or self.reverse_coasting or not all(map(math.isfinite, (x, y)))
                or self.imu_stamp is None or not self.fresh(self.imu_stamp, now, .5)):
            p.fault('relocalization_quality_lost')
        elif not p.position_established:
            if math.dist((x, y), self.alignment_anchor) > .2:
                p.fault('relocalization_discontinuity')
        elif math.dist((x, y), predicted) >= POSITION_REJECTION_M:
            p.fault('persistent_discrepancy')
        elif not self.manual_straight(now):
            p.lose_heading_confirmation()

    def on_position(self, message):
        now = self.now()
        stamp = stamp_s(message)
        if not self.fresh(stamp, now, .6):
            self.stopped_fixes.samples.clear()
            self.policy.reject_input('positions', 'stale_or_future_measurement')
            self.publish_state(now)
            return
        pose = self.prediction(stamp, now)
        predicted = None if pose is None else (pose.position.x, pose.position.y)
        p, c = message.pose.pose.position, message.pose.covariance
        provisional = False
        if self.float_nav.enabled and self.rtk and self.rtk.fix_quality == GnssRtkStatus.RTK_FLOAT:
            # DDS can deliver the projection first. Keep only one pending
            # measurement, never pair a new projection with the previous fix.
            if not self.fix or stamp > stamp_s(self.fix) + .05:
                self.pending_float_position = message
                return
            if not self.float_nav.pair_position(stamp, now):
                self.policy.invalidate('unpaired_float_position')
                self.publish_state(now)
                return
            provisional = not self.float_nav.ready(now)
        quality = message.header.frame_id == 'map' and self.quality(stamp, now)
        # A validated pair can contribute to spatial consistency only.
        # It cannot authorize output, alignment or a continuity reset.
        evidence = provisional and message.header.frame_id == 'map'
        if self.auto_alignment:
            self.check_auto_position(now, p.x, p.y, predicted, quality and good_fix(c[0], c[7]))
        result = self.policy.position(stamp, p.x, p.y, predicted, c[0], c[7],
                                      quality=quality or evidence, stationary=self.stationary(now),
                                      provisional=provisional)
        self.check_stop(now)
        if provisional:
            self.publish_state(now)
            return
        if self.continuity.anchor is not None:
            _, x, y, _ = self.continuity.anchor
            if quality and (not good_fix(c[0], c[7]) or not math.hypot(p.x-x, p.y-y) <= .15):
                self.continuity.anchor = None
            elif (result.accepted and self.policy.state == State.TRACKING
                  and self.rtk.fix_quality == GnssRtkStatus.RTK_FIXED):
                self.policy.route_heading_count = 3
                self.continuity.anchor = None
        self.try_auto_alignment(now, stamp, p, quality and predicted is not None)
        if result.accepted:
            out = deepcopy(message)
            out.pose.pose.position.x, out.pose.pose.position.y = result.value
            floating = self.float_nav.ready(now)
            if floating:
                for index in (0, 7):
                    out.pose.covariance[index] = max(.1225, out.pose.covariance[index])
            self.position_pub.publish(out)
            if floating:
                self.audit.position(self.policy.last_position_error, self.goal_active(now))
            elif (self.audit.start is not None and self.audit.ended is not None
                  and self.audit.return_error is None and self.rtk.fix_quality == GnssRtkStatus.RTK_FIXED
                  and stamp >= self.audit.ended):
                self.audit.return_error = round(self.policy.last_position_error, 3)
            self.last_correction = now
        self.publish_state(now)

    def on_heading(self, message):
        now = self.now()
        if self.reverse is not None:
            self.policy.reject_input('headings', 'reverse_local_heading')
            self.publish_state(now)
            return
        stamp = stamp_s(message)
        if not self.fresh(stamp, now, .6):
            self.policy.reject_input('headings', 'stale_or_future_measurement')
            self.publish_state(now)
            return
        pose = self.prediction(stamp, now)
        q = message.orientation
        values = (q.x, q.y, q.z, q.w, *message.orientation_covariance)
        valid = (message.header.frame_id == 'base_footprint'
                 and all(math.isfinite(v) for v in values)
                 and abs(sum(v*v for v in (q.x, q.y, q.z, q.w))-1) <= 1e-3
                 and message.orientation_covariance[0] >= 0
                 and message.orientation_covariance[4] >= 0
                 and message.orientation_covariance[8] > 0
                 and self.quality(stamp, now))
        if self.auto_alignment and (not self.policy.position_established or not self.manual_straight(now)):
            self.policy.lose_heading_confirmation()
            self.policy.reject_input('headings', 'waiting_for_manual_straight')
            self.publish_state(now)
            return
        result = self.policy.heading(stamp, yaw(q), yaw(pose.orientation) if pose else None, quality=valid)
        if result.accepted:
            out = deepcopy(message)
            out.orientation.x = out.orientation.y = 0.0
            out.orientation.z, out.orientation.w = math.sin(result.value/2), math.cos(result.value/2)
            self.heading_pub.publish(out)
            if self.float_nav.ready(now):
                self.audit.headings += 1
            self.last_correction = now
        self.publish_state(now)

    def relocalize(self, request, response):
        now = self.now()
        response.success = (self.mode == 'active' and self.pause_latched
                            and self.policy.authorize_relocalization(
                                now=now, stationary=self.stationary(now), quality=self.quality(now, now)))
        if response.success:
            self.retry_alignment = False
            self.relocalization_in_progress = True
        response.message = ('Relocalization started; mission remains paused' if response.success
                            else 'Requires active fault, fresh RTK and ten coherent stopped fixes')
        return response

    def tick(self):
        now = self.now()
        estimate_fresh = (self.last_estimate_stamp is not None
                          and self.fresh(self.last_estimate_stamp, now, 1.0))
        self.policy.observe_health(now, stationary=self.stationary(now),
                                   quality=self.quality(now, now, watchdog=not self.policy.relocalizing),
                                   estimate_fresh=estimate_fresh,
                                   awaiting_renewal=self.float_nav.awaiting_renewal(now))
        self.check_stop(now)
        d = self.drive
        speed = None
        if (d and d.fresh and d.speed_valid and math.isfinite(d.speed_mps_measured)
                and self.fresh(d.stamp.sec+d.stamp.nanosec/1e9, now, .5)):
            speed = d.speed_mps_measured
        if speed is not None and self.estimate is not None:
            twist = self.estimate.twist.twist.linear
            predicted_speed = math.hypot(twist.x, twist.y)
            speed = max(abs(speed), predicted_speed) if math.isfinite(predicted_speed) else None
        # Count motion during silent loss before the slower quality watchdog trips.
        stamp = self.policy.last_position_stamp
        trusted = (self.policy.state == State.TRACKING and stamp is not None
                   and self.fresh(stamp, now, .6))
        exhausted = self.continuity.advance(now, speed, trusted)
        if (exhausted and self.policy.heading_established
                and self.policy.state in (State.DEGRADED, State.RECOVERING)
                and not self.idle_navigation(now)
                and not (self.nav is None and d and d.control_source == 'RC' and speed is not None)):
            self.policy.fault('dead_reckoning_limit')
        if not estimate_fresh:
            self.estimate = None
        if self.auto_alignment and (not estimate_fresh or not self.idle_navigation(now)
                                    or not self.quality(now, now)
                                    or self.imu_stamp is None or not self.fresh(self.imu_stamp, now, .5)):
            self.policy.fault('relocalization_quality_lost')
        self.publish_state(now)

    def publish_state(self, now):
        p = self.policy
        if p.state != self.previous_state:
            self.transitions += 1
            if p.state == State.TRACKING and (self.previous_state in (State.RECOVERING, State.DEGRADED)
                                               or self.relocalization_in_progress):
                self.recoveries += 1
            self.get_logger().info(f'GNSS guard {self.previous_state.value} -> {p.state.value}: {p.last_reason}')
            self.previous_state = p.state
        if self.mode == 'active' and p.state == State.FAULT:
            if self.auto_alignment:
                # A failed automatic attempt may retry only after a new stopped window.
                self.retry_alignment = p.fault_reason in (
                    'relocalization_quality_lost', 'relocalization_standstill_lost',
                    'relocalization_discontinuity')
            self.auto_alignment = False
            self.pause_latched = True
            self.relocalization_in_progress = False
        if (self.mode == 'active' and self.pause_latched and self.relocalization_in_progress
                and p.state == State.TRACKING):
            self.auto_alignment = self.retry_alignment = False
            self.pause_latched = False
            self.relocalization_in_progress = False
        if self.mode == 'active' and (self.pause_latched or p.state == State.TRACKING):
            self.pause_pub.publish(Bool(data=self.pause_latched))
        self.check_visual(now)
        values = {
            'float_enabled': self.float_nav.enabled,
            'float_reason': self.float_nav.diagnostic(now),
            'float_navigation': self.float_nav.ready(now),
            'visual_course_deg': self.visual.degrees,
            'visual_propagated': self.visual.anchor is not None and now-self.visual.anchor > .6,
            'heading_confirmed': (p.route_ready(now) and self.quality(now, now)
                                  and self.prediction(now, now) is not None
                                  and self.imu_stamp is not None and self.fresh(self.imu_stamp, now, .5)
                                  and not self.reverse_coasting),
            'mode': self.mode, 'state': p.state.value,
            'unverified_distance_m': self.continuity.distance,
            'unverified_motion_s': self.continuity.moving,
            'stationary': self.stationary(now),
            'auto_alignment': self.auto_alignment,
            'route_ready': (p.route_ready(now) and self.quality(now, now)
                            and self.estimate is not None and not self.pause_latched
                            and self.fresh(stamp_s(self.estimate), now, .5)
                            and self.imu_stamp is not None and self.fresh(self.imu_stamp, now, .5)
                            and not self.reverse_coasting),
            'reverse_requested': self.reverse is not None,
            'waiting_for_reverse_stop': self.reverse_coasting and self.reverse is None,
            'heading_age_s': (now - p.last_accepted_heading
                              if p.last_accepted_heading is not None else None),
            'position_established': p.position_established, 'heading_established': p.heading_established,
            'position_error_m': p.last_position_error,
            'heading_error_deg': math.degrees(p.last_heading_error) if p.last_heading_error is not None else None,
            'rtk_quality': (self.rtk.fix_quality if self.rtk_wire == 'gnss_rtk_status' else self.rtk.data) if self.rtk else None,
            'variance_x_m2': self.fix.position_covariance[0] if self.fix else None,
            'variance_y_m2': self.fix.position_covariance[4] if self.fix else None,
            'accepted_positions': p.accepted_positions, 'rejected_positions': p.rejected_positions,
            'accepted_headings': p.accepted_headings, 'rejected_headings': p.rejected_headings,
            'reason': p.last_reason, 'seconds_since_correction': now-self.last_correction if self.last_correction else None,
            'acquisition_seconds': (p.acquisition_finished or now)-p.acquisition_started if p.acquisition_started else None,
            'coherent_positions': p.coherent_count, 'stationary_positions': p.stationary_count,
            'heading_rejections': p.heading_rejections,
            'discrepant_positions': p.discrepancy_count,
            'transitions': self.transitions, 'recoveries': self.recoveries, 'pause_latched': self.pause_latched,
        }
        if self.mode == 'active' and self.rtk_wire == 'gnss_rtk_status' and self.rtk:
            age = now-stamp_s(self.rtk)
            current = -.05 <= age <= 2.5
            event = self.audit.update(
                now, values,
                floating=current and self.rtk.fix_quality == GnssRtkStatus.RTK_FLOAT,
                fixed=current and self.rtk.fix_quality == GnssRtkStatus.RTK_FIXED)
            if event:
                event.update({
                    'goal_active': self.goal_active(now),
                    'rtk_current': current, 'status_count': self.float_nav.count,
                    'fix_count': self.float_nav.samples,
                    'correction_age_s': round(self.rtk.correction_age_s + max(0., age), 3)
                    if math.isfinite(self.rtk.correction_age_s) else None,
                })
                values.update(event)
                self.get_logger().info('GNSS_FLOAT ' + json.dumps({
                    **event, **{k: values[k] for k in (
                        'state', 'reason', 'rtk_quality', 'route_ready', 'pause_latched',
                        'float_enabled', 'float_navigation', 'float_reason')},
                }, separators=(',', ':')))
        level = DiagnosticStatus.ERROR if p.state == State.FAULT else (DiagnosticStatus.WARN if p.state in (State.DEGRADED, State.RECOVERING) else DiagnosticStatus.OK)
        status = DiagnosticStatus(level=level, name='salus/gnss_guard', message=p.last_reason,
                                  hardware_id='gnss_guard', values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = GnssInitializationGuard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
