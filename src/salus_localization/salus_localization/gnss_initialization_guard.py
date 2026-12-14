"""ROS adapter for the GNSS acquisition policy, opt-in only."""
from copy import deepcopy
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .gnss_initialization_policy import GnssInitializationPolicy, State
from .gnss_recapture_guard import stamp_s, yaw
from .gnss_recapture_policy import good_fix


class GnssInitializationGuard(Node):
    def __init__(self):
        super().__init__('gnss_initialization_guard')
        self.declare_parameter('mode', 'shadow')
        self.declare_parameter('rtk_status_wire_type', 'gnss_rtk_status')
        self.mode = str(self.get_parameter('mode').value)
        self.rtk_wire = str(self.get_parameter('rtk_status_wire_type').value)
        if self.mode not in ('shadow', 'active'):
            raise ValueError('guard mode must be shadow or active')
        if self.rtk_wire not in ('gnss_rtk_status', 'legacy_string'):
            raise ValueError('invalid RTK status wire type')
        self.policy = GnssInitializationPolicy()
        self.estimate = self.fix = self.rtk = self.drive = None
        self.rtk_received_at = None
        self.last_clock = None
        self.last_estimate_stamp = None
        self.last_correction = None
        self.pause_latched = False
        self.relocalization_in_progress = False
        self.transitions = 0
        self.recoveries = 0
        self.previous_state = self.policy.state
        self.position_pub = self.create_publisher(Odometry, '/localization/gnss_guarded', 10)
        self.heading_pub = self.create_publisher(Imu, '/localization/heading_guarded', 10)
        self.status_pub = self.create_publisher(DiagnosticArray, '/localization/gnss_guard/status', 10)
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pause_pub = self.create_publisher(Bool, '/localization/gnss_guard/pause_due', durable)
        self.create_subscription(Odometry, '/odometry/global', self.on_estimate, 10)
        self.create_subscription(NavSatFix, '/salus/gps/fix', self.on_fix, qos_profile_sensor_data)
        rtk_type = GnssRtkStatus if self.rtk_wire == 'gnss_rtk_status' else String
        self.create_subscription(rtk_type, '/salus/hardware/gnss_primary/rtk_status', self.on_rtk, 10)
        self.create_subscription(DriveTelemetry, '/controller/drive_telemetry', self.on_drive, 10)
        self.create_subscription(Odometry, '/odometry/gps', self.on_position, 10)
        self.create_subscription(Imu, '/localization/orientation', self.on_heading, 10)
        self.create_service(Trigger, '/localization/gnss_guard/relocalize', self.relocalize)
        self.create_timer(0.2, self.tick)

    def now(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last_clock is not None and now < self.last_clock - 0.05:
            established = self.policy.position_established and self.policy.heading_established
            self.policy.reset()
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
            self.estimate = None
            return
        if self.last_estimate_stamp is not None and stamp <= self.last_estimate_stamp:
            # A delayed DDS packet is not proof that the EKF restarted. A real
            # output interruption is detected by tick; ROS clock jumps by now().
            return
        self.last_estimate_stamp = stamp
        self.estimate = message

    def on_fix(self, msg):
        self.fix = msg

    def on_rtk(self, msg):
        self.rtk = msg
        self.rtk_received_at = self.now()

    def on_drive(self, msg):
        self.drive = msg
        self.policy.check_standstill(self.stationary(self.now()))

    def quality(self, stamp, now):
        fix, rtk = self.fix, self.rtk
        rtk_stamp = (stamp_s(rtk) if rtk is not None and self.rtk_wire == 'gnss_rtk_status'
                     else self.rtk_received_at)
        rtk_fixed = (rtk is not None and
                     (rtk.fix_quality == GnssRtkStatus.RTK_FIXED if self.rtk_wire == 'gnss_rtk_status'
                      else rtk.data.strip().lower().replace('-', '_') in ('rtk_fixed', 'rtk_fix')))
        return bool(fix is not None and rtk is not None
                    and self.fresh(stamp, now, .6)
                    and self.fresh(stamp_s(fix), now, .6)
                    and -0.05 <= stamp-stamp_s(fix) <= .6
                    and rtk_stamp is not None and self.fresh(rtk_stamp, now, 2.5)
                    and rtk_fixed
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

    def on_position(self, message):
        now = self.now()
        stamp = stamp_s(message)
        if not self.fresh(stamp, now, .6):
            self.policy.reject_input('positions', 'stale_or_future_measurement')
            self.publish_state(now)
            return
        pose = self.prediction(stamp, now)
        predicted = None if pose is None else (pose.position.x, pose.position.y)
        p, c = message.pose.pose.position, message.pose.covariance
        quality = message.header.frame_id == 'map' and self.quality(stamp, now)
        result = self.policy.position(stamp, p.x, p.y, predicted, c[0], c[7],
                                      quality=quality, stationary=self.stationary(now))
        if result.accepted:
            out = deepcopy(message)
            out.pose.pose.position.x, out.pose.pose.position.y = result.value
            self.position_pub.publish(out)
            self.last_correction = now
        self.publish_state(now)

    def on_heading(self, message):
        now = self.now()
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
        result = self.policy.heading(stamp, yaw(q), yaw(pose.orientation) if pose else None, quality=valid)
        if result.accepted:
            out = deepcopy(message)
            out.orientation.x = out.orientation.y = 0.0
            out.orientation.z, out.orientation.w = math.sin(result.value/2), math.cos(result.value/2)
            self.heading_pub.publish(out)
            self.last_correction = now
        self.publish_state(now)

    def relocalize(self, request, response):
        now = self.now()
        response.success = (self.mode == 'active' and self.pause_latched
                            and self.policy.authorize_relocalization(
                                now=now, stationary=self.stationary(now), quality=self.quality(now, now)))
        if response.success:
            self.relocalization_in_progress = True
        response.message = ('Relocalization started; mission remains paused' if response.success
                            else 'Requires active fault, fresh RTK and ten coherent stopped fixes')
        return response

    def tick(self):
        now = self.now()
        estimate_fresh = (self.last_estimate_stamp is not None
                          and self.fresh(self.last_estimate_stamp, now, 1.0))
        self.policy.observe_health(now, stationary=self.stationary(now),
                                   quality=self.quality(now, now), estimate_fresh=estimate_fresh)
        if not estimate_fresh:
            self.estimate = None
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
            self.pause_latched = True
            self.relocalization_in_progress = False
        if (self.mode == 'active' and self.pause_latched and self.relocalization_in_progress
                and p.state == State.TRACKING):
            self.pause_latched = False
            self.relocalization_in_progress = False
        if self.mode == 'active' and (self.pause_latched or p.state == State.TRACKING):
            self.pause_pub.publish(Bool(data=self.pause_latched))
        values = {
            'mode': self.mode, 'state': p.state.value,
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
