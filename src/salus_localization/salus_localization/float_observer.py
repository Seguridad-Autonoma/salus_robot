"""Standalone FLOAT observer. Subscriptions only, with local JSON lines on stdout."""

import json
import math
from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix

from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus

from .float_continuation import Continuation, FixedCourse
from .float_position import Decision, Sample, WheelTrace
from .gnss_continuity import Continuity
from .gnss_recapture_guard import stamp_s
from .gnss_recapture_policy import good_fix

INPUTS = {
    "/salus/imu/data": (Imu, "imu"),
    "/controller/drive_telemetry": (DriveTelemetry, "drive"),
    "/odometry/local_global": (Odometry, "local"),
    "/salus/gps/fix": (NavSatFix, "fix"),
    "/salus/hardware/gnss_primary/rtk_status": (GnssRtkStatus, "rtk"),
    "/localization/gnss_guard/status": (DiagnosticArray, "status"),
    "/localization/gnss_guarded": (Odometry, "guarded"),
    "/odometry/gps": (Odometry, "gps"),
}


def fresh(msg, now, limit):
    return msg is not None and 0 < stamp_s(msg) and -0.05 <= now - stamp_s(msg) <= limit


class Observation:
    """Keep estimates and hypothetical travel limits private to this process."""

    def __init__(self):
        self.trust = Continuation()
        self.budget = Continuity()
        self.imu = self.local = self.fix = self.rtk = self.status = None
        self.clock = self.source = None
        self.monitoring = False
        self.clear_motion()

    def clear_motion(self):
        self.trust.reset()
        self.course = FixedCourse()
        self.motion = deque(maxlen=128)
        self.origin = None

    def receive(self, kind, msg, now):
        if self.clock is not None and now < self.clock - 0.05:
            self.clear_motion()
            self.imu = self.local = self.fix = self.rtk = self.status = None
            self.monitoring = False
            self.budget = Continuity()
        self.clock = now
        if kind == "drive":
            self.drive(msg, now)
        elif kind in ("gps", "guarded"):
            return self.position(msg, now, kind == "guarded")
        else:
            if kind == "rtk":
                if msg.source_id != self.source or msg.fix_quality not in (
                    GnssRtkStatus.RTK_FIXED,
                    GnssRtkStatus.RTK_FLOAT,
                ):
                    self.clear_motion()
                self.source = msg.source_id
            setattr(self, kind, msg)
        return None

    def drive(self, msg, now):
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        speed = msg.speed_mps_measured
        if (
            not msg.fresh
            or not msg.speed_valid
            or msg.reverse_requested
            or not 0 <= speed <= 2
            or not -0.05 <= now - stamp <= 0.3
            or not fresh(self.imu, stamp, 0.3)
            or self.imu.angular_velocity_covariance[0] < 0
            or not abs(self.imu.angular_velocity.z) <= 0.1
        ):
            self.clear_motion()
            return
        if self.motion and not 0 < stamp - self.motion[-1][0] <= 0.15:
            self.clear_motion()
        rate = self.imu.angular_velocity.z
        self.course.motion(stamp, speed, rate)
        self.motion.append((stamp, self.course.xy, self.course.angle, speed, rate))

    def ready(self, now):
        if not fresh(self.status, now, 0.6):
            return False
        for status in self.status.status:
            if status.name == "salus/gnss_guard":
                fields = {v.key: v.value for v in status.values}
                try:
                    residual = float(fields.get("position_error_m", "nan"))
                except ValueError:
                    return False
                return (
                    0 <= residual <= 0.2
                    and fields.get("mode") == "active"
                    and fields.get("route_ready") == "True"
                    and fields.get("state") == "TRACKING"
                    and fields.get("pause_latched") == "False"
                )
        return False

    def position(self, msg, now, guarded):
        r = self.rtk
        if not fresh(r, now, 1.5):
            return self.trust.reject("missing_rtk", revoke=True)
        fixed = r.fix_quality == GnssRtkStatus.RTK_FIXED
        if guarded != fixed:
            # Raw FIXED is never evidence of acceptance. Ignore delayed guard outputs.
            return None
        if not fixed and r.fix_quality != GnssRtkStatus.RTK_FLOAT:
            return self.trust.reject("lost_source", revoke=True)
        if not fixed and self.trust.anchor is None:
            return Decision("no_fixed_reference")
        t = stamp_s(msg)
        p, c = msg.pose.pose.position, msg.pose.covariance
        f = self.fix
        if (
            not fresh(msg, now, 0.6)
            or msg.header.frame_id != "map"
            or not math.isfinite(p.x)
            or not math.isfinite(p.y)
            or not good_fix(c[0], c[7])
            or not fresh(f, now, 0.6)
            or abs(stamp_s(f) - t) > 0.1
            or f.status.status < 0
            or not -90 <= f.latitude <= 90
            or not -180 <= f.longitude <= 180
            or not good_fix(f.position_covariance[0], f.position_covariance[4])
        ):
            return self.trust.reject("unmatched_position", revoke=True)
        # Reconstruct motion at measurement time, not the later DDS callback.
        sample = next((m for m in reversed(self.motion) if m[0] <= t), None)
        if not sample or t - sample[0] > 0.12 or not fresh(self.local, now, 0.3):
            return self.trust.reject("unmatched_motion", revoke=True)
        stamp, xy, angle, speed, rate = sample
        local = self.local.twist.twist
        if (
            self.local.header.frame_id != "odom"
            or self.local.child_frame_id != "base_footprint"
            or not abs(local.linear.x - speed) <= 0.25
            or not abs(local.angular.z - rate) <= 0.08
        ):
            return self.trust.reject("motion_conflict", revoke=True)
        angle += rate * (t - stamp)
        xy += speed * (t - stamp) * complex(math.cos(angle), math.sin(angle))
        trace = WheelTrace()
        if fixed:
            # A real guarded FIXED update ends shadow-only dead reckoning,
            # even when we cannot establish another independent course yet.
            self.monitoring = False
            self.budget.advance(now, speed, True)
            if not self.ready(now) or not r.source_id:
                self.clear_motion()
                return Decision("unconfirmed_fixed")
            if self.course.samples and not 0 < t - self.course.samples[-1][0] <= 1.0:
                self.clear_motion()
                return Decision("fixed_gap")
            trace.start(t, (p.x, p.y), 0.0, speed)
            if not self.course.confirm(trace, xy=xy, angle=angle):
                return self.trust.reject("collecting_course", revoke=True)
            self.origin = complex(p.x, p.y), xy, trace.yaw - angle
            self.trust.fixed(t, r.source_id, r.received_count, r.crc_error_count)
            self.monitoring = True
            return Decision("strict_fixed")
        receiving = (
            r.corrections_fresh
            and r.acquisition_state == GnssRtkStatus.ACQUISITION_RECEIVING
            and r.delivery_state == GnssRtkStatus.DELIVERY_DELIVERING
        )
        if not receiving or not 0 <= r.correction_age_s + now - stamp_s(r) <= 2.5:
            return self.trust.reject("stale_corrections", revoke=True)
        point, start, heading = self.origin
        projected = point + (xy - start) * complex(math.cos(heading), math.sin(heading))
        trace.start(t, (projected.real, projected.imag), angle + heading, speed)
        evidence = Sample(
            t,
            now,
            stamp_s(r),
            r.source_id,
            r.received_count,
            r.crc_error_count,
            r.correction_age_s,
            receiving,
            (p.x, p.y),
            (trace.x, trace.y),
            (c[0], c[7]),
            True,
        )
        decision = self.trust.with_trace(evidence, trace)
        if decision.reason == "trace_discrepancy":
            self.monitoring = False
        if decision.accepted:
            self.budget.advance(now, speed, True)
        elif decision.reason in ("corrections_stalled", "stale_corrections", "invalid_data"):
            self.trust.reset()
        return decision


class FloatObserver(Node):
    def __init__(self):
        super().__init__("float_observer", enable_rosout=False, start_parameter_services=False)
        self.state = Observation()
        for topic, (cls, kind) in INPUTS.items():
            self.create_subscription(
                cls, topic, lambda msg, k=kind: self.observe(k, msg), qos_profile_sensor_data
            )
        self.create_timer(0.2, self.tick)

    def observe(self, kind, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        decision = self.state.receive(kind, msg, now)
        if decision is not None:
            self.report(now, decision.reason, decision.accepted)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        state = self.state
        if not state.monitoring:
            return
        speed = state.motion[-1][3] if state.motion and now - state.motion[-1][0] <= 0.5 else None
        if state.budget.advance(now, speed, False):
            self.report(now, "dead_reckoning_limit", False)
            state.monitoring = False
            state.clear_motion()

    def report(self, now, reason, candidate):
        print(
            json.dumps(
                {
                    "stamp": now,
                    "reason": reason,
                    "candidate": candidate,
                    "unverified_m": round(self.state.budget.distance, 3),
                    "would_pause": reason in ("trace_discrepancy", "dead_reckoning_limit"),
                }
            ),
            flush=True,
        )


def main():
    rclpy.init()
    node = FloatObserver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
