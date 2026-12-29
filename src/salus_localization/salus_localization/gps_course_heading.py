"""GPS course-heading estimator with explicit motion and RTK gates."""
from __future__ import annotations

from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import json
import math
import time
from typing import Deque, Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from .float_navigation import FloatNavigation
from .heading_turn_policy import HeadingTurnPolicy, TurnConfig


@dataclass(frozen=True)
class HeadingEstimate:
    valid: bool
    reason: str
    yaw_rad: Optional[float]
    distance_m: float
    speed_mps: float
    sample_dt_s: Optional[float]


def heading_from_fixes(previous: NavSatFix, current: NavSatFix) -> tuple[float, float]:
    north = (current.latitude - previous.latitude) * 111_320.0
    east = (current.longitude - previous.longitude) * 111_320.0 * math.cos(math.radians(current.latitude))
    return math.atan2(north, east), math.hypot(north, east)


class CourseHeadingEstimator:
    def __init__(self, *, min_distance_m: float = 2.0, min_speed_mps: float = 0.8,
                 max_abs_steer_deg: float = 3.0, max_abs_yaw_rate_rps: float = 0.05,
                 max_fix_age_s: float = 0.5, max_sample_dt_s: float = 2.5,
                 invalid_hold_s: float = 0.8, turn_config: TurnConfig = TurnConfig()) -> None:
        self.min_distance_m, self.min_speed_mps = min_distance_m, min_speed_mps
        self.max_abs_steer_deg, self.max_abs_yaw_rate_rps = max_abs_steer_deg, max_abs_yaw_rate_rps
        self.max_fix_age_s, self.max_sample_dt_s, self.invalid_hold_s = max_fix_age_s, max_sample_dt_s, invalid_hold_s
        self.fixes: Deque[tuple[float, float, float]] = deque()
        self.last_valid: Optional[HeadingEstimate] = None
        self.last_valid_at: Optional[float] = None
        self.turn = HeadingTurnPolicy(turn_config)
        self._generation = 0
        self.fix_rejection = None
        self.last_fix_stamp_s = None

        self.reverse_requested = False
        self.direction_since = None

    def set_direction(self, reverse_requested, stamp_s):
        if reverse_requested != self.reverse_requested:
            self.fixes.clear()
            self.direction_since = stamp_s
            self.reverse_requested = reverse_requested

    def update_motion(self, *, reverse_requested=False, **motion) -> bool:
        self.set_direction(reverse_requested, motion['stamp_s'])
        if (motion['speed_mps'] < 0) != self.reverse_requested:
            self.fixes.clear()
            self.direction_since = motion['stamp_s']
        accepted = self.turn.update(**motion)
        if self.turn.generation != self._generation:
            self.fixes.clear()
            self._generation = self.turn.generation
        return accepted

    def add_fix(self, lat: float, lon: float, stamp_s: float, now_s=None) -> None:
        now_s = stamp_s if now_s is None else now_s
        self.fix_rejection = None
        if not all(math.isfinite(value) for value in (lat, lon, stamp_s, now_s)):
            self.fix_rejection = 'invalid_fix'
        elif not 0 <= now_s-stamp_s <= self.max_fix_age_s:
            self.fix_rejection = 'stale_or_future_fix'
        elif self.direction_since is not None and stamp_s < self.direction_since:
            self.fix_rejection = 'previous_direction_fix'
        elif self.last_fix_stamp_s is not None and stamp_s <= self.last_fix_stamp_s:
            self.fix_rejection = 'non_monotonic_fix'
        else:
            self.last_fix_stamp_s = stamp_s
            if self.turn.state != 'STRONG_TURN':
                self.fixes.append((lat, lon, stamp_s))
        while self.fixes and self.fixes[0][2] < stamp_s - 12.0:
            self.fixes.popleft()

    def estimate(self, *, now_s: float, speed_mps: float, steer_deg: Optional[float],
                 steer_valid: bool, yaw_rate_rps: float) -> HeadingEstimate:
        def invalid(reason: str) -> HeadingEstimate:
            return HeadingEstimate(False, reason, None, 0.0, speed_mps, None)
        if self.fix_rejection:
            return invalid(self.fix_rejection)
        if self.turn.state == 'STRONG_TURN':
            return invalid('strong_turn')
        if self.turn.last_stamp is None or not 0 <= now_s-self.turn.last_stamp <= self.turn.config.max_motion_age_s:
            return invalid('motion_invalid_or_stale')
        if self.turn.reason == 'motion_invalid_or_stale':
            return invalid(self.turn.reason)
        if not self.fixes:
            return invalid("no_fix")
        latest = self.fixes[-1]
        if now_s - latest[2] > self.max_fix_age_s:
            return invalid("stale_fix")
        if not math.isfinite(speed_mps) or abs(speed_mps) < self.min_speed_mps:
            return invalid("speed_below_threshold")
        if (speed_mps < 0) != self.reverse_requested:
            return invalid('direction_mismatch')
        if not steer_valid or steer_deg is None or not math.isfinite(steer_deg):
            return invalid("steer_invalid")
        geometry_rejected = False
        for candidate in reversed(list(self.fixes)[:-1]):
            dt = latest[2] - candidate[2]
            if dt > self.max_sample_dt_s:
                break
            north = (latest[0] - candidate[0]) * 111_320.0
            east = (latest[1] - candidate[1]) * 111_320.0 * math.cos(math.radians(candidate[0]))
            distance = math.hypot(north, east)
            if distance >= self.min_distance_m and not self.turn.window_valid(candidate[2], latest[2]):
                geometry_rejected = True
                continue
            if distance >= self.min_distance_m:
                # A reverse displacement points opposite to the vehicle's +X.
                if self.reverse_requested:
                    north, east = -north, -east
                result = HeadingEstimate(True, "ok", math.atan2(north, east), distance, speed_mps, dt)
                self.turn.state = "NORMAL"
                self.last_valid, self.last_valid_at = result, now_s
                return result
        return invalid("window_excursion_or_coverage" if geometry_rejected else "distance_below_threshold")


def normalize_rtk_status_label(value: str) -> str:
    return "_".join(str(value).strip().lower().replace("-", "_").split())


def rtk_status_allows_heading(
    *,
    wire_type: str,
    require_rtk: bool,
    legacy_status: str,
    fix_quality: Optional[int],
    age_s: Optional[float],
    max_age_s: float,
) -> bool:
    """Return whether the selected RTK wire permits course-over-ground.

    The legacy branch intentionally preserves the simulation contract. The
    typed branch has one authority: a fresh receiver-reported RTK_FIXED value;
    correction acquisition and delivery fields are not inputs to this gate.
    """
    if wire_type == "legacy_string" and not require_rtk:
        return True
    if age_s is None or age_s > max_age_s:
        return False
    if wire_type == "legacy_string":
        return normalize_rtk_status_label(legacy_status) in ("rtk_fixed", "rtk_fix")
    if wire_type == "gnss_rtk_status":
        return fix_quality == GnssRtkStatus.RTK_FIXED
    return False


_RTK_STATUS_WIRE_TYPES = {
    "legacy_string": String,
    "gnss_rtk_status": GnssRtkStatus,
}


def _rtk_status_wire_type(node: Node) -> tuple[str, type]:
    wire_type = str(node.get_parameter("rtk_status_wire_type").value).strip()
    message_type = _RTK_STATUS_WIRE_TYPES.get(wire_type)
    if message_type is None:
        supported = ", ".join(sorted(_RTK_STATUS_WIRE_TYPES))
        raise ValueError(
            f"rtk_status_wire_type must be one of: {supported}; got {wire_type!r}"
        )
    return wire_type, message_type


class GpsCourseHeading(Node):
    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__(
            "gps_course_heading", parameter_overrides=parameter_overrides
        )
        for name, value in {"gps_topic":"/gps/fix", "odom_topic":"/odometry/local", "drive_telemetry_topic":"/controller/drive_telemetry", "rtk_status_topic":"/gps/rtk_status", "rtk_status_wire_type":"legacy_string", "output_topic":"/gps/course_heading", "debug_topic":"/gps/course_heading/debug", "base_frame":"base_footprint", "min_distance_m":2.0, "min_speed_mps":0.8, "max_abs_steer_deg":3.0, "max_abs_yaw_rate_rps":0.05, "max_fix_age_s":0.5, "max_sample_dt_s":2.5, "invalid_hold_s":0.8, "require_rtk":True, "rtk_status_max_age_s":2.5, **{("turn_min_speed_mps" if name == "min_speed_mps" else name): value for name, value in TurnConfig().__dict__.items()}}.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        self._rtk_status_wire_type, self._rtk_message_type = _rtk_status_wire_type(self)
        self.float_nav = FloatNavigation(self.declare_parameter("allow_float_navigation", False).value)
        self.estimator = CourseHeadingEstimator(min_distance_m=float(p("min_distance_m")), min_speed_mps=float(p("min_speed_mps")), max_abs_steer_deg=float(p("max_abs_steer_deg")), max_abs_yaw_rate_rps=float(p("max_abs_yaw_rate_rps")), max_fix_age_s=float(p("max_fix_age_s")), max_sample_dt_s=float(p("max_sample_dt_s")), invalid_hold_s=float(p("invalid_hold_s")), turn_config=TurnConfig(**{name: float(p("turn_min_speed_mps" if name == "min_speed_mps" else name)) for name in TurnConfig().__dict__}))
        self.speed = self.yaw_rate = 0.0
        self.steer: Optional[float] = None
        self.steer_valid = False
        self.drive_stamp_s = None
        self.odom_stamp_s = None
        self.rtk_stamp = self.fixed_since = None
        self.rtk_status = ""
        self.rtk_fix_quality: Optional[int] = None
        self.rtk_at_monotonic: Optional[float] = None
        self.output = self.create_publisher(Imu, str(p("output_topic")), 10)
        self.debug = self.create_publisher(String, str(p("debug_topic")), 10)
        self._pending_output: Optional[Imu] = None
        self._pending_output_stamp_s: Optional[float] = None
        self._delivery_timer = self.create_timer(0.1, self._flush_pending_output)
        self.create_subscription(
            NavSatFix, str(p("gps_topic")), self.on_fix, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, str(p("odom_topic")), self.on_odom, 10)
        self.create_subscription(
            DriveTelemetry, str(p("drive_telemetry_topic")), self.on_drive, 10
        )
        if self._rtk_status_wire_type == "legacy_string":
            self._rtk_subscription = self.create_subscription(
                self._rtk_message_type, str(p("rtk_status_topic")), self.on_rtk, 10
            )
        else:
            self._rtk_subscription = self.create_subscription(
                self._rtk_message_type,
                str(p("rtk_status_topic")),
                self.on_gnss_rtk_status,
                10,
            )
        # Course-over-ground gains new information only when a new GNSS fix
        # arrives. Evaluate on that causal boundary instead of depending on a
        # periodic timer that can be starved by high-rate odometry callbacks.
    
    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def on_fix(self, msg: NavSatFix) -> None:
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        now_s = self.now()
        if self.rtk_fix_quality == GnssRtkStatus.RTK_FLOAT:
            self.float_nav.fix(msg, now_s, self.speed if self.odom_stamp_s is not None
                               and 0 <= now_s-self.odom_stamp_s <= .5 else math.nan)
        self.estimator.add_fix(msg.latitude, msg.longitude, stamp_s, now_s=now_s)
        self.publish(now_s=now_s, output_stamp=msg.header.stamp)

    def on_odom(self, msg: Odometry) -> None:
        self.odom_stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.speed = msg.twist.twist.linear.x
        self.yaw_rate = msg.twist.twist.angular.z
        now = self.now()
        drive_fresh = self.drive_stamp_s is not None and 0 <= now-self.drive_stamp_s <= self.estimator.turn.config.max_motion_age_s
        self.estimator.update_motion(stamp_s=self.odom_stamp_s, now_s=now,
            speed_mps=self.speed, steer_deg=self.steer if self.steer is not None else math.nan,
            valid=self.steer_valid and drive_fresh, yaw_rate_rps=self.yaw_rate,
            reverse_requested=self.estimator.reverse_requested)
        if self.estimator.turn.state == 'STRONG_TURN':
            self._pending_output = None
            self._pending_output_stamp_s = None

    def on_drive(self, msg: DriveTelemetry) -> None:
        stamp = msg.stamp.sec + msg.stamp.nanosec / 1e9
        if not msg.fresh or not 0 <= self.now() - stamp <= self.estimator.turn.config.max_motion_age_s:
            self.steer_valid = False
            self._pending_output = self._pending_output_stamp_s = None
            return
        if msg.reverse_requested != self.estimator.reverse_requested:
            self.estimator.set_direction(msg.reverse_requested, stamp)
            self._pending_output = self._pending_output_stamp_s = None
        self.drive_stamp_s = stamp
        self.steer_valid = bool(msg.fresh and msg.steer_valid)
        self.steer = msg.steer_deg_measured

    def on_rtk(self, msg: String) -> None:
        if self._rtk_status_wire_type != "legacy_string":
            return
        if not self._rtk_gate(self.now())[0]:
            self._discard_course()
        self.rtk_status = msg.data
        self.rtk_at_monotonic = time.monotonic()
        if not self._rtk_gate(self.now())[0]:
            self._discard_course()

    def on_gnss_rtk_status(self, msg: GnssRtkStatus) -> None:
        if self._rtk_status_wire_type != "gnss_rtk_status":
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        now = self.now()
        was_valid = self._rtk_gate(now)[0]
        self.float_nav.observe(msg, now)
        # Only a verified FLOAT renewal can bridge expiry between fixes.
        # Never flush an old pending heading through a renewed gate.
        if not was_valid:
            self._pending_output = self._pending_output_stamp_s = None
        continuous = (was_valid if msg.fix_quality == GnssRtkStatus.RTK_FIXED
                      else self.float_nav.ready(now))
        if not continuous or msg.fix_quality != self.rtk_fix_quality:
            self._discard_course()
            self.fixed_since = stamp
        self.rtk_stamp = stamp
        self.rtk_fix_quality = int(msg.fix_quality)
        self.rtk_at_monotonic = time.monotonic()

    def _discard_course(self):
        self.estimator.fixes.clear()
        self._pending_output = self._pending_output_stamp_s = None

    def _rtk_gate(self, now):
        p = lambda n: self.get_parameter(n).value
        rtk_age_s = (
            None
            if self.rtk_at_monotonic is None
            else max(0.0, time.monotonic() - self.rtk_at_monotonic)
        )
        rtk_valid = rtk_status_allows_heading(
            wire_type=self._rtk_status_wire_type,
            require_rtk=bool(p("require_rtk")),
            legacy_status=self.rtk_status,
            fix_quality=self.rtk_fix_quality,
            age_s=rtk_age_s,
            max_age_s=float(p("rtk_status_max_age_s")),
        )
        if self._rtk_status_wire_type == "gnss_rtk_status":
            if self.rtk_fix_quality == GnssRtkStatus.RTK_FLOAT:
                rtk_valid = self.float_nav.ready(now) and rtk_age_s is not None and rtk_age_s <= 1.5
            rtk_valid = (rtk_valid and self.rtk_stamp is not None and self.rtk_stamp > 0
                         and -.05 <= now-self.rtk_stamp <= float(p("rtk_status_max_age_s")))
        return rtk_valid, rtk_age_s

    def publish(self, *, now_s: Optional[float] = None, output_stamp=None) -> None:
        now = self.now() if now_s is None else float(now_s)
        p = lambda n: self.get_parameter(n).value
        rtk_valid, rtk_age_s = self._rtk_gate(now)
        if not rtk_valid or (self.fixed_since is not None and self.estimator.fixes
                             and self.estimator.fixes[-1][2] < self.fixed_since):
            self._discard_course()
        estimate = (
            self.estimator.estimate(
                now_s=now,
                speed_mps=self.speed,
                steer_deg=self.steer,
                steer_valid=self.steer_valid,
                yaw_rate_rps=self.yaw_rate,
            )
            if rtk_valid
            else HeadingEstimate(
                False,
                "rtk_status_rejected_or_stale",
                None,
                0.0,
                self.speed,
                None,
            )
        )
        debug_payload = {
            "turn_state": self.estimator.turn.state,
            "turn_reason": self.estimator.turn.reason,
            "window_generation": self.estimator.turn.generation,
            "valid": estimate.valid,
            "reason": estimate.reason,
            "distance_m": estimate.distance_m,
            "speed_mps": estimate.speed_mps,
            "reverse_requested": self.estimator.reverse_requested,
            "sample_dt_s": estimate.sample_dt_s,
            "steer_valid": self.steer_valid,
            "steer_deg": self.steer,
            "yaw_rate_rps": self.yaw_rate,
            "rtk_valid": rtk_valid,
            "rtk_age_s": rtk_age_s,
        }
        if estimate.valid and estimate.yaw_rad is not None:
            msg = Imu()
            stamp = (
                self.get_clock().now().to_msg()
                if output_stamp is None
                else output_stamp
            )
            msg.header.stamp.sec = int(stamp.sec)
            msg.header.stamp.nanosec = int(stamp.nanosec)
            msg.header.frame_id = str(p("base_frame"))
            msg.orientation.z = math.sin(estimate.yaw_rad / 2)
            msg.orientation.w = math.cos(estimate.yaw_rad / 2)
            msg.orientation_covariance[8] = (
                0.05 if estimate.reason == "ok" else 0.2
            )
            self._deliver_or_buffer(msg, now_s=now)
        else:
            self._pending_output = None
            self._pending_output_stamp_s = None
        debug_payload["output_subscribers"] = self.output.get_subscription_count()
        debug_payload["pending_output"] = self._pending_output is not None
        self.debug.publish(String(data=json.dumps(debug_payload, sort_keys=True)))

    def _deliver_or_buffer(self, message: Imu, *, now_s: float) -> None:
        if self.output.get_subscription_count() > 0:
            self.output.publish(message)
            self._pending_output = None
            self._pending_output_stamp_s = None
            return
        self._pending_output = deepcopy(message)
        self._pending_output_stamp_s = message.header.stamp.sec + message.header.stamp.nanosec / 1e9

    def _flush_pending_output(self) -> None:
        if not self._rtk_gate(self.now())[0]:
            if self.rtk_fix_quality == GnssRtkStatus.RTK_FLOAT and self.float_nav.enabled:
                # The next status or fix rechecks continuity before any use.
                self._pending_output = self._pending_output_stamp_s = None
            else:
                self._discard_course()
            return
        if self.estimator.turn.state == 'STRONG_TURN' or self.estimator.turn.reason == 'motion_invalid_or_stale' or self.estimator.turn.last_stamp is None or not 0 <= self.now()-self.estimator.turn.last_stamp <= self.estimator.turn.config.max_motion_age_s:
            self._pending_output = None
            self._pending_output_stamp_s = None
        if self._pending_output is None or self._pending_output_stamp_s is None:
            return
        if self.output.get_subscription_count() <= 0:
            return
        max_age_s = float(self.get_parameter("max_fix_age_s").value)
        if max(0.0, self.now() - self._pending_output_stamp_s) > max_age_s:
            self._pending_output = None
            self._pending_output_stamp_s = None
            return
        self.output.publish(self._pending_output)
        self._pending_output = None
        self._pending_output_stamp_s = None


def main(args=None) -> None:
    rclpy.init(args=args); node = GpsCourseHeading()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.shutdown()
