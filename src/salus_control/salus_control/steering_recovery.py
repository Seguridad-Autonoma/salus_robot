"""Supervised patrol recovery after a positively identified expiry."""
import math
import struct


def expired_reply(raw, token):
    """Match only the v4 rejection for expiration of our previous token."""
    successor = (token + 1) & 0xffffffff or 1
    return raw == struct.pack("<BBBIB", 1, 0, 3, successor, 4)


class PatrolRecovery:
    """Latch unsafe events even between two ROS service responses."""

    def __init__(self):
        self.last_recovery = None
        self.failed = False
        self.mission = None
        self.last = {}
        self.plans = 0
        self.start = None

    def record(self, stream, now, valid):
        # A new valid sample can bridge jitter within one firmware reply
        # period. check() still rejects a current command older than 200 ms.
        limits = {"drive": 0.4, "nav": 0.5, "command": 0.25}
        previous = self.last.get(stream, now)
        if not valid or not 0 <= now - previous <= limits[stream]:
            self.failed = True
        self.last[stream] = now

    def navigation(self, now, msg):
        key = (msg.active_action, msg.nav_result_event_id)
        if self.mission is None:
            self.mission = key
        self.record("nav", now, key == self.mission and msg.goal_active
                    and msg.active_action == "NavigateThroughPoses"
                    and msg.auto_mode == "navigation" and not msg.manual_enabled
                    and not msg.collision_stop_active and msg.cmd_vel_safe_fresh
                    and not msg.failure_code)

    def drive(self, now, msg):
        self.record("drive", now, msg.ready and msg.fresh and msg.steer_valid
                    and msg.speed_valid and msg.drive_enabled and not msg.estop
                    and not msg.reverse_requested and not msg.brake_applied_pct
                    and msg.control_source == "PI" and math.isfinite(msg.steer_deg_measured)
                    and math.isfinite(msg.speed_mps_measured) and msg.speed_mps_measured > 0)

    def command(self, now, msg):
        self.record("command", now, msg.source == 1 and not msg.brake_pct
                    and math.isfinite(msg.twist.linear.x) and msg.twist.linear.x > 0
                    and math.isfinite(msg.twist.angular.z))

    def plan(self, result, stamp):
        if self.start is None:
            return
        if result == "accepted" and stamp > self.start:
            self.plans += 1
        elif result != "duplicate_or_old":
            self.plans = 0

    def check(self, now):
        if (self.failed or len(self.last) != 3 or now - self.last["drive"] > 0.4
                or now - self.last["nav"] > 0.5 or now - self.last["command"] > 0.2):
            raise RuntimeError("patrol continuity not confirmed")

    def begin(self, now):
        self.check(now)
        if self.start is not None or (
            self.last_recovery is not None and now - self.last_recovery < 60.0
        ):
            raise RuntimeError("repeated patrol expiry")
        self.plans = 0
        self.start = now

    def confirmed(self, now):
        self.check(now)
        self.last_recovery = now
        self.start = None

    def verify(self, now):
        self.check(now)
        if self.start is None or not 1.2 <= now - self.start <= 3 or self.plans < 2:
            raise RuntimeError("fresh patrol plan or recovery window not confirmed")


class SensorPause:
    """Hold pulses during an isolated dropout without authorizing a new session."""

    def __init__(self):
        self.since = None
        self.good_since = None
        self.last_stamp = None
        self.goal = None
        self.samples = 0
        self.failed = False

    def drive(self, now, msg):
        safe = (msg.ready and msg.fresh and msg.drive_enabled and not msg.estop
                and not msg.reverse_requested and msg.control_source == "PI"
                and msg.speed_valid and math.isfinite(msg.speed_mps_measured)
                and msg.speed_mps_measured > 0)
        if not safe:
            self.failed = True
        if self.since is None:
            if msg.steer_valid:
                return
            self.since = now
        if now - self.since >= 2:
            self.failed = True
        if not msg.steer_valid or msg.brake_applied_pct or not math.isfinite(
                msg.steer_deg_measured):
            self.good_since = None
            self.samples = 0
            return
        stamp = msg.stamp.sec * 10**9 + msg.stamp.nanosec
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        if self.good_since is None:
            self.good_since = now
        self.samples += 1
        if self.samples >= 3 and now - self.good_since >= .2:
            self.since = None

    def navigation(self, msg):
        key = (msg.active_action, msg.nav_result_event_id)
        if self.goal is None:
            self.goal = key
        if (key != self.goal or not msg.goal_active or msg.manual_enabled
                or msg.collision_stop_active or msg.failure_code):
            self.failed = True

    def command(self, msg):
        if (msg.source != 1 or msg.brake_pct or not math.isfinite(msg.twist.linear.x)
                or msg.twist.linear.x <= 0 or not math.isfinite(msg.twist.angular.z)):
            self.failed = True

    def paused(self, now):
        if self.failed or (self.since is not None and now - self.since >= 2):
            raise RuntimeError("sensor recovery unavailable")
        return self.since is not None
