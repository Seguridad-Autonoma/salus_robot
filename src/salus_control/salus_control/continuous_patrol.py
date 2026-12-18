"""Keep a supervised preference across normal stops, never a motion command."""
import math


class ContinuousPatrol:
    def __init__(self, mission):
        if not mission:
            raise RuntimeError("active patrol required")
        self.mission = mission
        self.event = None
        self.stopping = self.zero = self.completed = self.failed = False
        self.forward = self.braking = False
        self.navigating = self.moving = False
        self.last = {}
        self.since = None
        self.plans = 0

    def reset_window(self):
        self.since = None
        self.plans = 0

    def sample(self, name, now, limit):
        if not 0 <= now - self.last.get(name, now) <= limit:
            self.failed = True
        self.last[name] = now

    def link(self, now, telemetry):
        self.sample("link", now, .4)
        if (not telemetry or not telemetry.get("pi_fresh") or telemetry.get("estop_active", True)
                or telemetry.get("failsafe_active", True)):
            self.failed = True

    def drive(self, now, m):
        self.sample("drive", now, .4)
        # A completed goal can leave the controller idle until Nav2 starts
        # its next segment. No arm is allowed while the source is idle.
        authority = m.drive_enabled and m.control_source == "PI"
        idle = self.completed and self.zero and m.control_source in ("NONE", "PI")
        if (not m.ready or not m.fresh or not m.speed_valid or m.estop or m.reverse_requested
                or not (authority or idle)
                or not math.isfinite(m.speed_mps_measured)
                or (self.stopping and not m.steer_valid)):
            self.failed = True
        self.braking = bool(m.brake_applied_pct)
        self.moving = authority and m.speed_mps_measured > 0 and m.steer_valid
        if self.braking or not self.moving:
            self.reset_window()

    def navigation(self, now, m):
        self.sample("nav", now, .5)
        if m.manual_enabled or m.collision_stop_active or m.failure_code:
            self.failed = True
        if not m.goal_active:
            if m.nav_result_status != 4 or m.auto_mode != "safety_arbitration":
                self.failed = True
            self.completed = self.stopping = True
            self.reset_window()
        elif (m.active_action != "NavigateThroughPoses" or m.auto_mode != "navigation"
              or (self.event is not None and self.event != m.nav_result_event_id)):
            self.failed = True
        self.event = m.nav_result_event_id
        self.navigating = m.goal_active and m.cmd_vel_safe_fresh
        if not self.navigating:
            self.reset_window()

    def command(self, now, m):
        x = m.twist.linear.x
        if (m.brake_pct or not math.isfinite(x) or not math.isfinite(m.twist.angular.z)
                or x < 0 or (m.source != 1 and not (
                    m.source == 3 and x == 0 and self.completed))):
            self.failed = True
        if x == 0:
            self.stopping = self.zero = True
        if now - self.last.get("command", now) > .2 or x < .65 or abs(m.twist.angular.z) > .16:
            self.reset_window()
        self.forward = x >= .65 and abs(m.twist.angular.z) <= .16
        self.last["command"] = now

    def plan(self, result, stamp):
        if self.since is not None and result == "accepted" and stamp > self.since:
            self.plans += 1
        elif result not in ("accepted", "duplicate_or_old"):
            self.plans = 0

    def check(self, now):
        if (self.failed or now - self.last.get("link", -math.inf) > .4
                or now - self.last.get("drive", -math.inf) > .4
                or now - self.last.get("nav", -math.inf) > .5):
            raise RuntimeError("continuous patrol safety veto")

    def ready(self, now):
        self.check(now)
        if (not self.zero or not self.forward or not self.moving
                or not self.navigating or self.braking
                or now - self.last["command"] > .2 or "drive" not in self.last):
            self.reset_window()
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= 1.2 and self.plans >= 2

    def validate(self, mission, token, state):
        expected = dict(mode=0, reason=5, token=(token + 1) & 0xffffffff or 1, version=4)
        if self.failed or mission != self.mission or state != expected:
            raise RuntimeError("normal stop or patrol identity not confirmed")


def loop_identity(m, expected):
    """Never switch from a supervised standalone loop to a different mission."""
    if (not expected or not m or not m.ok or m.error or not m.active or not m.loop
            or m.paused or m.parent_patrol_id or m.status != "ACTIVE" or m.action_active
            or m.blocked_reason_code or m.low_battery_active or m.return_home_requested
            or m.return_home_active or m.mission_id != expected):
        raise RuntimeError("active standalone loop not confirmed")
    return "loop:" + m.mission_id
