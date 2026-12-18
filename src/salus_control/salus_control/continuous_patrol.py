"""Keep a supervised preference across normal stops, never a motion command."""
import math
import time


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
        self.veto = None
        self.timing = {}
        self.since = None
        self.plans = 0

    def _capture(self, now, cause, **detail):
        # Snapshot once. Later callbacks and STOP verification can replace
        # timestamps and flags before the controller writes the log.
        if self.veto is not None:
            return
        self.veto = dict(
            cause=cause, monotonic_s=now, wall_s=time.time(), timing=self.timing.copy(),
            age_ms={k: round((now - t) * 1000, 3) for k, t in self.last.items()},
            stopping=self.stopping, zero=self.zero, completed=self.completed,
            moving=self.moving, braking=self.braking, navigating=self.navigating,
            forward=self.forward, plans=self.plans, event=self.event,
            window_ms=None if self.since is None else round((now - self.since) * 1000, 3),
            **detail)

    def _fail(self, now, cause, **detail):
        self.failed = True
        self._capture(now, cause, **detail)

    def reset_window(self):
        self.since = None
        self.plans = 0

    def sample(self, name, now, limit):
        if not 0 <= now - self.last.get(name, now) <= limit:
            self._fail(now, name + ".gap", limit_ms=int(limit * 1000))
        self.last[name] = now

    def link(self, now, telemetry):
        self.sample("link", now, .4)
        if not telemetry:
            self._fail(now, "link.empty")
        elif not telemetry.get("pi_fresh"):
            self._fail(now, "link.pi_stale")
        elif telemetry.get("estop_active", True):
            self._fail(now, "link.estop")
        elif telemetry.get("failsafe_active", True):
            self._fail(now, "link.failsafe")

    def drive(self, now, m):
        self.sample("drive", now, .4)
        # A completed goal can leave the controller idle until Nav2 starts
        # its next segment. No arm is allowed while the source is idle.
        authority = m.drive_enabled and m.control_source == "PI"
        idle = self.completed and self.zero and m.control_source in ("NONE", "PI")
        if not m.ready:
            self._fail(now, "drive.not_ready")
        elif not m.fresh:
            self._fail(now, "drive.not_fresh")
        elif not m.speed_valid:
            self._fail(now, "drive.speed_invalid")
        elif m.estop:
            self._fail(now, "drive.estop")
        elif m.reverse_requested:
            self._fail(now, "drive.reverse")
        elif not (authority or idle):
            self._fail(now, "drive.authority", source=m.control_source, enabled=m.drive_enabled)
        elif not math.isfinite(m.speed_mps_measured):
            self._fail(now, "drive.nonfinite_speed")
        elif self.stopping and not m.steer_valid:
            self._fail(now, "drive.steer_invalid")
        self.braking = bool(m.brake_applied_pct)
        self.moving = authority and m.speed_mps_measured > 0 and m.steer_valid
        if self.braking or not self.moving:
            self.reset_window()

    def navigation(self, now, m):
        self.sample("nav", now, .5)
        if m.manual_enabled:
            self._fail(now, "nav.manual")
        elif m.collision_stop_active:
            self._fail(now, "nav.collision")
        elif m.failure_code:
            self._fail(now, "nav.failure", value=m.failure_code)
        if not m.goal_active:
            if m.nav_result_status != 4 or m.auto_mode != "safety_arbitration":
                self._fail(now, "nav.termination", status=m.nav_result_status, mode=m.auto_mode)
            self.completed = self.stopping = True
            self.reset_window()
        elif m.active_action != "NavigateThroughPoses":
            self._fail(now, "nav.action", value=m.active_action)
        elif m.auto_mode != "navigation":
            self._fail(now, "nav.mode", value=m.auto_mode)
        elif self.event is not None and self.event != m.nav_result_event_id:
            self._fail(now, "nav.event_changed", value=m.nav_result_event_id)
        self.event = m.nav_result_event_id
        self.navigating = m.goal_active and m.cmd_vel_safe_fresh
        if not self.navigating:
            self.reset_window()

    def command(self, now, m):
        x = m.twist.linear.x
        if m.brake_pct:
            self._fail(now, "command.brake", value=m.brake_pct)
        elif not math.isfinite(x) or not math.isfinite(m.twist.angular.z):
            self._fail(now, "command.nonfinite")
        elif x < 0:
            self._fail(now, "command.reverse", value=x)
        elif m.source != 1 and not (m.source == 3 and x == 0 and self.completed):
            self._fail(now, "command.source", value=m.source, speed=x)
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
        if self.failed:
            self._capture(now, "latched")
            raise RuntimeError("continuous patrol safety veto")
        for name, limit in (("link", .4), ("drive", .4), ("nav", .5)):
            if now - self.last.get(name, -math.inf) > limit:
                cause = ".stale" if name in self.last else ".missing"
                self._capture(now, name + cause, limit_ms=int(limit * 1000))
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
            cause = "mission.changed" if mission != self.mission else "stop.state_mismatch"
            self._capture(time.monotonic(), "latched" if self.failed else cause,
                          mismatches=[k for k, v in expected.items()
                                      if (state or {}).get(k) != v])
            raise RuntimeError("normal stop or patrol identity not confirmed")


def loop_identity(m, expected):
    """Never switch from a supervised standalone loop to a different mission."""
    if (not expected or not m or not m.ok or m.error or not m.active or not m.loop
            or m.paused or m.parent_patrol_id or m.status != "ACTIVE" or m.action_active
            or m.blocked_reason_code or m.low_battery_active or m.return_home_requested
            or m.return_home_active or m.mission_id != expected):
        raise RuntimeError("active standalone loop not confirmed")
    return "loop:" + m.mission_id
