"""Experimental position evidence for a separate EKF. Never grants admission."""
from collections import deque
from dataclasses import dataclass
from itertools import combinations
import math

from .gnss_recapture_policy import good_fix


@dataclass(frozen=True)
class Sample:
    stamp: float
    now: float
    status_stamp: float
    source: str
    count: int
    crc: int
    correction_age: float
    receiving: bool
    position: tuple[float, float]
    reference: tuple[float, float]  # Independent FIXED-only EKF, never the assisted EKF.
    variance: tuple[float, float]
    motion_valid: bool


@dataclass(frozen=True)
class Decision:
    reason: str
    variance: float | None = None

    @property
    def accepted(self):
        return self.variance is not None


class FloatPosition:
    """Limit temporary FLOAT corrections by residual, stability, age and rate."""

    def __init__(self):
        self.window = deque(maxlen=64)
        self.reset()

    def reset(self):
        self.window.clear()
        self.anchor = self.last = self.last_output = None

    def fixed(self, stamp, source, count, crc):
        """Call only after the strict guard accepted a confirmed FIXED reference."""
        self.reset()
        if source and math.isfinite(stamp) and stamp > 0 and count >= 0 and crc >= 0:
            self.anchor = self.last = self.progress = stamp
            self.source, self.count, self.crc = source, count, crc
            self.status_stamp = None

    def reject(self, reason, *, revoke=False):
        self.window.clear()
        if revoke:
            self.reset()
        return Decision(reason)

    def with_trace(self, s: Sample, trace: 'WheelTrace') -> Decision:
        if self.anchor is not None:
            if trace.stamp is None:
                return self.reject('wheel_gap', revoke=True)
            if abs(s.stamp-trace.stamp) > .12:
                # No synchronous comparison. Require a full new cohort of fixes.
                return self.reject('unmatched_wheel')
            if not trace.matches(s.stamp, s.position):
                return self.reject('wheel_discrepancy', revoke=True)
        return self.observe(s)

    def observe(self, s: Sample) -> Decision:
        if self.anchor is None:
            return Decision('no_fixed_reference')
        if not all(map(math.isfinite, (s.now, s.stamp, s.status_stamp, s.correction_age,
                                       *s.position, *s.reference))):
            return self.reject('invalid_data')
        age = s.now-self.anchor
        if not 0 <= age <= 12:
            return self.reject('reference_expired', revoke=True)
        if s.source != self.source or s.crc != self.crc or s.count < self.count:
            return self.reject('correction_stream_changed', revoke=True)
        if not (0 < s.stamp-self.last <= 1. and 0 <= s.now-s.stamp <= .6):
            return self.reject('position_discontinuity', revoke=True)
        self.last = s.stamp
        if (not s.receiving or not 0 <= s.now-s.status_stamp <= 1.5
                or not 0 <= s.correction_age+s.now-s.status_stamp <= 2.5
                or (self.status_stamp is not None and s.status_stamp < self.status_stamp)):
            return self.reject('stale_corrections')
        if s.count > self.count:
            self.progress = s.now
            self.count = s.count
        self.status_stamp = s.status_stamp
        if s.now-self.progress > 2.:
            return self.reject('corrections_stalled')
        if not s.motion_valid or not good_fix(*s.variance):
            return self.reject('invalid_motion_or_noise')
        residual = tuple(a-b for a, b in zip(s.position, s.reference))
        # An immediate offset after FIXED is not plausible accumulated wheel drift.
        # Use measurement time, not transport latency, for the drift allowance.
        radius = min(.35, .08+.03*(s.stamp-self.anchor))
        if math.hypot(*residual) > radius:
            return self.reject('position_discrepancy', revoke=True)
        self.window.append((s.stamp, residual))
        while s.stamp-self.window[0][0] > 2.6:
            self.window.popleft()
        if len(self.window) < 5 or s.stamp-self.window[0][0] < 1.9:
            return Decision('collecting')
        spread = max(math.dist(a, b) for (_, a), (_, b) in combinations(self.window, 2))
        if spread > .12:
            return self.reject('unstable_residual')
        if self.last_output is not None and s.stamp-self.last_output < 1.:
            return Decision('rate_limited')
        self.last_output = s.stamp
        # Adjacent FLOAT fixes can share a bias. Never treat them as centimetric.
        sigma = .35 + .02*age + spread
        return Decision('float_limited', max(sigma**2, *s.variance))


class WheelTrace:
    """Short relative track using measured wheel speed and gyro, without EKF feedback."""

    def __init__(self):
        self.stamp = None

    def start(self, stamp, position, yaw, speed):
        self.stamp = stamp
        self.x, self.y = position
        self.yaw = yaw
        self.speed = speed

    def advance(self, stamp, speed, rate):
        if self.stamp is None:
            return
        dt = stamp-self.stamp
        if (not 0 < dt <= .3 or not 0 <= speed <= 2. or not abs(rate) <= .1
                or not all(map(math.isfinite, (self.speed, self.yaw)))):
            self.stamp = None
            return
        travel = (speed+self.speed)*dt/2
        heading = self.yaw+rate*dt/2
        self.x += travel*math.cos(heading)
        self.y += travel*math.sin(heading)
        self.yaw += rate*dt
        self.stamp = stamp
        self.speed = speed

    def matches(self, stamp, position):
        if self.stamp is None or abs(stamp-self.stamp) > .12:
            return False
        distance = (stamp-self.stamp)*self.speed
        projected = (self.x+distance*math.cos(self.yaw), self.y+distance*math.sin(self.yaw))
        return math.dist(position, projected) <= .10
