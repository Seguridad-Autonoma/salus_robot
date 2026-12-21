"""Observation only. Preserve the original FIXED trajectory across FLOAT renewals."""

from collections import deque
from dataclasses import replace

import numpy as np

from .float_position import FloatPosition


class Continuation(FloatPosition):
    def fixed(self, stamp, source, count, crc):
        super().fixed(stamp, source, count, crc)
        self.origin = stamp
        self.previous = None
        self.offset = 0j
        self.history = deque(maxlen=24)
        self.rate = np.linspace(-0.0015, 0.0015, 30001)
        self.low = np.full_like(self.rate, -0.0015)
        self.high = -self.low
        self.innovations = deque(maxlen=8)
        self.integral = 0j
        self.misses = np.zeros_like(self.rate, dtype=int)

    def band(self, observed, predicted, bound, lo, hi):
        # Rotate small heading errors by their linear term. At 400 m
        # and 1.5 mrad the second-order term is below half a millimetre.
        delta = observed - predicted
        for y, x in ((delta.real, -predicted.imag), (delta.imag, predicted.real)):
            safe = np.where(abs(x) < 1.0e-9, 1.0e-9, x)
            a, b = (y - bound) / safe, (y + bound) / safe
            lo = np.maximum(lo, np.minimum(a, b))
            hi = np.minimum(hi, np.maximum(a, b))
        return lo, hi

    def with_trace(self, s, trace):
        if self.anchor is None:
            return self.reject("no_fixed_reference")
        age = s.stamp - self.origin
        if (
            trace.stamp is None
            or abs(trace.stamp - s.stamp) > 0.12
            or not 0 < age < 300
            or not s.motion_valid
        ):
            return self.reject("trace_lost", revoke=True)
        point = complex(trace.x, trace.y)
        raw = complex(*s.position)
        if self.previous is None:
            self.previous = point, age
            self.start = point
        prev, t = self.previous
        self.previous = point, age
        self.integral += (point - prev) * np.exp(1j * self.rate * (age + t) / 2)
        z = raw - self.start
        self.history.append((z, self.integral.copy()))

        def mean(n):
            rows = list(self.history)[-n:]
            return sum(r[0] for r in rows) / n, sum(r[1] for r in rows) / n

        # Reject steps promptly. When successive wheel-compensated increments
        # are smooth, tighten the residual limit instead of assuming full scatter.
        self.innovations.append(raw - point)
        bound = 0.054
        if len(self.innovations) == 8:
            curvature = np.max(np.abs(np.diff(self.innovations, n=2)))
            bound = min(bound, 0.012 + 3 * curvature)
        self.low, self.high = self.band(z, self.integral, bound, self.low, self.high)
        if len(self.history) >= 5:
            short, pred = mean(4)
            self.low, self.high = self.band(short, pred, 0.050, self.low, self.high)
            if len(self.history) >= 16:
                a, b = mean(16)
                lo, hi = self.band(a, b, 0.022, self.low, self.high)
                self.misses = np.where(lo > hi, self.misses + 1, 0)
                self.high[self.misses >= 7] = -1.0
            if len(self.history) == 24:
                a, b = mean(24)
                self.low, self.high = self.band(a, b, 0.029, self.low, self.high)
        valid = self.low <= self.high
        if not valid.any():
            return self.reject("trace_discrepancy", revoke=True)
        if valid.sum() < len(valid) * 0.75:
            self.rate, self.integral, self.low, self.high, self.misses = [
                a[valid] for a in (self.rate, self.integral, self.low, self.high, self.misses)
            ]
            self.history = deque(((a, b[valid]) for a, b in self.history), maxlen=24)
            valid = self.low <= self.high
        reference = point
        if len(self.history) >= 5:
            short, pred = mean(4)
            k = np.flatnonzero(valid)[valid.sum() // 2]
            rotation = np.exp(0.5j * (self.low[k] + self.high[k]))
            error = short - pred[k] * rotation
            self.offset = error - (z - self.integral[k] * rotation)
            reference = raw - error
        if self.last_output and s.stamp - self.last_output > 3.0:
            return self.reject("confirmation_expired", revoke=True)
        if self.last_output and self.last_output - self.anchor >= 6:
            self.anchor = self.last_output
        return self.observe(replace(s, reference=(reference.real, reference.imag)))


class FixedCourse:
    # A second heading observation before losing FIXED, using only prior
    # accepted fixes and the intervening measured wheel and gyro stream.
    def __init__(self):
        self.samples = deque()
        self.last = None
        self.angle = 0.0
        self.xy = 0j

    def motion(self, stamp, speed, rate):
        if self.last is not None:
            dt = stamp - self.last
            if not 0 < dt <= 0.15 or speed < 0:
                self.samples.clear()
            else:
                self.angle += rate * dt
                self.xy += speed * dt * np.exp(1j * self.angle)
        self.last = stamp

    def confirm(self, trace, *, xy=None, angle=None):
        xy = self.xy if xy is None else xy
        angle = self.angle if angle is None else angle
        now = trace.stamp
        position = complex(trace.x, trace.y)
        self.samples.append((now, position, xy))
        while now - self.samples[0][0] > 4:
            self.samples.popleft()
        headings = []
        for _, point, motion in self.samples:
            if abs(position - point) >= 3 and abs(xy - motion) >= 3:
                headings.append(angle + np.angle((position - point) / (xy - motion)))
        if len(headings) < 3 or np.ptp(headings) > 0.003:
            return False
        trace.yaw = float(np.median(headings))
        return True
