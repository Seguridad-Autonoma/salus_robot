"""Estimate curvature in inverse metres on the pruned local Nav2 plan."""
import math


def estimate(points):
    points = iter(points)
    previous = next(points, None)
    if previous is None:
        return None
    samples = []
    distance = 0.0
    for point in points:
        length = math.dist(previous, point)
        if not math.isfinite(length):
            return None
        target = 0.5 + 1.5 * len(samples)
        while length and target <= distance + length:
            fraction = (target - distance) / length
            samples.append(complex(*previous) + fraction * (complex(*point) - complex(*previous)))
            if len(samples) == 4:
                break
            target += 1.5
        if len(samples) == 4:
            break
        distance += length
        previous = point
    values = []
    for a, b, c in zip(samples, samples[1:], samples[2:]):
        denominator = abs(b - a) * abs(c - b) * abs(c - a)
        if denominator > 1e-6:
            values.append(2 * abs(((b - a).conjugate() * (c - a)).imag) / denominator)
    return max(values, default=None)


def adjustment(curvature):
    def ramp(x):
        t = min(1.0, max(0.0, x))
        return t * t * (3 - 2 * t)

    if not math.isfinite(curvature) or curvature < 0:
        raise ValueError("invalid plan curvature")
    extra = round(41 * (1 - ramp((curvature - 0.012) / 0.038)))
    threshold = round(50 * ramp((curvature - 0.065) / 0.065))
    return 128 + 41 - extra + threshold


WINDOWS_MS = (150, 250, 350, 400)


class PlanFilter:
    def __init__(self, window_ms=150):
        if window_ms not in WINDOWS_MS:
            raise ValueError("unsupported plan validity window")
        self.window = window_ms / 1000
        self.last = None
        self.filtered = 0.05
        self.stamp = None

    def update(self, points, now, stamp, age, frame):
        if (frame != "base_footprint" or not math.isfinite(age)
                or not math.isfinite(now) or (self.last is not None and now < self.last)):
            self.last = None
            return "invalid"
        # Ignore late or repeated data without extending the last accepted deadline.
        if self.stamp is not None and stamp <= self.stamp:
            return "duplicate_or_old"
        if not 0 <= age <= self.window:
            return "outside_window"
        curvature = estimate(points)
        if curvature is None or not math.isfinite(curvature):
            self.last = None
            return "geometry"
        if self.last is None or now - self.last + self.age > self.window:
            self.filtered = curvature
        else:
            gain = 1 - math.exp(-(now - self.last) / 0.18)
            self.filtered += gain * (curvature - self.filtered)
        self.last = now
        self.stamp = stamp
        self.age = age
        return "accepted"

    def code(self, now):
        if (self.last is None or now < self.last or now - self.last + self.age > self.window
                or not math.isfinite(now)):
            raise RuntimeError("missing, invalid or stale local plan")
        return adjustment(self.filtered)


class TrialPlan:
    """Only plan gaps are recoverable. The owner enforces all other interlocks."""

    PAUSE = 255

    def __init__(self, window_ms=400):
        self.plan = PlanFilter(window_ms)
        self.paused_at = None
        self.fresh = 0
        self.started = False
        self.recoveries = 0

    def update(self, points, now, stamp, age, frame):
        result = self.plan.update(points, now, stamp, age, frame)
        if self.paused_at is not None:
            if result == "accepted" and now - age > self.paused_at:
                self.fresh += 1
            elif result != "duplicate_or_old":
                self.fresh = 0
        return result

    def code(self, now):
        try:
            code = self.plan.code(now)
        except RuntimeError:
            if not self.started:
                raise
            if self.paused_at is None:
                self.paused_at = now
            self.fresh = 0
            return self.PAUSE
        if self.paused_at is not None:
            if self.fresh < 2:
                return self.PAUSE
            self.paused_at = None
            self.recoveries += 1
        self.started = True
        return code
