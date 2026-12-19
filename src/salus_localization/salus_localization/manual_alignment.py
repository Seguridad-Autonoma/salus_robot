"""Additional evidence for starting recovery without a service call."""
from collections import deque
from math import hypot, isfinite


class StoppedFixes:
    """Only accumulate distinct, recent, spatially stable fixes after a fault."""

    def __init__(self):
        self.samples = deque(maxlen=10)

    def observe(self, stamp, x, y, eligible):
        if not eligible or not all(map(isfinite, (stamp, x, y))):
            self.samples.clear()
            return False
        if self.samples and not 0 < stamp - self.samples[-1][0] <= 1.:
            self.samples.clear()
        self.samples.append((stamp, x, y))
        return len(self.samples) == 10 and all(
            hypot(a - c, b - d) <= .2 for _, a, b in self.samples for _, c, d in self.samples)


def straight_manual(*, manual, source, speed, steer, yaw_rate):
    return ((source == 'RC' or (manual and source == 'PI'))
            and all(map(isfinite, (speed, steer, yaw_rate)))
            and speed >= .8 and abs(steer) <= 3. and abs(yaw_rate) <= .05)
