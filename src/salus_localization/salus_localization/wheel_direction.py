"""Direction estimate for an unsigned speed sensor, independent of ROS."""
import math


class WheelDirection:
    """Latch the last departure direction until a measured stop.

    A request is only a prior at startup or on departure. A telemetry gap
    cancels evidence of standstill, never authorizes a reversal.
    """

    def __init__(self):
        self.reverse = None
        self.stopped_since = None
        self.last_stamp = None
        self.can_depart = False

    def invalidate(self):
        self.stopped_since = None
        self.last_stamp = None
        self.can_depart = False

    def update(self, stamp, speed, requested_reverse, max_gap):
        if not math.isfinite(stamp) or stamp <= 0 or not math.isfinite(speed):
            self.invalidate()
            return None
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return None
            if stamp - self.last_stamp > max_gap:
                self.stopped_since = None
                self.can_depart = False
        self.last_stamp = stamp
        magnitude = abs(speed)
        if self.reverse is None:
            self.reverse = requested_reverse
        if magnitude <= .03:
            if self.stopped_since is None:
                self.stopped_since = stamp
            elif stamp - self.stopped_since >= .1 - 1e-9:
                self.can_depart = True
        else:
            if self.can_depart:
                self.reverse = requested_reverse
            self.can_depart = False
            self.stopped_since = None
        return -magnitude if self.reverse else magnitude
