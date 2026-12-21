"""Bound dead reckoning and retain only a verified stationary heading."""
import math

from .gnss_recapture_policy import angle_delta


class Continuity:
    def __init__(self):
        self.anchor = None
        self.last = None
        self.distance = self.moving = 0.

    def check_stop(self, now, pose, quiet):
        if self.anchor is None:
            return
        start, x, y, heading = self.anchor
        if (not quiet or pose is None or not 0 <= now-start <= 4.
                or math.hypot(pose[0]-x, pose[1]-y) > .10
                or abs(angle_delta(pose[2], heading)) > math.radians(2)):
            self.anchor = None

    def advance(self, now, speed, trusted):
        if trusted:
            self.distance = self.moving = 0.
        elif self.last is not None:
            dt = max(0., now-self.last)
            if speed is None or abs(speed) > .03:
                self.moving += dt
                self.distance += dt*(5. if speed is None else abs(speed))
        self.last = now
        return self.distance >= 6. or self.moving >= 8.
