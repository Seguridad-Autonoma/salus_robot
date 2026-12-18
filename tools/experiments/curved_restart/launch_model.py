"""Experimental Gazebo-only breakaway and bounded restart phase."""


class Breakaway:
    def __init__(self, dwell=.35):
        self.dwell = dwell
        self.since = None
        self.free = False

    def allow(self, now, request, speed):
        if request <= 0:
            self.free = False
            self.since = None
            return False
        if abs(speed) > .05:
            self.free = True
        elif request < 1.2:
            self.free = False
            self.since = None
        elif self.since is None:
            self.since = now
        elif now - self.since >= self.dwell:
            self.free = True
        return self.free


class Launch:
    def __init__(self, now, epoch, curvature):
        self.start = now
        self.epoch = epoch
        self.k = curvature
        self.reached = None

    def active(self, now, epoch, k, speed, healthy):
        if not (healthy and epoch == self.epoch and 0 <= now-self.start < 3.
                and 0 < self.k*k and abs(self.k-k) <= .08 and -.05 <= speed < 2.):
            return False
        if speed >= 1.2 and self.reached is None:
            self.reached = now
        if speed < 1.15:
            self.reached = None
        return self.reached is None or now-self.reached < .6
