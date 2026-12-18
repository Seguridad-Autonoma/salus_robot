"""Bounded propagation of an established map heading through a reverse maneuver."""
import math

from .gnss_recapture_policy import angle_delta


class ReverseHeading:
    """One reference per reverse command. Never rebuild it from a drifting EKF."""

    def __init__(self):
        self.started = None
        self.last = None
        self.offset = None
        self.invalid = False

    def update(self, stamp, local, initial_global):
        if self.invalid or not math.isfinite(stamp) or not math.isfinite(local):
            return None
        if self.started is None:
            if initial_global is None or not math.isfinite(initial_global):
                return None
            self.started = stamp
            self.offset = angle_delta(initial_global, local)
        else:
            dt = stamp - self.last[0]
            if dt <= 0:
                return None
            # Reject discontinuous odometry, long gaps and prolonged reverse.
            if (dt > .5 or stamp - self.started > 15.
                    or abs(angle_delta(local, self.last[1])) > .05 + 2.*dt):
                self.invalid = True
                return None
        self.last = stamp, local
        return angle_delta(local + self.offset, 0.)
