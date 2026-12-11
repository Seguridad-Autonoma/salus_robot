"""Gate and limit absolute GNSS corrections before fusion."""
import math


def angle_delta(angle, reference):
    return math.atan2(math.sin(angle - reference), math.cos(angle - reference))


def good_fix(variance_x, variance_y):
    return all(math.isfinite(v) and 0 < v <= 0.25 for v in (variance_x, variance_y))


class GnssRecapturePolicy:
    def __init__(self):
        self.heading_established = False
        self.position_established = False
        self.good_positions = 0
        self.last_position_stamp = None
        self.recovering = False

    def heading(self, measured, predicted, fix_valid):
        if not fix_valid or not math.isfinite(measured):
            return None
        if self.heading_established:
            if predicted is None or not math.isfinite(predicted):
                return None
            change = angle_delta(measured, predicted)
            if abs(change) > math.radians(15):
                return None
            measured = predicted + max(-math.radians(5), min(math.radians(5), change))
        self.heading_established = True
        return angle_delta(measured, 0.0)

    def position(self, stamp, x, y, predicted, variance_x, variance_y):
        if self.last_position_stamp is not None and stamp <= self.last_position_stamp:
            return None
        if self.last_position_stamp is not None and stamp - self.last_position_stamp > 1.0:
            self.invalidate_position()
        self.last_position_stamp = stamp
        if not (good_fix(variance_x, variance_y) and math.isfinite(x) and math.isfinite(y)):
            self.invalidate_position()
            return None

        if self.position_established:
            if predicted is None or not all(math.isfinite(v) for v in predicted):
                self.invalidate_position()
                return None
            px, py = predicted
            error = math.hypot(x - px, y - py)
            if error > 3.0:
                self.invalidate_position()
                return None
            if error > 0.5:
                self.recovering = True
            if self.recovering and error > 0.2:
                scale = 0.2 / error
                x, y = px + scale * (x - px), py + scale * (y - py)
            elif self.good_positions >= 2:
                self.recovering = False

        self.good_positions = min(3, self.good_positions + 1)
        if self.good_positions < 3:
            return None
        # Publishing a measurement does not mean the EKF has fused it yet.
        if (not self.position_established and predicted is not None
                and math.hypot(x - predicted[0], y - predicted[1]) <= 0.5):
            self.position_established = True
        return x, y

    def invalidate_position(self):
        self.good_positions = 0
        self.recovering = self.position_established
