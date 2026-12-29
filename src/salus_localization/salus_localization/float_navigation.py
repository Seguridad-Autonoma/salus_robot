"""Admission of typed FLOAT observations with bounded diagnostic reasons."""
import math


def stamp(message):
    t = message.header.stamp
    return t.sec + t.nanosec * 1e-9


def displacement(lat, lon, msg):
    return 111320 * math.hypot(msg.latitude-lat,
                               (msg.longitude-lon)*math.cos(math.radians(lat)))


class FloatNavigation:
    def __init__(self, enabled):
        self.enabled = enabled
        self.stationary_origin = None
        self.reset('no_status')

    def reset(self, reason):
        self.previous = None
        self.count = 0
        self.reject_fix(reason)

    def reject_fix(self, reason):
        self.last_fix = None
        self.paired_stamp = None
        self.samples = 0
        self.reason = reason

    def observe(self, msg, now):
        if msg.fix_quality == msg.RTK_FIXED:
            self.stationary_origin = None
        if not self.enabled:
            return self.reset('disabled')
        if msg.fix_quality != msg.RTK_FLOAT:
            return self.reset('not_float')
        if not (msg.acquisition_state == msg.ACQUISITION_RECEIVING
                and msg.delivery_backend == msg.BACKEND_PIXHAWK_MAVROS
                and msg.delivery_state == msg.DELIVERY_DELIVERING
                and msg.source_id.strip() and msg.received_count > 0):
            return self.reset('correction_delivery')
        if stamp(msg) <= 0 or not -.05 <= now-stamp(msg) <= 1.5:
            return self.reset('status_age')
        age = msg.correction_age_s + max(0., now-stamp(msg))
        if not msg.corrections_fresh or not 0 <= msg.correction_age_s <= age <= 2.5:
            return self.reset('correction_age')
        prev = self.previous
        if prev:
            # At 1 Hz the previous report may expire in transit. Compare
            # inferred RTCM reception times, never extend validity at use.
            interval = (stamp(msg)-stamp(prev)) + (prev.correction_age_s-msg.correction_age_s)
            if not -.05 <= now-stamp(prev) <= 1.5:
                self.reset('status_gap')
            elif stamp(msg) <= stamp(prev) or msg.source_id != prev.source_id:
                self.reset('status_discontinuity')
            elif msg.crc_error_count != prev.crc_error_count:
                self.reset('crc_changed')
            elif msg.received_count <= prev.received_count:
                self.reset('counter_stalled')
            elif not 0 < interval <= 2.5:
                self.reset('correction_gap')
        else:
            self.reason = 'collecting_status'
        self.previous = msg
        self.count = min(3, self.count + 1)
        if self.count == 3 and not self.samples:
            self.reason = 'collecting_fixes'

    def fresh(self, now):
        msg = self.previous
        return (msg is not None and -.05 <= now-stamp(msg) <= 1.5
                and msg.correction_age_s + max(0., now-stamp(msg)) <= 2.5)

    def fix(self, msg, now, speed):
        if not self.count:
            return
        if not self.fresh(now):
            return self.reject_fix('expired_status_or_correction')
        t = stamp(msg)
        if t <= 0 or not 0 <= now-t <= .5:
            return self.reject_fix('fix_age')
        if not math.isfinite(speed):
            return self.reject_fix('missing_speed')
        if not (msg.status.status >= 0 and -90 <= msg.latitude <= 90
                and -180 <= msg.longitude <= 180):
            return self.reject_fix('invalid_fix')
        if not all(0 < msg.position_covariance[i] <= .04 for i in (0, 4)):
            return self.reject_fix('fix_variance')
        # Do not re-anchor a slowly drifting receiver across short outages.
        if abs(speed) > .03:
            self.stationary_origin = None
        elif self.stationary_origin is None:
            self.stationary_origin = (msg.latitude, msg.longitude)
        elif displacement(*self.stationary_origin, msg) > .20:
            return self.reject_fix('stationary_drift')
        self.reason = 'collecting_fixes'
        if self.last_fix:
            lat, lon, last, prior_speed = self.last_fix
            dt = t-last
            distance = displacement(lat, lon, msg)
            expected = .5*(abs(speed)+abs(prior_speed))*dt
            if not (0 < dt <= 1. and abs(distance-expected) <= .15 + .2*expected):
                self.reject_fix('fix_interval' if not 0 < dt <= 1. else 'wheel_mismatch')
        self.last_fix = (msg.latitude, msg.longitude, t, speed)
        self.samples = min(3, self.samples + 1)

    def pair_position(self, position_stamp, now):
        """Consume at most one projection of the latest validated fix."""
        if not self.last_fix or not self.fresh(now):
            return False
        t = self.last_fix[2]
        if self.paired_stamp == t or not (0 <= now-t <= .5 and abs(position_stamp-t) <= .05):
            return False
        self.paired_stamp = t
        return True

    def awaiting_renewal(self, now):
        """Only correction age expired. There is no output authority."""
        return (self.count >= 3 and self.samples >= 3
                and 0 <= now-self.last_fix[2] <= 1.
                and 0 <= now-stamp(self.previous) <= 1.5 and not self.fresh(now))

    def ready(self, now):
        return (self.count >= 3 and self.samples >= 3 and self.fresh(now)
                and 0 <= now-self.last_fix[2] <= 1.)

    def diagnostic(self, now):
        if self.previous and not self.fresh(now):
            return 'expired_status_or_correction'
        if self.count >= 3 and self.samples >= 3:
            return 'eligible' if self.ready(now) else 'fix_age'
        return self.reason
