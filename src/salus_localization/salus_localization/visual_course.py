"""Display-only ENU course. Never publish a pose or feed navigation."""
from collections import deque
import math

from .gnss_recapture_policy import angle_delta


class VisualCourse:
    """Anchor on straight FLOAT displacement, propagate only with recent local motion."""

    def __init__(self):
        self.samples = deque(maxlen=48)
        self.clear()

    def clear(self):
        self.samples.clear()
        self.anchor = self.last_motion = self.angle = None
        self.distance = self.rotation = self.excursion = 0.

    @property
    def degrees(self):
        return None if self.angle is None else math.degrees(self.angle)

    def motion(self, stamp, speed, gyro, odom_rate):
        """Sample the IMU at odometry cadence. Local odometry can already fuse IMU."""
        if (not all(map(math.isfinite, (stamp, speed, gyro, odom_rate)))
                or speed < -.03 or abs(gyro) > .18 or abs(odom_rate-gyro) > .12):
            self.clear()
            return
        if self.last_motion:
            last, velocity, rate = self.last_motion
            dt = stamp-last
            if not 0 < dt <= .5:
                self.clear()
                return
            self.distance += dt*(velocity+speed)/2
            delta = dt*(rate+gyro)/2
            self.rotation += delta
            self.excursion += dt*(abs(rate)+abs(gyro))/2
            if self.angle is not None:
                self.angle = angle_delta(self.angle+delta, 0.)
                if stamp-self.anchor > 2.:
                    self.angle = self.anchor = None
        self.last_motion = stamp, speed, gyro

    def observe(self, stamp, latitude, longitude, *, speed, steer, yaw_rate,
                manual, source, reverse, age):
        if (reverse or not 0 <= age <= .5 or not math.isfinite(stamp)
                or not -90 <= latitude <= 90 or not -180 <= longitude <= 180
                or not (source == 'RC' or (manual and source == 'PI'))
                or not all(map(math.isfinite, (speed, steer, yaw_rate)))
                or not self.last_motion or abs(self.last_motion[0]-stamp) > .5
                or abs(self.last_motion[1]-speed) > .4 or speed < 0.
                or abs(steer) > 8. or abs(yaw_rate) > .18
                or (self.samples and stamp <= self.samples[-1][0])):
            self.clear()
            return
        if self.samples and stamp-self.samples[-1][0] > 1.:
            self.samples.clear()
        # Keep intermediate points for geometry checks during small corrections.
        straight = speed >= .45 and abs(steer) <= 3. and abs(yaw_rate) <= .05
        self.samples.append((stamp, latitude, longitude, self.distance,
                             self.rotation, self.excursion))
        while stamp-self.samples[0][0] > 5.:
            self.samples.popleft()
        scale = 111320*math.cos(math.radians(latitude))
        offsets = []
        for _, lat, lon, distance, rotation, excursion in list(self.samples)[-2::-1]:
            if self.excursion-excursion > math.radians(5):
                break
            east = (longitude-lon)*scale
            north = (latitude-lat)*111320
            displacement = math.hypot(east, north)
            travel = self.distance-distance
            if abs(displacement-travel) > .25+.2*travel:
                self.clear()
                return
            if displacement >= 2 and len(offsets) >= 2:
                if any(abs(x*north-y*east) > .2*displacement for x, y in offsets):
                    self.clear()
                    return
                if not straight:
                    return
                # A chord measures mean direction over the interval.
                measured = math.atan2(north, east)+(self.rotation-rotation)/2
                if self.angle is None:
                    self.angle = angle_delta(measured, 0.)
                else:
                    innovation = angle_delta(measured, self.angle)
                    if abs(innovation) > math.radians(12):
                        self.clear()
                        return
                    self.angle = angle_delta(self.angle+.35*innovation, 0.)
                self.anchor = stamp
                return
            offsets.append((east, north))
