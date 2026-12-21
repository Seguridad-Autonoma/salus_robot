"""Display-only ENU course. No ROS publisher or navigation policy dependency."""
from collections import deque
import math

from .manual_alignment import straight_manual


class VisualCourse:
    def __init__(self):
        self.samples = deque(maxlen=32)
        self.degrees = None

    def clear(self):
        self.samples.clear()
        self.degrees = None

    def observe(self, stamp, latitude, longitude, *, speed, steer, yaw_rate,
                manual, source, reverse, age):
        if (reverse or not 0 <= age <= .5 or not math.isfinite(stamp)
                or not -90 <= latitude <= 90 or not -180 <= longitude <= 180
                or not straight_manual(manual=manual, source=source, speed=speed,
                                       steer=steer, yaw_rate=yaw_rate)):
            self.clear()
            return
        if self.samples and not 0 < stamp-self.samples[-1][0] <= .75:
            self.clear()
        self.samples.append((stamp, latitude, longitude, speed, yaw_rate))
        while stamp-self.samples[0][0] > 2.5:
            self.samples.popleft()
        self.degrees = None
        scale = 111320 * math.cos(math.radians(latitude))
        distance = excursion = 0.
        previous = self.samples[-1]
        offsets = []
        for sample in list(self.samples)[:-1][::-1]:
            t, lat, lon, velocity, rate = sample
            dt = previous[0]-t
            segment = dt*(velocity+previous[3])/2
            observed = math.hypot((previous[1]-lat)*111320, (previous[2]-lon)*scale)
            if abs(observed-segment) > .2 + .2*segment:
                self.clear()
                return
            distance += segment
            excursion += dt*abs(rate)
            east = (longitude-lon)*scale
            north = (latitude-lat)*111320
            displacement = math.hypot(east, north)
            if abs(displacement-distance) > .3 + .2*distance or excursion > math.radians(5):
                self.clear()
                return
            if displacement >= 2 and len(offsets) >= 2:
                if all(abs(x*north-y*east) <= .2*displacement for x, y in offsets):
                    self.degrees = math.degrees(math.atan2(north, east))
                return
            offsets.append((east, north))
            previous = sample
