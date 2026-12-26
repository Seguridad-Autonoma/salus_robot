"""Optional same-sweep evidence for speckle rejection in the RS16 profile."""
import math
from collections import OrderedDict
from copy import deepcopy

import numpy as np
from sensor_msgs.msg import LaserScan, PointField

TOPIC = '/perception/rs16_ring_support'
START = -1.5707963
STEP = .00872665
SIZE = 360


def ring_rows(msg, count):
    fields = [f for f in msg.fields if f.name == 'ring']
    if len(fields) != 1 or count == 0:
        return None
    field = fields[0]
    if (field.count != 1 or field.datatype != PointField.UINT16
            or field.offset+2 > msg.point_step or msg.is_bigendian
            or msg.row_step != msg.point_step*msg.width
            or count != msg.width*msg.height or len(msg.data) != count*msg.point_step):
        return None
    return np.ndarray((count,), dtype='<u2', buffer=msg.data,
                      offset=field.offset, strides=(msg.point_step,))


def evidence(points, rings):
    """Certify only the nearest obstacle in an otherwise isolated projected bin."""
    if len(points) < 3 or len(points) != len(rings) or np.any((rings < 0) | (rings >= 16)):
        return {}
    p = points.astype(np.float32, copy=False)
    x, y, z = p.T
    dist = np.hypot(x,y)
    bins = np.floor((np.arctan2(y,x)-START)/STEP).astype(int)
    ok = (bins>=0)&(bins<SIZE)&(dist>=.4)&(dist<=20.)&(z>=-.1)&(z<=1.6)
    nearest = np.full(SIZE,np.inf)
    np.minimum.at(nearest,bins[ok],dist[ok])
    # Skip sectors already supported in the normal two-bin window.
    candidates = np.flatnonzero(nearest <= 12.)
    padded = np.pad(nearest,2,constant_values=np.inf)
    for shift in (1,3,0,4):
        candidates = candidates[abs(padded[candidates+shift]-nearest[candidates]) > .30]
    proof = {}
    for i in candidates:
        ids = np.flatnonzero(ok & (bins == i) & (dist <= nearest[i]+.15))
        if len(ids) < 3 or len(np.unique(p[ids], axis=0)) < 3:
            continue
        first = ids[dist[ids].argmin()]
        # The nearest point itself must have a vertically distinct neighbor
        # from an adjacent laser. Do not let a farther cluster certify a glint.
        delta = rings[ids].astype(int) - int(rings[first])
        dz = z[ids] - z[first]
        if np.any((abs(delta)==1) & (delta*dz >= .05)):
            proof[int(i)] = float(nearest[i])
    return proof


def support_scan(header, proof):
    msg = LaserScan(header=deepcopy(header),angle_min=START,angle_max=-START,
                    angle_increment=STEP,range_min=.4,range_max=20.,scan_time=.1)
    msg.ranges = [math.inf]*SIZE
    for i,d in proof.items():
        msg.ranges[i] = d
    return msg


def key(msg):
    t = msg.header.stamp
    return (t.sec,t.nanosec,msg.header.frame_id,msg.angle_min,msg.angle_max,
            msg.angle_increment,msg.range_min,msg.range_max,len(msg.ranges))


class SupportCache:
    """Never block, reuse or transfer support between scans."""
    def __init__(self):
        self.pending = OrderedDict()

    def receive(self, msg):
        if (msg.header.frame_id == "base_footprint" and len(msg.ranges) == SIZE
                and (msg.header.stamp.sec > 0 or msg.header.stamp.nanosec > 0)):
            self.pending[key(msg)] = msg.ranges
            if len(self.pending)>4:
                self.pending.popitem(last=False)

    def restore(self, scan, cleaned):
        proof = self.pending.pop(key(scan),None)
        if proof is None:
            return 0
        restored = 0
        for i,d in enumerate(proof):
            if (math.isfinite(d) and math.isinf(cleaned[i])
                    and scan.range_min <= scan.ranges[i] <= min(12., scan.range_max)
                    and abs(scan.ranges[i]-d) <= .0001):
                cleaned[i] = scan.ranges[i]
                restored += 1
        return restored
