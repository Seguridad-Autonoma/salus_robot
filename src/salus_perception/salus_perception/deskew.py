"""Experimental planar compensation. No waits, guessed phase or future poses."""
import ctypes
from collections import deque
import math

import numpy as np
from sensor_msgs.msg import PointField
from . import _radial_ground

_ptr = ctypes.c_void_p
_move = ctypes.CDLL(_radial_ground.__file__).deskew
_move.argtypes = [_ptr, _ptr, ctypes.c_int, _ptr, ctypes.c_int]
_move.restype = None


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class PointMotion:
    def __init__(self):
        self.history = deque(maxlen=64)

    def observe(self, message):
        for tr in message.transforms:
            if (tr.header.frame_id, tr.child_frame_id) != ('odom', 'base_footprint'):
                continue
            stamp = ns(tr.header.stamp)
            p, q = tr.transform.translation, tr.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            if self.history and stamp <= self.history[-1][0]:
                self.history.clear()
            self.history.append((stamp, p.x, p.y, yaw))

    def apply(self, msg, xyz):
        """XYZ must be the same rows as the source, rigidly transformed to base."""
        fields = [f for f in msg.fields if f.name == 'timestamp']
        if len(fields) != 1 or msg.header.frame_id != 'lidar_link':
            return xyz, 'untimed'
        f = fields[0]
        n = msg.width * msg.height
        if (f.datatype != PointField.FLOAT64 or f.count != 1 or msg.is_bigendian
                or f.offset + 8 > msg.point_step or msg.row_step != msg.width*msg.point_step
                or n < 2 or n > 2**31-1 or len(msg.data) != n*msg.point_step
                or xyz.shape != (n, 3) or not np.isfinite(xyz).all()):
            return xyz, 'layout'
        stamp = ns(msg.header.stamp)
        seconds = np.ndarray((n,), dtype='<f8', buffer=msg.data, offset=f.offset,
                             strides=(msg.point_step,))
        # XYZIRT contract: absolute point seconds and ROS first-firing header
        # must be on the same clock. Do not mix the device epoch with ROS.
        dt = seconds - stamp * 1e-9
        if (stamp <= 0 or not np.isfinite(dt).all() or dt.min() < -1e-6
                or dt.max() > .105 or np.ptp(dt) < 1e-6 or np.any(np.maximum.accumulate(dt) - dt > .002)):
            return xyz, 'clock'
        duration = dt.max()
        rows = np.array([((s-stamp)*1e-9, x, y, a) for s,x,y,a in self.history])
        if len(rows) < 2 or not np.isfinite(rows).all():
            return xyz, 'history'
        start = rows[:,0].searchsorted(0., side='right') - 1
        end = min(rows[:,0].searchsorted(duration), len(rows)-1)
        if start < 0 or start >= end or rows[end,0] < min(.025, duration):
            return xyz, 'coverage'
        poses = rows[start:end+1]
        poses[:,3] = np.unwrap(poses[:,3])
        gaps = np.diff(poses[:,0])
        if np.any(gaps <= 0.) or gaps.max() > .085:
            return xyz, 'gap'
        speed = np.linalg.norm(np.diff(poses[:,1:3], axis=0), axis=1)/gaps
        rate = np.abs(np.diff(poses[:,3]))/gaps
        if speed.max() > 4. or rate.max() > 1.5:
            return xyz, 'jump'
        if speed.max() < .02 and rate.max() < .005:
            return xyz, 'still'
        poses[0] += (-poses[0,0]/gaps[0]) * (poses[1]-poses[0])
        poses[0,0] = 0.
        result = np.array(xyz, dtype=np.float64, order='C', copy=True)
        dt = np.maximum(dt, 0.)
        _move(result.ctypes.data, dt.ctypes.data, n, poses.ctypes.data, len(poses))
        return result, 'full' if poses[-1,0] >= duration else 'partial'
