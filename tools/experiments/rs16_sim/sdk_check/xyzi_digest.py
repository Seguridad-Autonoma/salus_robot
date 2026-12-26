"""Comparable fingerprints independent of the RS16 clock profile."""
from hashlib import sha256

import numpy as np
from sensor_msgs.msg import PointField


def xyzi_digest(msg):
    expected = [(name, 4*i, PointField.FLOAT32, 1)
                for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    if msg.point_step == 26:
        expected.extend([('ring', 16, PointField.UINT16, 1),
                         ('timestamp', 18, PointField.FLOAT64, 1)])
    if (msg.point_step not in (16, 26) or msg.is_bigendian
            or sorted((f.name, f.offset, f.datatype, f.count) for f in msg.fields) != sorted(expected)
            or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.height * msg.row_step):
        raise ValueError('Unexpected RS16 layout')
    xyzi = np.ndarray((msg.height, msg.width), dtype='V16', buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))
    return sha256(xyzi.tobytes()).hexdigest()
