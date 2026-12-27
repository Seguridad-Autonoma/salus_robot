"""Assemble a rolling frontal sweep from separate Fortress renders."""

from array import array
from copy import deepcopy

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

# Fortress publishes an organized cloud with azimuth increasing along each row.
# Clockwise from 0 to -90, rear blind interval, then +90 back towards 0.
# At 40 Hz select the nearest render to each sector's firing time. The
# boundary render also starts the next sweep, using disjoint columns.
SECTORS = {0: slice(450, 224, -1), 1: slice(224, None, -1),
           3: slice(900, 675, -1), 4: slice(675, 450, -1)}
LAYOUT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'),
                   ('ring', '<u2'), ('timestamp', '<f8')])
FIELDS = [PointField(name=k, offset=LAYOUT.fields[k][1], datatype=t, count=1)
          for k, t in zip(LAYOUT.names, [PointField.FLOAT32] * 4
                          + [PointField.UINT16, PointField.FLOAT64])]


def grid(msg):
    """Read only the organized Fortress layout, including its padding."""
    if (msg.is_bigendian or (msg.width, msg.height) != (901, 16)
            or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.height * msg.row_step):
        raise ValueError('Expected an organized 901 x 16 Fortress cloud')
    fields = {f.name: f for f in msg.fields}
    names = ['x', 'y', 'z', 'intensity', 'ring']
    types = [PointField.FLOAT32] * 4 + [PointField.UINT16]
    if any(k not in fields or fields[k].datatype != t or fields[k].count != 1
           for k, t in zip(names, types)):
        raise ValueError('Expected Fortress XYZI and ring fields')
    layout = np.dtype(dict(names=names, formats=['<f4'] * 4 + ['<u2'],
                           offsets=[fields[k].offset for k in names], itemsize=msg.point_step))
    return np.ndarray((msg.height, msg.width), dtype=layout, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))


def sector(frame, index, ns):
    part = frame[:, SECTORS[index]].T
    valid = np.isfinite(part['x']) & np.isfinite(part['y']) & np.isfinite(part['z'])
    hits = part[valid]
    if np.any(hits['ring'] >= 16):
        raise ValueError('Unexpected ring index')
    out = np.empty(len(hits), dtype=LAYOUT)
    for k in hits.dtype.names:
        out[k] = hits[k]
    out['timestamp'] = ns * 1e-9
    return out


class Sweep:
    """Drop incomplete turns rather than pairing data across gaps or resets."""

    def __init__(self):
        self.index = 0
        self.parts = []

    def push(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        frame = grid(msg)
        if self.index and (msg.header.frame_id != self.header.frame_id
                           or ns <= self.last
                           or abs(ns - self.start - self.index * 25_000_000) > 5_000_000):
            self.index = 0
        result = None
        if self.index:
            if self.index in SECTORS:
                self.parts.append(sector(frame, self.index, ns))
            if self.index == 4:
                points = np.concatenate(self.parts)
                result = PointCloud2(
                    header=self.header, height=1, width=len(points), fields=FIELDS,
                    point_step=LAYOUT.itemsize, row_step=points.nbytes, is_dense=True,
                    data=array('B', points.tobytes()))
                self.index = 0
        if not self.index:
            self.parts = [sector(frame, 0, ns)]
            self.start = ns
            self.header = deepcopy(msg.header)
        self.last = ns
        self.index += 1
        return result


class RS16Sweep(Node):
    """Only active for sim_lidar_profile:=rs16."""

    def __init__(self):
        super().__init__('rs16_sweep')
        self.sweep = Sweep()
        self.pub = self.create_publisher(PointCloud2, '/scan_3d_raw', qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/simulation/rs16_frames', self.receive,
                                 qos_profile_sensor_data)

    def receive(self, msg):
        """Reset on a bad frame without interrupting the simulation."""
        try:
            result = self.sweep.push(msg)
        except ValueError as exc:
            self.sweep = Sweep()
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)
            return
        if result is not None:
            self.pub.publish(result)


def main():
    """Run the simulated sensor."""
    rclpy.init()
    node = RS16Sweep()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
