import math
import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from salus_perception.deskew import PointMotion


def sample(times=(0., .05, .1)):
    header = Header(frame_id='lidar_link')
    header.stamp.sec = 100
    data = np.zeros(len(times), dtype=[('raw', 'V18'), ('timestamp', '<f8')])
    data['timestamp'] = 100. + np.array(times)
    field = PointField(name='timestamp', datatype=PointField.FLOAT64, offset=18, count=1)
    msg = PointCloud2(header=header, fields=[field], width=1, height=len(times),
                      point_step=26, row_step=26, data=data.tobytes())
    motion = PointMotion()
    motion.history.extend((100000000000 + t*1000000, t*.001, 0., t*.001)
                          for t in (-10, 40, 90, 110))
    return motion, msg, np.tile([1.92, 0., .35], (len(times), 1))


def test_offset_and_interpolation_without_mutation():
    motion, msg, xyz = sample()
    points, status = motion.apply(msg, xyz)
    assert status == 'full'
    for p, t in zip(points, (0., .05, .1)):
        np.testing.assert_allclose(p, [t+1.92*math.cos(t), 1.92*math.sin(t), .35], atol=1e-9)
    assert np.all(xyz[:,0] == 1.92)
    motion.history.pop()
    points, status = motion.apply(msg, xyz)
    assert status == 'partial'
    assert points[-1,0] == pytest.approx(.09+1.92*math.cos(.09))


@pytest.mark.parametrize('times', [(0., 0.), (0., .2), (.09, .04), (-1., 0.), (0., math.nan)])
def test_bad_clock_preserves_original(times):
    motion, msg, xyz = sample(times)
    assert motion.apply(msg, xyz)[0] is xyz


def test_fallback_and_yaw_wrap():
    motion, msg, xyz = sample()
    motion.history = [(t, x, y, math.remainder(a+math.pi, 2*math.pi))
                      for t,x,y,a in motion.history]
    points, status = motion.apply(msg, xyz)
    assert status == 'full'
    assert points[-1,0] == pytest.approx(-.1+1.92*math.cos(.1))
    motion.history.pop(1)
    assert motion.apply(msg, xyz)[1] == 'gap'
    motion.history.clear()
    assert motion.apply(msg, xyz)[0] is xyz
    msg.fields.clear()
    assert motion.apply(msg, xyz)[1] == 'untimed'


def test_small_packet_inversion_uses_each_time_and_crosses_pose_boundary():
    times = [0., .041, .0395, .1, .099]
    motion, msg, xyz = sample(times)
    points, status = motion.apply(msg, xyz)
    assert status == 'full'
    for p, t in zip(points, times):
        np.testing.assert_allclose(p, [t+1.92*math.cos(t), 1.92*math.sin(t), .35], atol=1e-9)
    motion, msg, xyz = sample([0., .05, .049, .047])
    assert motion.apply(msg, xyz)[1] == 'clock'
