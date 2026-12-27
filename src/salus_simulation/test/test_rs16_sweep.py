"""Regression cases for temporal sampling from independent Gazebo frames."""

import numpy as np
import pytest
from salus_simulation.rs16_sweep import LAYOUT, Sweep, grid
from sensor_msgs.msg import PointCloud2, PointField


def frame(ms, distance):
    data = np.zeros((16, 901), dtype=LAYOUT)
    data['ring'] = np.arange(16)[:, None]
    data['x'] = distance
    data['y'] = np.arange(901)
    fields = [PointField(name=k, offset=LAYOUT.fields[k][1], datatype=t, count=1)
              for k, t in zip(LAYOUT.names, [7, 7, 7, 7, 4, 8])]
    msg = PointCloud2(width=901, height=16, point_step=26, row_step=901*26,
                      fields=fields, data=data.tobytes())
    msg.header.stamp.sec = 10
    msg.header.stamp.nanosec = ms * 1000000
    return msg


def test_chronology_no_duplicate_columns_and_next_turn():
    sweep = Sweep()
    outputs = [sweep.push(frame(i * 25, i)) for i in range(9)]
    assert [i for i, m in enumerate(outputs) if m] == [4, 8]
    for i in (4, 8):
        cloud = outputs[i]
        assert cloud.header.stamp.nanosec == (i - 4) * 25000000
        assert cloud.width == 901 * 16 and cloud.point_step == 26
        rows = np.frombuffer(cloud.data, dtype=LAYOUT)
        assert np.all(np.diff(rows['timestamp']) >= 0)
        expected = 10 + rows['x'].astype(float) * .025
        assert np.allclose(rows['timestamp'], expected, rtol=0, atol=1e-7)
        assert set(rows['x']) == {i - 4, i - 3, i - 1, i}
        for ring in range(16):
            assert sorted(rows['y'][rows['ring'] == ring]) == list(range(901))


def test_dropped_frame_reset_and_infinite_ranges():
    sweep = Sweep()
    for t in (0, 25, 75, 0, 24, 51, 75):
        assert sweep.push(frame(t, 1)) is None
    result = sweep.push(frame(99, np.inf))
    assert result.width == (901 - 225) * 16
    assert np.isfinite(np.frombuffer(result.data, dtype=LAYOUT)['x']).all()


def test_reject_wrong_geometry():
    msg = frame(0, 1)
    msg.width = 360
    with pytest.raises(ValueError):
        grid(msg)


def test_empty_sweep_has_no_synthetic_returns():
    sweep = Sweep()
    for t in (0, 27, 51, 75, 102):
        result = sweep.push(frame(t, np.nan))
    assert result.width == result.row_step == len(result.data) == 0


def test_change_of_frame_restarts_sweep():
    sweep = Sweep()
    assert sweep.push(frame(0, 1)) is None
    for t in (25, 51, 75, 102, 126):
        msg = frame(t, 2)
        msg.header.frame_id = 'new_lidar'
        result = sweep.push(msg)
        if t < 126:
            assert result is None
    assert result.header.frame_id == 'new_lidar'
    assert np.all(np.frombuffer(result.data, dtype=LAYOUT)['x'] == 2)
