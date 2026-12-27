import math
from types import SimpleNamespace

import numpy as np
import pytest
from sensor_msgs.msg import LaserScan, PointField
from salus_perception.ring_support import evidence, SupportCache, support_scan, ring_rows
from salus_perception.scan_filters import clean_ranges


def edge():
    # Post-classification returns in the lateral fixture, sweep 95 (rounded).
    return np.array([[.885,-11.023,.460],[.921,-11.078,.453],
                     [.950,-11.123,.840],[.959,-11.133,.445]])


def test_one_bin_is_recovered_without_filling_neighbors():
    proof = evidence(edge(),np.array([7,7,8,7]))
    assert set(proof) == {9}
    msg = LaserScan()
    msg.header.frame_id = 'base_footprint'
    msg.header.stamp.sec = 10
    raw = support_scan(msg.header,proof)
    clean = clean_ranges(raw.ranges)
    assert math.isinf(clean[9])
    cache = SupportCache()
    cache.receive(raw)
    assert cache.restore(raw,clean) == 1
    assert clean == list(raw.ranges)
    assert cache.restore(raw,clean_ranges(raw.ranges)) == 0


@pytest.mark.parametrize('rings', [[7,7,7,7], [7,7,10,7], [7,7,16,7]])
def test_single_or_invalid_ring_fails(rings):
    assert not evidence(edge(),np.array(rings))


def test_spurious_groups():
    p = edge()
    rings = np.array([7,7,8,7])
    assert not evidence(p[1:3],rings[1:3])
    assert not evidence(p[[1,1,2]],rings[[1,1,2]])
    assert not evidence(p*np.array([1,1,0]),rings)
    p[2,1] -= .4
    assert not evidence(p,rings)
    p[2,1] += .4
    p[0,:2] *= .75
    assert not evidence(p,rings)


@pytest.mark.parametrize('case', ['stamp','distance','frame','angle','length','missing'])
def test_mismatched_evidence_never_adds_a_return(case):
    msg = LaserScan()
    msg.header.frame_id = 'base_footprint'
    msg.header.stamp.sec = 10
    cache = SupportCache()
    cache.receive(support_scan(msg.header,{9:11.}))
    scan = support_scan(msg.header,{9:11.})
    if case=='stamp':
        scan.header.stamp.sec += 1
    if case=='frame':
        scan.header.frame_id = 'lidar_link'
    if case=='distance':
        scan.ranges[9] += .01
    if case=='angle':
        scan.angle_increment *= 2
    if case=='length':
        scan.ranges.pop()
    if case=='missing':
        scan.ranges[9] = math.inf
    cleaned = clean_ranges(scan.ranges)
    assert cache.restore(scan,cleaned) == 0
    assert all(math.isinf(x) for x in cleaned)


def test_ring_layout_must_match_cloud_rows():
    f = PointField(name='ring',offset=16,datatype=PointField.UINT16,count=1)
    msg = SimpleNamespace(fields=[f],point_step=26,width=1,height=4,row_step=26,
                          is_bigendian=False,data=bytearray(104))
    msg.data[16] = 8
    assert ring_rows(msg,4).tolist() == [8,0,0,0]
    assert ring_rows(msg,3) is None
    f.offset = 25
    assert ring_rows(msg,4) is None
