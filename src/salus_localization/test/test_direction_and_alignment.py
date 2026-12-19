import math

from salus_localization.manual_alignment import StoppedFixes, straight_manual
from salus_localization.wheel_direction import WheelDirection


def test_reverse_while_coasting_and_forward_release():
    direction = WheelDirection()
    # Actual incident near 21:51:20. No stop as reverse was pressed or released.
    for t, v, reverse in [(1., 1.04, False), (1.053, 1.07, True), (1.12, .91, True),
                          (1.2, .7, True), (1.3, .62, True), (1.35, .57, False)]:
        assert direction.update(t, v, reverse, .2) == v
    for t in (1.4, 1.45, 1.5):
        direction.update(t, 0., False, .2)
    assert direction.update(1.55, .35, True, .2) == -.35
    assert direction.update(1.6, .34, False, .2) == -.34
    for t in (1.7, 1.8):
        direction.update(t, 0., False, .2)
    assert direction.update(1.88, .35, False, .2) == .35


def test_false_stop_gap_and_invalid_speed_do_not_reverse():
    d = WheelDirection()
    d.update(1., 1., False, .2)
    d.update(1.1, 0., True, .2)
    assert d.update(1.1, 0., True, .2) is None
    assert d.update(1.2, .5, True, .2) == .5
    d.update(1.3, 0., True, .2)
    d.update(1.4, 0., True, .2)
    assert d.update(2., .5, True, .2) == .5
    d.update(2.1, 0., True, .2)
    d.update(2.2, 0., True, .2)
    assert d.update(2.25, math.nan, True, .2) is None
    assert d.update(2.3, .5, True, .2) == .5


def test_stable_cluster_requires_ten_fresh_distinct_stopped_fixes():
    f = StoppedFixes()
    for i in range(12):
        assert not f.observe(i, i * .04, 0., True)
    assert not f.observe(12, 1., 0., False)
    for i in range(9):
        assert not f.observe(13+i*.5, 1., 0., True)
    assert not f.observe(17, 1., 0., True)
    assert not f.observe(20, 1., 0., True)
    for i in range(1, 10):
        assert f.observe(20+i*.5, 1., 0., True) == (i == 9)


def test_manual_straight_requires_valid_forward_evidence():
    valid = dict(source='PI', manual=True, speed=1., steer=0., yaw_rate=.01)
    assert straight_manual(**valid)
    assert straight_manual(**dict(valid, source='RC', manual=False))
    for bad in [dict(manual=False), dict(source='NONE'), dict(speed=-1.),
                dict(steer=6.), dict(yaw_rate=.1), dict(yaw_rate=math.nan)]:
        assert not straight_manual(**dict(valid, **bad))
