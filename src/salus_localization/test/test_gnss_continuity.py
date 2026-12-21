import pytest

from salus_localization.gnss_continuity import Continuity


@pytest.mark.parametrize('speed,seconds', [(1., 6), (-2., 3), (.1, 8), (None, 2)])
def test_bounds_include_reverse_slow_and_unavailable_speed(speed, seconds):
    monitor = Continuity()
    monitor.advance(0, speed, True)
    for t in range(1, seconds):
        assert not monitor.advance(t, speed, False)
    assert monitor.advance(seconds, speed, False)
    assert not monitor.advance(seconds+1, speed, True)
    assert monitor.distance == monitor.moving == 0.


def test_stops_preserve_remaining_distance():
    monitor = Continuity()
    monitor.advance(0, 1., True)
    assert not monitor.advance(5, 1., False)
    assert not monitor.advance(100, 0., False)
    assert monitor.advance(101, 1., False)
