import pytest

from launch_model import Breakaway, Launch


def test_static_resistance_rejects_short_pulse_and_brake_resets():
    b = Breakaway()
    assert not b.allow(0., 1.2, 0.)
    assert not b.allow(.09, 0., 0.)
    assert not b.allow(.5, .9, 0.)
    assert not b.allow(.6, 1.2, 0.)
    assert b.allow(1., 1.2, 0.)
    assert not b.allow(1.01, 0., .2)


@pytest.mark.parametrize("args", [
    (.1, 2, .3, .1, False), (.1, 3, .3, .1, True),
    (.1, 2, -.3, .1, True), (3., 2, .3, .1, True),
    (.1, 2, .3, float("nan"), True),
])
def test_revoke(args):
    assert not Launch(0., 2, .3).active(*args)


def test_confirm_motion():
    phase = Launch(0., 2, .3)
    assert phase.active(.4, 2, .3, .07, True)
    assert phase.active(1., 2, .3, 1.2, True)
    assert not phase.active(1.61, 2, .3, 1.2, True)
