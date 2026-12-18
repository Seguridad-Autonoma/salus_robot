"""Counterexamples for the isolated restart simulation."""
import pytest

from zone import simulate


def speed(x, y, k=.3, **kwargs):
    options = dict(age=.05, other_limit=1.33, curved=True)
    options.update(kwargs)
    return simulate([(x, y+d) for d in (-.01, 0., .01)], 1.33, k, **options)


@pytest.mark.parametrize("sign", [-1, 1])
def test_turn_direction_matters(sign):
    assert speed(4.6, -.8*sign, .3*sign) >= 1.2
    assert speed(3.3, 3.2*sign, .3*sign) < 1.2
    assert speed(4.6, -.8*sign, 0.) < 1.2


@pytest.mark.parametrize("state", [
    {"held": False}, {"validated": False}, {"stopped": False}, {"age": .3},
    {"other_limit": .7}, {"other_limit": 0.},
])
def test_no_relief_outside_validated_restart(state):
    assert speed(4.6, -.8, **state) < 1.2


def test_near_zones_override_curve():
    assert speed(.8, 0.) == 0.
    assert speed(3.4, -.9) == pytest.approx(1.33*.4375)
