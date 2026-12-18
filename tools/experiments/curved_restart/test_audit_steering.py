import pytest

from audit_steering import compare_zones, curvature_limit


@pytest.mark.parametrize("sign", [-1, 1])
def test_outer_obstacle_only_visible_on_achievable_turn(sign):
    limit = curvature_limit(.94, 18)
    assert limit == pytest.approx(.34565925)
    points = [(3.7, sign*y) for y in (1.3, 1.4, 1.5)]
    assert compare_zones(points, sign*.397, limit) == (0, 3)
    assert compare_zones(points, sign*limit, limit) == (3, 3)


def test_reject_outside_existing_envelope():
    with pytest.raises(ValueError):
        compare_zones([], .411, curvature_limit(.94, 18))
