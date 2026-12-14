import math

import pytest

from recovery_variant import limit_with_uncertainty


def test_recovery_limit_scales_with_elapsed_time_and_models_displacement():
    measurement, covariance = limit_with_uncertainty((2., 0.), (0., 0.), (.01, 0., 0., .01), .5)
    assert measurement == pytest.approx((.2, 0.))
    assert covariance == pytest.approx((3.25, 0., 0., .01))
    assert limit_with_uncertainty((2., 0.), (0., 0.), (.01, 0., 0., .01), .25)[0] == pytest.approx((.1, 0.))


def test_added_matrix_is_positive_semidefinite():
    _, (xx, xy, yx, yy) = limit_with_uncertainty((2., 3.), (0., 0.), (.01, 0., 0., .01), .5)
    assert xy == yx
    assert xx*yy-xy*yx >= 0


@pytest.mark.parametrize('dt', [0., -1., 1.1, math.nan])
def test_invalid_time_is_rejected(dt):
    with pytest.raises(ValueError):
        limit_with_uncertainty((1., 0.), (0., 0.), (.01, 0., 0., .01), dt)
