import math

import pytest

from salus_localization.gnss_recapture_policy import GnssRecapturePolicy


def test_degraded_heading_is_rejected_and_coherent_heading_is_limited():
    policy = GnssRecapturePolicy()
    assert policy.heading(math.radians(89), None, True) == pytest.approx(math.radians(89))
    assert policy.heading(math.radians(126.75), math.radians(89), False) is None
    assert policy.heading(math.radians(126.75), math.radians(89), True) is None
    assert policy.heading(math.radians(99), math.radians(89), True) == pytest.approx(
        math.radians(94)
    )


def test_position_recapture_waits_and_limits_correction():
    policy = GnssRecapturePolicy()
    for stamp in (1.0, 1.5):
        assert policy.position(stamp, 0, 0, None, 0.01, 0.01) is None
    assert policy.position(2, 0, 0, None, 0.01, 0.01) == (0.0, 0.0)
    assert policy.position(2.25, 0, 0, (0, 0), 0.01, 0.01) == (0.0, 0.0)
    assert policy.position(2.5, 1.3, 0, (0, 0), 10.8, 10.8) is None
    for stamp in (3.0, 3.5):
        assert policy.position(stamp, 2.39, 0, (0, 0), 0.01, 0.01) is None
    assert policy.position(4, 2.39, 0, (0, 0), 0.01, 0.01) == pytest.approx((0.2, 0.0))
    assert policy.position(4.5, 5, 0, (0.2, 0), 0.01, 0.01) is None
    assert policy.position(4.5, 0.2, 0, (0.2, 0), 0.01, 0.01) is None


def test_startup_keeps_feeding_gnss_until_ekf_aligns():
    policy = GnssRecapturePolicy()
    fix = (13168.0, 7058.0)
    for stamp in (1.0, 1.5):
        assert policy.position(stamp, *fix, (0, 0), 0.01, 0.01) is None
    for stamp in (2.0, 2.5, 3.0):
        assert policy.position(stamp, *fix, (4979, 2667), 0.01, 0.01) == fix
        assert not policy.position_established
    assert policy.position(3.5, *fix, (13168.2, 7058), 0.01, 0.01) == fix
    assert policy.position_established
    assert policy.position(4, *fix, (4979, 2667), 0.01, 0.01) is None
