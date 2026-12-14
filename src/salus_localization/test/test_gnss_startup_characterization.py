"""Characterize the historical guard with synthetic, prescribed EKF inputs.

These tests are not a closed-loop robot_localization simulation. They preserve
the pre-fix behavior so a replacement can be compared against identical inputs.
"""
import math

import pytest

from salus_localization.gnss_recapture_policy import GnssRecapturePolicy


def test_position_guard_can_lock_out_before_course_heading_exists():
    guard = GnssRecapturePolicy()
    for t in (0.5, 1.0, 1.5):
        guard.position(t, 0.0, 0.0, (0.0, 0.0), 0.01, 0.01)
    assert guard.position_established
    assert not guard.heading_established

    # The prescribed prediction travels opposite the GNSS at 1.2 m/s on
    # each side. This isolates the 180-degree geometry, not EKF dynamics.
    results = []
    for i in range(1, 11):
        distance = 1.2 * i * 0.5
        results.append(guard.position(1.5 + i * 0.5, distance, 0.0,
                                      (-distance, 0.0), 0.01, 0.01))
    assert results[1] is not None  # residual 2.4 m
    assert results[2] is None  # residual 3.6 m
    assert all(result is None for result in results[2:])


def test_heading_is_guarded_before_the_ekf_has_fused_first_sample():
    guard = GnssRecapturePolicy()
    assert guard.heading(0.0, math.pi, True) == pytest.approx(0.0)
    assert guard.heading(0.0, math.pi, True) is None


@pytest.mark.parametrize('residual', [3.53, 44.0])
def test_persistent_valid_residual_is_rejected_indefinitely(residual):
    guard = GnssRecapturePolicy()
    for t in (0.5, 1.0, 1.5):
        guard.position(t, 0.0, 0.0, (0.0, 0.0), 0.01, 0.01)
    results = [guard.position(2.0 + i * 0.5, residual, 0.0,
                              (0.0, 0.0), 0.01, 0.01)
               for i in range(100)]
    assert all(result is None for result in results)
