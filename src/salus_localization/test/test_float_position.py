"""Characterize incremental FLOAT assistance without changing admission."""
from dataclasses import replace
import math

import pytest

from salus_localization.float_position import FloatPosition, Sample
from salus_localization.gnss_initialization_policy import GnssInitializationPolicy, State


def observation(i, **updates):
    t = 10+i/2
    return replace(Sample(stamp=t, now=t+.05, status_stamp=t, source='test',
                          count=100+i, crc=0, correction_age=.4, receiving=True,
                          position=(i/2+.02, 0.), reference=(i/2, 0.),
                          variance=(.000169, .000169), motion_valid=True), **updates)


def anchored():
    policy = FloatPosition()
    policy.fixed(10., 'test', 100, 0)
    return policy


def test_float_never_bootstraps_or_confirms_a_route():
    policy = FloatPosition()
    strict = GnssInitializationPolicy()
    for i in range(1, 20):
        assert policy.observe(observation(i)).reason == 'no_fixed_reference'
        strict.position(10+i/2, 0., 0., (0., 0.), .01, .01, quality=False)
        assert not strict.route_ready(10+i/2)
    assert strict.state == State.WAIT_POSITION


def test_stable_float_waits_then_uses_smaller_weight_and_expires():
    policy = anchored()
    results = [policy.observe(observation(i)) for i in range(1, 26)]
    assert all(not d.accepted for d in results[:4])
    assert results[4].accepted and results[4].variance >= .35**2
    assert not results[5].accepted
    assert results[6].variance > results[4].variance
    assert results[-2].reason == 'reference_expired'
    assert results[-1].reason == 'no_fixed_reference'


@pytest.mark.parametrize('bad', [
    dict(motion_valid=False), dict(receiving=False), dict(correction_age=3.),
    dict(now=14.), dict(status_stamp=9.), dict(source='other'), dict(crc=1),
    dict(count=99), dict(stamp=12.), dict(reference=(math.nan, 0.)),
    dict(position=(3.5, 0.)), dict(variance=(0., .1)), dict(variance=(.1, math.inf)),
    dict(position=(2.72, 0.)), dict(correction_age=math.nan),
])
def test_inconsistent_data_breaks_window(bad):
    policy = anchored()
    for i in range(1, 5):
        policy.observe(observation(i))
    assert not policy.observe(observation(5, **bad)).accepted
    for i in range(6, 10):
        assert not policy.observe(observation(i)).accepted


def test_stable_metre_offset_never_becomes_trusted_and_frozen_rtcm_fails():
    for update in (lambda i: dict(position=(i/2+1., 0.)), lambda i: dict(count=100)):
        policy = anchored()
        for i in range(1, 24):
            assert not policy.observe(observation(i, **update(i))).accepted


def test_fixed_restart_requires_a_new_window_and_does_not_reduce_input_noise():
    policy = anchored()
    for i in range(1, 6):
        result = policy.observe(observation(i, variance=(.24, .25)))
    assert result.variance >= .25
    policy.fixed(13., 'test', 106, 0)
    assert not policy.observe(observation(7)).accepted


def test_weak_measurement_is_an_independent_copy_without_cross_terms():
    from nav_msgs.msg import Odometry
    from salus_localization.float_position_shadow import weak_position

    message = Odometry()
    message.header.frame_id = 'map'
    message.header.stamp.sec = 12
    message.pose.pose.position.x = 4.5
    message.pose.covariance[1] = .005
    policy = anchored()
    for i in range(1, 5):
        assert weak_position(message, policy.observe(observation(i))) is None
    candidate = weak_position(message, policy.observe(observation(5)))
    assert candidate.header == message.header
    assert candidate.pose.pose.position.x == 4.5
    assert candidate.pose.covariance[0] == candidate.pose.covariance[7] >= .35**2
    assert candidate.pose.covariance[1] == 0.
    assert message.pose.covariance[1] == .005
    assert message.pose.covariance[0] == 0.


@pytest.mark.parametrize('offset', [.18, -.18])
def test_stable_offset_on_transition_is_not_odometry_drift(offset):
    policy = anchored()
    for i in range(1, 24):
        assert not policy.observe(observation(i, position=(i/2+offset, 0.))).accepted


def test_gradual_divergence_requires_continuity_but_does_not_certify_accuracy():
    policy = anchored()
    decisions = [policy.observe(observation(i, position=(i/2+.01*i, 0.)))
                 for i in range(1, 21)]
    assert any(d.accepted for d in decisions)
    assert not policy.observe(observation(21, position=(10.5, .5))).accepted
    assert not policy.observe(observation(22)).accepted


def test_high_rate_positions_cannot_replace_duration_or_fresh_corrections():
    policy = anchored()
    for i in range(1, 11):
        t = 10+i*.1
        result = policy.observe(observation(i, stamp=t, now=t+.01, status_stamp=t))
        assert result.reason == 'collecting'


def test_elapsed_delivery_age_includes_status_latency():
    policy = anchored()
    for i in range(1, 5):
        policy.observe(observation(i))
    decision = policy.observe(observation(5, status_stamp=12., correction_age=2.))
    assert decision.reason == 'stale_corrections'


def test_unstable_but_small_residual_is_rejected():
    policy = anchored()
    for i in range(1, 6):
        decision = policy.observe(observation(i, position=(i/2, (-1)**i*.07)))
    assert decision.reason == 'unstable_residual'


def test_wheel_trace_checks_heading_distance_and_discontinuity():
    from salus_localization.float_position import WheelTrace

    trace = WheelTrace()
    assert not trace.matches(1., (0., 0.))
    trace.start(1., (2., 3.), math.pi/2, 1.)
    for i in range(1, 21):
        trace.advance(1.+i*.1, 1., 0.)
    assert trace.matches(3., (2., 5.))
    assert not trace.matches(3., (2., 5.11))
    assert not trace.matches(3.2, (2., 5.20))
    trace.advance(3.5, 1., 0.)
    assert not trace.matches(3.5, (2., 5.5))


def test_missing_pair_restarts_window_but_wheel_gap_revokes_anchor():
    from salus_localization.float_position import WheelTrace

    policy = anchored()
    trace = WheelTrace()
    trace.start(10., (0., 0.), 0., 1.)
    for i in range(1, 23):
        trace.advance(10+i*.1, 1., 0.)
        if i % 5 == 0:
            assert policy.with_trace(observation(i//5), trace).reason == 'collecting'
    assert policy.with_trace(observation(5), trace).reason == 'unmatched_wheel'
    assert not policy.window and policy.anchor is not None
    trace.advance(13., 1., 0.)
    assert policy.with_trace(observation(6), trace).reason == 'wheel_gap'
    assert policy.anchor is None
