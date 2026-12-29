import math
from itertools import product

import pytest

from salus_localization.gnss_initialization_policy import GnssInitializationPolicy, State


def position(p, t, x=0, predicted=(0, 0), quality=True, stationary=False):
    return p.position(t, x, 0, predicted, .01, .01, quality=quality, stationary=stationary)


def align(p):
    for t in (1.0, 1.1, 1.2):
        position(p, t)
    assert p.state == State.WAIT_HEADING
    for t in (1.3, 1.4, 1.5):
        p.heading(t, 0, 0)
        position(p, t + .01)
    assert p.state == State.TRACKING


def test_acquisition_does_not_gate_large_initial_heading_or_position_error():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    assert p.position_established and not p.heading_established
    assert position(p, 1.3, 0., (-7.2, 0)).value == (0., 0)
    for t in (1.4, 1.5, 1.6):
        assert p.heading(t, 0, math.pi).value == pytest.approx(0)
        position(p, t + .01, 0., (-7.2, 0))
    assert p.state == State.ALIGNING
    assert not p.heading_established
    for t in (1.7, 1.8, 1.9):
        p.heading(t, 0, 0)
        position(p, t + .01, 0., (0., 0))
    assert p.state == State.TRACKING


def test_position_9300m_remains_accepted_until_ekf_confirms():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2, 1.3):
        result = position(p, t, 9300)
    assert result.value == (9300, 0)
    assert p.state == State.WAIT_POSITION
    position(p, 1.4, 9300, (9300, 0))
    assert p.state == State.WAIT_HEADING


@pytest.mark.parametrize('period', [.5, 1.])
@pytest.mark.parametrize('order', product(('HP', 'PH'), repeat=4))
def test_acquisition_counts_three_pairs_in_either_callback_order(order, period):
    p = GnssInitializationPolicy()
    for t in (7.18, 7.68, 8.18, 8.68):
        position(p, t)
    # Short straight drive from #463. No further course once stopped.
    for i, (callbacks, degrees) in enumerate(zip(order, (5.92, 3.80, 2.41, 1.58))):
        t = 9.18 + period * i
        for callback in callbacks:
            if callback == 'H':
                assert p.heading(t, 0, math.radians(degrees)).accepted
            else:
                assert position(p, t, predicted=(.06, 0)).accepted
        assert p.alignment_count == i
        assert p.route_ready(t) == (i == 3)
    assert p.acquisition_finished == t
    assert p.accepted_headings == 4


@pytest.mark.parametrize('offset, valid', [(-.16, False), (-.1, True), (.59, True), (.61, False)])
@pytest.mark.parametrize('order', ['HP', 'PH'])
def test_alignment_uses_the_same_timestamp_window_in_both_orders(order, offset, valid):
    p = GnssInitializationPolicy()
    for t in (1, 1.5, 2):
        position(p, t)
    for callback in order:
        if callback == 'H':
            p.heading(2.35, 0, 0)
        else:
            position(p, 2.35 + offset)
    assert p.alignment_count == int(valid)


@pytest.mark.parametrize('order', ['HP', 'PH'])
def test_missing_course_breaks_streak_in_both_orders(order):
    p = GnssInitializationPolicy()
    for t in (1., 1.5, 2.):
        position(p, t)
    p.heading(2., 0, 0)
    assert p.alignment_count == 1
    position(p, 2.5)
    for callback in order:
        if callback == 'H':
            p.heading(3., 0, 0)
        else:
            position(p, 3.)
    assert p.alignment_count == 1


@pytest.mark.parametrize('order', ['HP', 'PH'])
def test_skew_cannot_count_the_same_epoch_twice_after_a_missing_position(order):
    p = GnssInitializationPolicy()
    for t in (1., 1.5, 2.):
        position(p, t)
    for callback in order:
        if callback == 'H':
            p.heading(2.1, 0, 0)
        else:
            position(p, 2.1)
    p.heading(2.2, 0, 0)
    assert p.alignment_count == 1


def test_one_position_cannot_confirm_several_headings():
    p = GnssInitializationPolicy()
    for t in (1, 1.5, 2):
        position(p, t)
    for t in (2, 2.02, 2.04):
        p.heading(t, 0, 0)
    assert p.alignment_count == 1
    assert not p.route_ready(2.04)


@pytest.mark.parametrize('interrupt', ['reverse', 'imu', 'quality', 'prediction', 'outlier'])
def test_interruption_discards_unpaired_position(interrupt):
    p = GnssInitializationPolicy()
    for t in (1, 1.5, 2):
        position(p, t)
    if interrupt == 'reverse':
        p.observe_reverse(2.01)
    elif interrupt == 'imu':
        p.lose_heading_confirmation()
    elif interrupt == 'quality':
        position(p, 2.01, quality=False)
    elif interrupt == 'prediction':
        position(p, 2.01, predicted=None)
    else:
        position(p, 2.01, predicted=(.51, 0))
    p.heading(2.02, 0, 0)
    assert p.alignment_count == 0
    assert not p.route_ready(2.02)


def test_unique_fresh_heading_needed_for_each_confirmation():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    p.heading(1.3, 0, 0)
    for t in (1.31, 1.4, 1.5, 1.6, 2.0):
        position(p, t)
    assert p.alignment_count == 0
    assert p.state != State.TRACKING
    assert p.heading(1.3, 0, 0).reason == 'non_monotonic_timestamp'


def test_wrap_around_heading_confirms():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    for t in (1.3, 1.4, 1.5):
        p.heading(t, math.radians(179), math.radians(-179))
        position(p, t+.01)
    assert p.state == State.TRACKING


def test_heading_slightly_newer_than_projected_position_can_confirm():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    for t in (1.4, 1.6, 1.8):
        p.heading(t, 0, 0)
        position(p, t-.1)
    assert p.state == State.TRACKING


def test_heading_far_ahead_of_position_cannot_confirm():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    for t in (1.6, 1.8, 2.0):
        p.heading(t, 0, 0)
        position(p, t-.3)
    assert p.state == State.WAIT_HEADING


def test_isolated_jump_rejected_and_quality_loss_reacquires():
    p = GnssInitializationPolicy()
    align(p)
    assert not position(p, 1.6, 20).accepted
    assert p.state == State.RECOVERING
    assert not position(p, 1.7, quality=False).accepted
    assert p.state == State.DEGRADED
    assert not position(p, 1.8).accepted
    assert not position(p, 1.9).accepted
    assert position(p, 2.0).accepted
    assert p.state == State.TRACKING


@pytest.mark.parametrize('residual', [3.53, 44.0])
def test_persistent_discrepancy_fault_requires_explicit_relocalization(residual):
    p = GnssInitializationPolicy()
    align(p)
    for i in range(10):
        result = position(p, 1.6+i*.1, residual, stationary=True)
        assert not result.accepted
    assert p.state == State.FAULT
    assert not p.authorize_relocalization(now=2.5, stationary=False, quality=True)
    assert not p.authorize_relocalization(now=2.5, stationary=True, quality=False)
    assert not p.authorize_relocalization(now=4, stationary=True, quality=True)
    assert p.authorize_relocalization(now=2.5, stationary=True, quality=True)
    assert p.state == State.WAIT_POSITION
    for t in (2.6, 2.7, 2.8):
        result = position(p, t, residual, stationary=True)
    assert result.value == (residual, 0)


def test_nonmonotonic_and_invalid_values_do_not_arm_guard():
    p = GnssInitializationPolicy()
    assert not position(p, 1, quality=False).accepted
    assert not position(p, 1).accepted
    assert not p.position(2, float('nan'), 0, (0, 0), .01, .01).accepted
    assert not p.heading(1, 0, None).accepted
    assert p.state == State.WAIT_POSITION


def test_stationary_wait_for_heading_is_not_fault():
    p = GnssInitializationPolicy()
    for i in range(100):
        position(p, 1+i*.1)
    assert p.state == State.WAIT_HEADING


def test_persistent_discrepancy_requires_ten_discrepant_samples():
    p = GnssInitializationPolicy()
    align(p)
    for i in range(20):
        position(p, 1.6 + i * .1)
    for i in range(9):
        result = position(p, 3.6 + i * .1, predicted=(3.53, 0))
        assert not result.accepted
        assert p.state == State.RECOVERING
    position(p, 4.5, predicted=(3.53, 0))
    assert p.state == State.FAULT


def test_incoherent_fixes_do_not_accumulate_discrepancy_evidence():
    p = GnssInitializationPolicy()
    align(p)
    for i in range(15):
        position(p, 1.6+i*.1, 10.0 if i % 2 else -10.0)
    assert p.state == State.RECOVERING
    assert p.coherent_count == 1


def test_startup_checks_gps_continuity_independent_of_ekf():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    assert not position(p, 1.3, 44).accepted
    assert not position(p, 1.4).accepted
    assert not position(p, 1.5).accepted
    assert position(p, 1.6, predicted=(-44, 0)).accepted


def test_position_outlier_between_heading_pairs_breaks_alignment():
    p = GnssInitializationPolicy()
    for t in (1, 1.1, 1.2):
        position(p, t)
    for t in (1.3, 1.5, 1.7):
        p.heading(t, 0, 0)
        position(p, t)
        if t < 1.7:
            position(p, t+.1, predicted=(1., 0))
    assert p.alignment_count == 1


def test_persistent_heading_rejections_latch_fault_despite_good_position():
    p = GnssInitializationPolicy()
    align(p)
    for i in range(10):
        t = 2+i*.5
        assert not p.heading(t, math.pi, 0).accepted
        position(p, t)
    assert p.state == State.FAULT
    assert p.last_reason == 'persistent_heading_discrepancy'


def test_relocalization_aborts_on_loss_of_standstill():
    p = GnssInitializationPolicy()
    align(p)
    for i in range(10):
        position(p, 2+i*.1, 44, stationary=True)
    assert p.authorize_relocalization(now=3, stationary=True, quality=True)
    for t in (3., 3.1, 3.2):
        assert not position(p, t, 44).accepted
    assert p.state == State.FAULT
    assert not p.relocalizing


@pytest.mark.parametrize('lost', ['quality', 'stationary', None])
def test_relocalization_watchdog_and_full_reacquisition(lost):
    p = GnssInitializationPolicy()
    align(p)
    for i in range(10):
        position(p, 2+i*.1, 44, stationary=True)
    assert p.authorize_relocalization(now=3, stationary=True, quality=True)
    p.observe_health(3., stationary=lost != 'stationary', quality=lost != 'quality',
                     estimate_fresh=True)
    if lost:
        assert p.state == State.FAULT
        assert not p.relocalizing
        return
    for t in (3., 3.1, 3.2):
        result = position(p, t, 44, stationary=True)
    assert result.value == (44, 0)
    position(p, 3.3, 44, (44, 0), stationary=True)
    assert p.state == State.WAIT_HEADING
    for t in (3.4, 3.5, 3.6):
        p.heading(t, 0, 0)
        position(p, t, 44, (44, 0))
    assert p.state == State.TRACKING
    assert not p.relocalizing


def test_route_readiness_requires_live_position_and_preserves_alignment_in_reverse():
    p = GnssInitializationPolicy()
    assert not p.route_ready(1.)
    align(p)
    assert p.route_ready(1.6)
    assert not p.route_ready(32.)
    p.observe_reverse(1.7)
    assert p.route_ready(1.8)
    assert not p.heading(1.6, 0, 0).accepted
    for t in (1.9, 2., 2.1):
        p.heading(t, 0, 0)
        position(p, t+.01)
    assert p.route_ready(2.2)
    p.invalidate()
    assert not p.route_ready(2.3)


def test_parked_for_hours_with_continuous_position_and_heading_integrity():
    p = GnssInitializationPolicy()
    align(p)
    for i in range(1, 14401):
        position(p, 1.51+i*.5, stationary=True)
    assert p.route_ready(7201.6)
    p.heading(7201.7, 0., 0.)
    assert p.route_ready(7201.8)
    p.heading(7201.9, math.pi, 0.)
    assert not p.route_ready(7202.)
    p.reset()
    assert not p.route_ready(7202.)


@pytest.mark.parametrize('stationary', [False, True])
def test_two_metre_offset_never_enters_ekf_and_persistent_discrepancy_faults(stationary):
    p = GnssInitializationPolicy()
    align(p)
    for i in range(1, 11):
        t = 1.51+i*.5
        x = 0. if stationary else .5*i
        result = position(p, t, x+2., (x, 0.), stationary=stationary)
        assert not result.accepted
        assert not p.route_ready(t)
        p.observe_health(t, stationary=stationary, quality=True, estimate_fresh=True)
    assert p.state == State.FAULT


def test_isolated_two_metre_spike_recovers_without_moving_prediction():
    p = GnssInitializationPolicy()
    align(p)
    assert not position(p, 2., -2.).accepted
    assert not p.heading(2.01, .05, 0.).accepted
    for t in (2.5, 3., 3.5):
        result = position(p, t)
    assert result.value == (0., 0.)
    assert p.route_ready(3.51)


def test_provisional_pairs_never_authorize_output_or_initial_acquisition():
    policy = GnssInitializationPolicy()
    for t in range(1, 5):
        result = policy.position(t, 0., 0., (0., 0.), .01, .01, provisional=True)
        assert not result.accepted and not policy.position_established
    policy.state = State.DEGRADED
    policy.position_established = policy.heading_established = True
    for t in range(5, 9):
        result = policy.position(t, 0., 0., (0., 0.), .01, .01, provisional=True)
        assert not result.accepted and not policy.route_ready(t)
        assert policy.state == State.DEGRADED
    assert policy.good_positions == 3
    assert not policy.position(9, 0., 0., None, .01, .01, provisional=True).accepted
    assert not policy.good_positions
    assert not policy.position(10, 0., 0., (0., 0.), .01, .01).accepted
