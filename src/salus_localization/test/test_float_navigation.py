"""FLOAT never inherits FIXED authority or uses reception alone."""
import pytest
from salus_interfaces.msg import GnssRtkStatus
from sensor_msgs.msg import NavSatFix

from salus_localization.float_navigation import FloatNavigation


def status(t):
    msg = GnssRtkStatus()
    msg.header.stamp.sec = t
    msg.fix_quality = msg.RTK_FLOAT
    msg.source_id = 'test'
    msg.acquisition_state = msg.ACQUISITION_RECEIVING
    msg.delivery_backend = msg.BACKEND_PIXHAWK_MAVROS
    msg.delivery_state = msg.DELIVERY_DELIVERING
    msg.corrections_fresh = True
    msg.received_count = t
    return msg


def fix(t, x):
    msg = NavSatFix()
    msg.header.stamp.sec = t
    msg.longitude = x/111320
    msg.position_covariance[0] = msg.position_covariance[4] = .01
    return msg


def acquire(enabled=True):
    gate = FloatNavigation(enabled)
    for t in range(1, 6):
        gate.observe(status(t), t)
        gate.fix(fix(t, t), t, 1.)
        assert gate.ready(t) == (enabled and t >= 3)
    return gate


@pytest.mark.parametrize('field,value', [
    ('source_id', 'other'), ('received_count', 5), ('crc_error_count', 1),
    ('corrections_fresh', False), ('correction_age_s', 2.6), ('delivery_state', 0),
    ('delivery_backend', 0), ('acquisition_state', 0), ('fix_quality', 2),
    ('fix_quality', GnssRtkStatus.RTK_FIXED),
])
def test_lost_evidence_clears_float(field, value):
    gate = acquire()
    msg = status(6)
    setattr(msg, field, value)
    gate.observe(msg, 6)
    assert not gate.ready(6)
    gate.observe(status(7), 7)
    gate.fix(fix(7, 7), 7, 1.)
    assert not gate.ready(7)


def test_disabled_stale_or_jump():
    assert not acquire(False).ready(5)
    gate = acquire()
    assert not gate.ready(6.1)
    gate.observe(status(7), 7)
    assert not gate.ready(7)
    gate = acquire()
    gate.observe(status(6), 6)
    gate.fix(fix(6, 10), 6, 1.)
    assert not gate.ready(6)


def test_transport_age_and_nonfinite_input():
    gate = FloatNavigation(True)
    for t in range(1, 6):
        msg = status(t)
        msg.correction_age_s = 2.25
        gate.observe(msg, t)
        gate.fix(fix(t, t), t, 1.)
    msg = status(6)
    msg.correction_age_s = 2.25
    gate.observe(msg, 6)
    gate.fix(fix(6, 6), 6, 1.)
    assert gate.ready(6) and not gate.ready(6.3)
    gate.fix(fix(6, 6), 6, float('nan'))
    assert not gate.ready(6)


def test_slow_drift_at_rest_cannot_reanchor_on_short_outage():
    gate = FloatNavigation(True)
    for t in range(1, 16):
        msg = status(t)
        if t == 9:
            msg.corrections_fresh = False
        gate.observe(msg, t)
        gate.fix(fix(t, t*.045), t, 0.)
        assert gate.ready(t) == (3 <= t <= 5)
    for t in range(16, 19):
        gate.observe(status(t), t)
        gate.fix(fix(t, t-15), t, 1.)
    assert gate.ready(18)


def test_previous_correction_expires_between_two_fresh_messages():
    gate = FloatNavigation(True)
    first = status(1)
    first.correction_age_s = 1.6
    gate.observe(first, 1.)
    gate.observe(status(2), 2.)
    assert gate.count == 1
    assert gate.diagnostic(2.) == 'correction_gap'
    assert not gate.ready(2.)
    gate.observe(status(3), 3.)
    gate.observe(status(4), 4.)
    bad = fix(4, 0)
    bad.position_covariance[0] = .041
    gate.fix(bad, 4., 0.)
    assert gate.diagnostic(4.) == 'fix_variance'
    assert not gate.ready(4.)


@pytest.mark.parametrize('mode,requested,expected', [
    ('off', 'auto', False), ('shadow', 'auto', False), ('active', 'auto', True),
    ('active', 'false', False), ('active', 'true', True), ('shadow', 'true', None),
    ('off', 'true', None),
])
def test_real_launch_only_enables_both_consumers_with_active_guard(mode, requested, expected):
    import importlib.util
    from pathlib import Path
    from unittest.mock import patch
    from launch import LaunchContext

    path = Path(__file__).parents[1] / 'launch' / 'global_localization_real.launch.py'
    spec = importlib.util.spec_from_file_location('real_global', path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    context = LaunchContext()
    for action in launch.generate_launch_description().entities:
        if isinstance(action, launch.DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['allow_float_navigation'] == 'auto'
    context.launch_configurations.update(gnss_guard_mode=mode, allow_float_navigation=requested)
    with patch.object(launch, 'Node') as node:
        if expected is None:
            with pytest.raises(ValueError, match='active'):
                launch._build_nodes(context)
            return
        launch._build_nodes(context)
    params = {call.kwargs['executable']: call.kwargs['parameters'][-1]
              for call in node.call_args_list}
    assert params['gps_course_heading']['allow_float_navigation'] is expected
    if mode != 'off':
        assert params['gnss_initialization_guard']['allow_float_navigation'] is expected


def test_renewed_report_does_not_extend_previous_validity():
    gate = FloatNavigation(True)
    for t in range(1, 5):
        msg = status(t)
        msg.correction_age_s = 1.6
        gate.observe(msg, t)
        gate.fix(fix(t, t), t, 1.)
        assert gate.ready(t) == (t >= 3)
        assert not gate.ready(t+.95)
        assert gate.awaiting_renewal(t+.95) == (t >= 3)
        assert not gate.awaiting_renewal(t+1.51)
    delayed = status(5)
    delayed.correction_age_s = 2.4
    gate.observe(delayed, 5.2)
    assert not gate.count and not gate.samples


def test_counter_alone_cannot_renew_same_correction():
    gate = acquire()
    repeated = status(6)
    repeated.correction_age_s = 1.
    gate.observe(repeated, 6.)
    assert gate.count == 1 and not gate.samples
    assert gate.reason == 'correction_gap'


def test_projection_must_be_unique_matched_and_current():
    gate = acquire()
    assert not gate.pair_position(4.9, 5.)
    assert gate.pair_position(5., 5.)
    assert not gate.pair_position(5.01, 5.02)
    gate.observe(status(6), 6.)
    gate.fix(fix(6, 6), 6., 1.)
    assert not gate.pair_position(6., 6.51)
    gate.reset('gap')
    assert not gate.pair_position(6., 6.)
