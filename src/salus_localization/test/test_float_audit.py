"""Evidence is independent from route admission and EKF output."""
from salus_localization.float_audit import FloatAudit


def test_audit_distinguishes_input_from_publication_pause_and_recovery():
    audit = FloatAudit()
    values = dict(route_ready=False, float_reason='collecting_status', unverified_distance_m=0.,
                  state='DEGRADED', pause_latched=False, float_navigation=False)

    def sample(t, floating=True, fixed=False, **changes):
        values.update(changes)
        return audit.update(t, values, floating=floating, fixed=fixed)

    assert sample(1, False, True) is None
    start = sample(2)
    assert start['float_event'] == 'START'
    assert sample(3, float_reason='correction_gap')['float_event'] == 'REJECT'
    assert sample(4) is None
    eligible = sample(5, float_reason='eligible', float_navigation=True)
    assert eligible['float_event'] == 'ELIGIBLE' and eligible['float_positions'] == 0
    audit.position(.22)
    event = sample(5.5)
    assert event['float_event'] == 'POSITION' and event['first_position_s'] == 3.5
    audit.position(.18)
    assert sample(6, float_navigation=False, float_reason='wheel_mismatch')['float_event'] == 'REVOKED'
    assert sample(7, state='FAULT', unverified_distance_m=6.1, pause_latched=True)['float_event'] == 'PAUSE'
    end = sample(8, False, True)
    assert end['float_event'] == 'END' and end['duration_s'] == 6.
    assert end['outcome'] == 'pause_observed'
    assert end['peak_residual_m'] == .22 and end['peak_unverified_m'] == 6.1
    assert end['float_positions'] == 2 and end['ever_paused']
    assert sample(9, False, True) is None
    back = sample(10, False, True, state='TRACKING', pause_latched=False)
    assert back['float_event'] == 'TRACKING' and back['episode_ns'] == start['episode_ns']
    assert sample(11, False, True) is None
    assert sample(12)['float_positions'] == 0


def test_no_false_recovery_when_quality_lost_or_guard_disabled():
    audit = FloatAudit()
    values = dict(route_ready=False, float_reason='disabled', unverified_distance_m=0., state='TRACKING',
                  pause_latched=False, float_navigation=False)

    def at(t, floating):
        return audit.update(t, values, floating=floating, fixed=False)
    assert at(1, True)['float_event'] == 'START'
    assert at(30, True) is None
    assert at(31, True)['float_event'] == 'UPDATE'
    end = at(32, False)
    assert end['float_event'] == 'END' and end['float_positions'] == 0
    assert at(33, False) is None
    assert at(632, False)['float_event'] == 'UNRESOLVED'
