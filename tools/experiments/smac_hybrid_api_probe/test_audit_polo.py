"""A loop transition alone must never be reported as a complete circuit."""
from audit_polo import audit


def test_first_return_requires_every_checkpoint_and_one_eligible_skip(tmp_path):
    (tmp_path / 'trace.jsonl').write_text('')
    events = tmp_path / 'bypass.log'

    def event(i, code='REACHED'):
        fields = dict(input_index=str(i), mission_id='trial')
        if code == 'SKIPPED':
            fields['reason_code'] = 'WAYPOINT_OCCUPIED'
        return f'event 1.0 ROUTE_CHECKPOINT_{code} {fields!r}\n'

    lines = [event(i, 'SKIPPED' if i == 20 else 'REACHED') for i in range(1, 51)]
    events.write_text(''.join(lines))
    assert audit(tmp_path)['missing'] == [0]
    assert not audit(tmp_path)['accounted_for']
    events.write_text(''.join(lines) + event(0) + event(1))
    assert audit(tmp_path)['accounted_for']
    events.write_text(event(2) + ''.join(lines) + event(0))
    assert not audit(tmp_path)['accounted_for']
    events.write_text(''.join(lines).replace('SKIPPED', 'REACHED') + event(0))
    assert not audit(tmp_path)['accounted_for']

    events.write_text(''.join(lines).replace('WAYPOINT_OCCUPIED', 'OTHER') + event(0))
    assert not audit(tmp_path)['accounted_for']
    events.write_text(''.join(lines[::-1]) + event(0))
    assert not audit(tmp_path)['accounted_for']
