"""Summarize the first Polo circuit without revealing any positions or mission IDs."""
import argparse
import ast
import json
from collections import Counter
from pathlib import Path


def audit(directory):
    reached, skipped = [], []
    mission = None
    skip_reasons = []
    sequence = []
    events = Counter()
    for line in (directory / 'bypass.log').read_text().splitlines():
        if not line.startswith('event '):
            continue
        _, _, code, details = line.split(' ', 3)
        events[code] += 1
        if code not in ('ROUTE_CHECKPOINT_REACHED', 'ROUTE_CHECKPOINT_SKIPPED'):
            continue
        fields = ast.literal_eval(details)
        if mission is None:
            mission = fields['mission_id']
        if fields['mission_id'] != mission:
            raise ValueError('unexpected change of mission')
        index = int(fields['input_index'])
        sequence.append(index)
        if code.endswith('SKIPPED'):
            skip_reasons.append(fields.get('reason_code'))
        (reached if code.endswith('REACHED') else skipped).append(index)
        if index == 0:
            break
    counts = Counter(reached + skipped)
    first = last = None
    with (directory / 'trace.jsonl').open() as stream:
        for line in stream:
            if not line.endswith('\n'):
                break
            time, kind, stamp, _, _ = json.loads(line)
            if kind == 'truth':
                first = first or (time, stamp)
                last = (time, stamp)
    factor = None
    if first and last[0] > first[0]:
        factor = round((last[1] - first[1]) / (last[0] - first[0]), 3)
    return dict(reached=len(reached), skipped=skipped,
                missing=sorted(set(range(51)) - counts.keys()),
                repeated=sorted(i for i, count in counts.items() if count > 1),
                skip_reasons=skip_reasons,
                accounted_for=(sequence == list(range(1, 51)) + [0] and
                               skipped == [20] and skip_reasons == ['WAYPOINT_OCCUPIED']),
                scan_stale_events=events['SAFETY_SCAN_STALE'],
                mean_simulated_seconds_per_wall_second=factor)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    print(json.dumps(audit(parser.parse_args().directory)))
