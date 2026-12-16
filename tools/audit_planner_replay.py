#!/usr/bin/env python3
"""Audit offline planner snapshots without emitting coordinates or maps.

The input format is the local incident-14 analysis format. The nearest plan is
only a temporal association, not proof that Nav2 planned on that snapshot.
"""
import argparse
import hashlib
import json
import statistics
from pathlib import Path


def audit(directory):
    events_by_incident = json.loads((directory / 'a.json').read_text())
    results = json.loads((directory / 'valout.json').read_text())
    cases = json.loads((directory / 'val.json').read_text())['cases']
    if len(results) != len(cases):
        raise ValueError('Replay input and output have different case counts')
    rows = []
    for incident, events in enumerate(events_by_incident):
        seen = set()
        for _, kind, snapshot in events:
            if kind != 'planner_snapshot' or snapshot[0] != 1 or len(snapshot[2]) != 1:
                continue
            stamp = snapshot[3]
            if stamp in seen:
                continue
            seen.add(stamp)
            pose_age = min(abs(t - stamp) for t, kind, _ in events if kind == 'global')
            if pose_age > 0.25:
                continue
            plans = [(abs(t - stamp), t, plan) for t, kind, plan in events
                     if kind == 'plan' and plan]
            _, plan_stamp, plan = min(plans, key=lambda item: item[0])
            index = 3 * len(rows)
            case, result = cases[index], results[index]
            if case['cost_file'] != snapshot[-1] or result['name'] != case['name']:
                raise ValueError(f'Replay case ordering differs at index {index}')
            reconstructed = [point for segment in result['segments'] for point in segment['points']]
            equal = (len(reconstructed) == len(plan) and
                     all(len(a) == len(b) and all(abs(float(x) - float(y)) < 1e-6
                                                 for x, y in zip(a, b))
                         for a, b in zip(reconstructed, plan)))
            digest = hashlib.sha256((directory / snapshot[-1]).read_bytes()).hexdigest()
            rows.append({'case': f'{incident}-{stamp:.3f}', 'costmap_sha256': digest,
                         'pose_age_s': round(pose_age, 3),
                         'nearest_plan_signed_s': round(plan_stamp - stamp, 3),
                         'reconstructed_matches_nearest_plan': equal})
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='Local directory with a.json and valout.json')
    args = parser.parse_args()
    rows = audit(args.directory)
    if len(rows) != 24:
        raise SystemExit(f'Expected 24 selected captures, found {len(rows)}')
    print(json.dumps({'cases': rows, 'summary': {
        'count': len(rows),
        'max_pose_age_s': max(row['pose_age_s'] for row in rows),
        'median_abs_plan_delta_s': statistics.median(abs(row['nearest_plan_signed_s']) for row in rows),
        'max_abs_plan_delta_s': max(abs(row['nearest_plan_signed_s']) for row in rows),
        'exact_plan_matches': sum(row['reconstructed_matches_nearest_plan'] for row in rows),
    }}, indent=2))


if __name__ == '__main__':
    main()
