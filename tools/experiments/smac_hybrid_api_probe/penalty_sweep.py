#!/usr/bin/env python3
"""Explore GridBased cost penalties on already-derived private replay maps.

Run inside the original replay directory with trial.py, reproduce and ROS
interfaces available. This is a screening experiment, not a timing benchmark.
"""
import json
import statistics
import subprocess
from pathlib import Path

from trial import check


def points(result):
    return [p for segment in result['segments'] for p in segment['points']]


def main():
    source = json.loads(Path('val.json').read_text())
    original = source['cases']
    baseline_results = json.loads(Path('valout.json').read_text())
    baseline = [check(original[i * 3], points(baseline_results[i * 3]))[0] == 'path_healthy'
                for i in range(24)]
    cases = [original[i * 3 + 1] for i in range(24)]
    for penalty in (1., 1.5, 2., 2.5, 3., 3.5, 4., 5.):
        # Entire inputs and outputs remain in the private replay directory.
        Path('penalty-in.json').write_text(json.dumps({
            'planner': {**source['planner'], 'cost_penalty': penalty}, 'cases': cases}))
        with Path('penalty-run.log').open('w') as log:
            subprocess.run(['./reproduce', 'penalty-in.json', 'penalty-out.json'],
                           stdout=log, stderr=log, check=True)
        results = json.loads(Path('penalty-out.json').read_text())
        passed = [result['ok'] and check(original[i * 3], points(result))[0] == 'path_healthy'
                  for i, result in enumerate(results)]
        last = results[7]
        length = sum(s['length'] for s in last['segments']) if last['ok'] else None
        median = statistics.median(r['ms'] for r in results)
        print(json.dumps({'cost_penalty': penalty, 'accepted': sum(passed),
                          'baseline_regressions': sum(a and not b for a, b in zip(baseline, passed)),
                          'wp49_final_accepted': passed[7], 'wp49_final_length_m': length,
                          'median_search_ms_single_run': median}), flush=True)


if __name__ == '__main__':
    main()
