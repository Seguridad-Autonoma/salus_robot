#!/usr/bin/env python3
"""Summarize recorded 2 Hz EKF comparisons and check nominal criteria."""
import argparse
import csv
import json
import math
from pathlib import Path


ANGLES = (0, 45, 90, 135, 180, -90, -135)


def verify_initial_yaw(rows, angle):
    for mode in ('direct', 'previous', 'corrected'):
        baseline = [float(r['yaw_deg']) for r in rows if r['mode'] == mode
                    and 2 <= float(r['t']) < 10 and r['yaw_deg']]
        if len(baseline) < 10 or not all(
                abs((yaw - angle + 180) % 360 - 180) <= 1 for yaw in baseline):
            raise ValueError(f'{mode}: initial yaw {angle}° not confirmed before motion')


def analyze(rows, mode):
    samples = [r for r in rows if r['mode'] == mode and r['estimated_x']]
    if not samples:
        raise ValueError(f'no EKF output for {mode}')
    first_course = next((float(r['t']) for r in samples if r['course_valid'] == 'True'), None)
    if first_course is None:
        raise ValueError('no course estimate')
    converged = next((float(r['t']) for r in samples
                      if float(r['t']) >= first_course and abs(float(r['yaw_deg'])) <= 5.), None)
    final = samples[-1]
    return {
        'final_position_error_m': math.hypot(float(final['gps_x'])-float(final['estimated_x']), float(final['estimated_y'])),
        'final_heading_error_deg': abs(float(final['yaw_deg'])),
        'heading_convergence_s': None if converged is None else converged-first_course,
        'final_state': final['state'],
        'position_discrepancy_rejects': sum(r['reason'] == 'position_discrepancy' for r in samples),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    summary = {}
    for angle in ANGLES:
        path = args.directory/f'ekf-{angle}-2hz.csv'
        with path.open(newline='') as stream:
            rows = list(csv.DictReader(stream))
        verify_initial_yaw(rows, angle)
        result = {mode: analyze(rows, mode) for mode in ('direct', 'previous', 'corrected')}
        corrected = result['corrected']
        if not (corrected['final_position_error_m'] <= .5 and corrected['final_heading_error_deg'] <= 5
                and corrected['heading_convergence_s'] is not None and corrected['heading_convergence_s'] <= 5
                and corrected['final_state'] == 'TRACKING' and corrected['position_discrepancy_rejects'] == 0):
            raise SystemExit(f'acceptance failure for {angle}: {corrected}')
        summary[str(angle)] = result
    text = json.dumps(summary, indent=2, sort_keys=True)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text+'\n')
    print('All seven synthetic nominal scenarios met their asserted thresholds.')


if __name__ == '__main__':
    main()
