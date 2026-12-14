"""Check recorded short EKF scenarios against the stated acceptance limits."""
import csv
import math
from pathlib import Path
import sys

from summarize_matrix import verify_initial_yaw


FILES = ('ekf-180-1_6ms.csv', 'ekf-180-heading-delay.csv',
         'ekf-180-rtk-delayed.csv', 'ekf-180-curve.csv')


def yaw_error(row):
    delta = math.radians(float(row['yaw_deg']) - float(row.get('truth_yaw_deg') or 0.))
    return abs(math.degrees(math.atan2(math.sin(delta), math.cos(delta))))


def check(path):
    with path.open(newline='') as stream:
        observations = list(csv.DictReader(stream))
    verify_initial_yaw(observations, 180)
    rows = [row for row in observations if row['mode'] == 'corrected' and row['estimated_x']]
    if not rows:
        raise AssertionError(f'{path}: no EKF observations')
    first = next((float(row['t']) for row in rows if row['course_valid'] == 'True'), None)
    if first is None:
        raise AssertionError(f'{path}: no valid heading')
    convergence = next((float(row['t'])-first for row in rows
                        if float(row['t']) >= first and yaw_error(row) <= 5.), None)
    last = rows[-1]
    position_error = math.hypot(float(last['gps_x'])-float(last['estimated_x']),
                                float(last.get('gps_y') or 0.)-float(last['estimated_y']))
    if not (position_error <= .5 and yaw_error(last) <= 5 and convergence is not None
            and convergence <= 5 and last['state'] == 'TRACKING'):
        raise AssertionError(f'{path}: position={position_error} yaw={yaw_error(last)} '
                             f'convergence={convergence} state={last["state"]}')
    print(f'{path.name}: position={position_error:.4f} m, yaw={yaw_error(last):.4f}°, '
          f'convergence={convergence:.2f} s, TRACKING')


if __name__ == '__main__':
    root = Path(sys.argv[1])
    for filename in FILES:
        check(root/filename)
