"""Replay private JSONL offline. Emit only aggregates, never positions or source IDs."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
from dataclasses import replace
import json
import math
import sys

from salus_localization.float_position import FloatPosition, Sample, WheelTrace


def stamp(data):
    time = data.get('header', data)['stamp']
    return time['sec']+time['nanosec']/1e9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stationary-start', type=float, required=True,
                        help='Epoch at start of a known stationary interval (seconds)')
    args = parser.parse_args()
    gps = '/odometry/gps'
    status = '/salus/hardware/gnss_primary/rtk_status'
    local = '/odometry/local_global'
    drive = '/controller/drive_telemetry'
    imu = '/imu/data'
    fix = '/salus/gps/fix'
    global_odom = '/odometry/global'
    rows = defaultdict(dict)
    for line in sys.stdin:
        _, topic, data = json.loads(line)
        if topic in (gps, status, local, drive, imu, fix, global_odom):
            rows[topic][stamp(data)] = data
    times = {k: sorted(v) for k, v in rows.items()}

    def prior(k, t, limit):
        idx = bisect_right(times[k], t)-1
        if idx >= 0 and t-times[k][idx] <= limit:
            return rows[k][times[k][idx]]
        return None

    observed, relative, displaced = FloatPosition(), FloatPosition(), FloatPosition()
    actual, trial, offset = Counter(), Counter(), Counter()
    origin = None
    trace = WheelTrace()
    for t in times[gps]:
        r = prior(status, t, 1.5)
        if r is None or r['fix_quality'] != 4:
            observed.reset()
            relative.reset()
            displaced.reset()
            actual['missing_or_not_float'] += 1
            continue
        g = rows[gps][t]
        pos = g['pose']['pose']['position']
        xy = pos['x'], pos['y']
        c = g['pose']['covariance']
        d, o, i = prior(drive, t, .5), prior(local, t, .3), prior(imu, t, .5)
        f, base = prior(fix, t, .1), prior(global_odom, t, .12)
        motion = bool(d and i and o and f and d['fresh'] and d['speed_valid']
                      and not d['reverse_requested'] and f['status']['status'] >= 0
                      and abs(d['speed_mps_measured']-o['twist']['twist']['linear']['x']) <= .25
                      and abs(i['angular_velocity']['z']) <= .1
                      and abs(o['twist']['twist']['angular']['z']-i['angular_velocity']['z']) <= .08)
        p = base['pose']['pose']['position'] if base else dict(x=math.nan, y=math.nan)
        sample = Sample(t, t, stamp(r), r['source_id'], r['received_count'], r['crc_error_count'],
                        r['correction_age_s'], r['corrections_fresh'] and r['acquisition_state'] == 3
                        and r['delivery_state'] == 2, xy, (p['x'], p['y']), (c[0], c[7]), motion)
        actual[observed.observe(sample).reason] += 1
        if not 0 <= t-args.stationary_start < 12:
            continue
        if not motion or abs(d['speed_mps_measured']) > .03:
            raise ValueError('Selected interval lacks stationary evidence')
        if origin is None:
            # Counterfactual relative test only. No FIXED transition was recorded.
            origin = xy
            trace.start(t, xy, 0., d['speed_mps_measured'])
            for policy in (relative, displaced):
                policy.fixed(t, sample.source, sample.count, sample.crc)
            continue
        if trace.stamp is None:
            raise ValueError('No continuous wheel coverage')
        for u in times[drive][bisect_right(times[drive], trace.stamp):bisect_right(times[drive], t)]:
            wheel = rows[drive][u]
            gyro = prior(imu, u, .3)
            if (gyro is None or not wheel['fresh'] or not wheel['speed_valid']
                    or wheel['reverse_requested'] or abs(wheel['speed_mps_measured']) > .03):
                raise ValueError('Missing stationary wheel or gyro evidence')
            trace.advance(u, wheel['speed_mps_measured'], gyro['angular_velocity']['z'])
        trial[relative.with_trace(replace(sample, reference=origin), trace).reason] += 1
        moved = replace(sample, reference=origin, position=(xy[0]+1., xy[1]))
        offset[displaced.with_trace(moved, trace).reason] += 1
    print('GPS observations', len(times[gps]), 'typed statuses', len(times[status]))
    print('observed', actual)
    print('hypothetical stationary reference', trial, 'one-metre offset', offset)
    assert not actual['float_limited'] and not offset['float_limited'] and trial['float_limited']


if __name__ == '__main__':
    main()
