"""Analyze passive JSONL. Never sends commands. No hardware or ROS required."""
import argparse
from collections import Counter
from datetime import datetime
import json
import math
from statistics import median


def hall_patterns(rows):
    from pathlib import Path
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/salus_control/salus_control'))
    from traction_patterns import HallPatterns
    report = HallPatterns()
    for r in rows:
        if r[1] == 'trace':
            report.add(r[2])
    return report.flush()


def summary(records):
    rows = sorted(records, key=lambda r: r[0])
    kinds = Counter(r[1] for r in rows)
    summary = dict(samples=dict(kinds), hall_patterns=hall_patterns(rows), runs=[])
    runs = summary['runs']
    commands = [r for r in rows if r[1] == 'c']
    segments = []
    previous = None
    for r in commands:
        if r[2] and not r[4]:
            if (not previous or r[0] - previous[0] > .25 or r[2] != previous[2]
                    or r[5] != previous[5] or previous[4]):
                segments.append([r])
            else:
                segments[-1].append(r)
        previous = r

    for seg in segments:
        start, stop = seg[0][0], seg[-1][0]
        target = abs(seg[0][2])
        if stop - start < .25:
            continue
        window = [r for r in rows if start <= r[0] <= stop]
        wheel = [r for r in window if r[1] == 'd' and all(r[8:11]) and r[12] and not r[6]]
        trace = [r[2] for r in window if r[1] == 'trace']
        moving = next((r[0] for r in wheel if r[2] > .05), None)
        run = dict(start_unix_s=start, time=datetime.fromtimestamp(start).isoformat(),
                   span_s=round(stop-start, 3), requested_mps=seg[0][2], source=seg[0][5],
                   wheel_n=len(wheel), trace_n=len(trace),
                   peak_mps=max((r[2] for r in wheel), default=None),
                   first_motion_s=round(moving-start, 3) if moving is not None else None)
        runs.append(run)
        reasons = run['limitations'] = []
        if stop-start < 5:
            reasons.append('shorter_than_5s')
        if not wheel or wheel[0][2] > .05:
            run['first_motion_s'] = None
            reasons.append('no_stationary_start')
        if not wheel or len(wheel) < (stop-start)*8:
            reasons.append('wheel_coverage')
        if any(abs(r[3]) > 3 for r in wheel) or any(abs(r[3]) > .01 for r in seg):
            reasons.append('turn')
        if any(r[4] for r in wheel):
            reasons.append('braking')
        quality = [r for r in window if r[1] == 'quality']
        gps = [r[2] for r in window if r[1] == 'gps' and r[0] >= start+2
               and r[2] is not None and 0 <= r[0]-r[3] <= .5]
        if (len(quality) < max(1, .75*(stop-start)) or any(r[2] != 5 for r in quality)
                or len(gps) < max(4, stop-start-2)):
            reasons.append('insufficient_fixed_gnss')
        else:
            run['gnss_median_mps'] = round(median(gps), 3)
        if not trace:
            reasons.append('missing_pid')
        if trace:
            if (len(trace) < 6*(stop-start) or
                    any(t['missing'] != 0 or t['delta'] is None or t['drive_age_ms'] > 100
                        for t in trace)):
                reasons.append('trace_gap_or_old')
            run['hall'] = dict(sum((Counter(t['delta']) for t in trace if t['delta']), Counter()))
            run['duty_range'] = [min(t['duty'] for t in trace), max(t['duty'] for t in trace)]
            run['flags'] = dict(Counter(v for t in trace for v in t['flags']))
            stable = [t for t in trace if t['rx_unix_s'] >= start+2]
            if not stable or any(t['target'] is None or abs(t['target']-seg[0][2]) > .002
                                 or t['ramp'] is None or abs(t['ramp']-target) > .01
                                 or t['filtered'] is None or t['source'] != 'pi'
                                 or t['brake'] or t['mode'] or 'feedback' not in t['flags']
                                 or set(t['flags']) & {'inhibited', 'switching', 'launch', 'stall'}
                                 for t in stable):
                reasons.append('unstable_or_intervened')
            if any('saturated' in t['flags'] or 'i_clamped' in t['flags'] for t in stable):
                reasons.append('limited_output')
            if any(v for k, v in run['hall'].items() if k != 'ok'):
                reasons.append('hall_rejections')
            if not reasons:
                errors = [target-t['filtered'] for t in stable]
                run['tail_signed_error_mps'] = round(median(errors), 4)
                run['tail_rmse_mps'] = round(math.sqrt(sum(e*e for e in errors)/len(errors)), 4)
                run['tail_wheel_minus_gnss_mps'] = round(
                    median(t['filtered'] for t in stable)-run['gnss_median_mps'], 4)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input')
    args = parser.parse_args()
    with open(args.input) as f:
        print(json.dumps(summary(json.loads(line) for line in f), indent=2, allow_nan=False))
