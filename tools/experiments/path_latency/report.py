"""Join RMW calls and single-threaded Python callback intervals on one host."""
import argparse
from collections import Counter
from math import ceil
from pathlib import Path


def analyze(events, log):
    sends = {}
    requests = {}
    callbacks = {}
    rows = []
    for line in log:
        if 'EVAL_TIMING ' in line:
            start, stop, context, *_ = line.split('EVAL_TIMING ')[1].split()
            callbacks[int(start)] = (int(stop), context)
    for line in sorted(events, key=lambda line: int(line.split()[4])):
        stage, pid, ptr, seq, start, end, source, received, rc = line.split()
        if int(rc):
            raise ValueError(line)
        key = (pid, ptr, seq)
        start, end, source, received = map(int, (start, end, source, received))
        if stage == 'send':
            if key in sends:
                raise ValueError('duplicate client sequence')
            row = dict(sent=start, sent_end=end, seq=seq)
            sends[key] = row
            rows.append(row)
        elif stage == 'take':
            # Clients reuse sequence numbers. Match the origin timestamp within send().
            matches = [r for r in rows if r['seq'] == seq and
                       r['sent'] <= source <= r['sent_end']]
            if len(matches) != 1 or key in requests:
                raise ValueError('ambiguous request')
            row = requests[key] = matches[0]
            row.update(taken=end)
        elif stage == 'reply':
            row = requests.pop(key)
            row.update(reply=start, reply_end=end)
            hits = [t for t in callbacks if row['taken'] <= t <= start]
            if len(hits) == 1:
                t = hits[0]
                stop, context = callbacks[t]
                row.update(begin=t, stop=stop, context=context)
        elif stage == 'read':
            row = sends[key]
            row.update(read=end)
            if 0 < source <= received <= end:
                row.update(arrived=received)
    return rows


def summarize(rows):
    print('requests', len(rows), 'missing', {
        stage: sum(stage not in row for row in rows)
        for stage in ('taken', 'begin', 'reply', 'read')})
    print('contexts', Counter(row.get('context') for row in rows))
    for start, end in [('sent', 'taken'), ('taken', 'begin'), ('begin', 'stop'),
                       ('stop', 'reply'), ('reply', 'arrived'), ('arrived', 'read'),
                       ('reply', 'read'), ('sent', 'read')]:
        ms = sorted((r[end] - r[start]) / 1e6 for r in rows if {start, end} <= r.keys())
        if ms:
            print(start, end, len(ms), *[round(ms[ceil(q * len(ms)) - 1], 3)
                                        for q in (.5, .95, .99, 1)])


def mission_counts(log, bypass):
    """Count transitions, not individual brake messages."""
    codes = Counter(line.split()[2] for line in bypass if line.startswith('event '))
    counts = {key: codes[key] for key in (
        'PATROL_MISSION_STARTED', 'ROUTE_CHECKPOINT_REACHED', 'ROUTE_CHECKPOINT_SKIPPED',
        'ROUTE_BLOCKED_WAITING', 'ROUTE_BLOCKED_WAITING_DATA', 'GOAL_RESULT_ABORTED')}
    patterns = {
        'timeouts': 'timed out while executing service call to /path_health/evaluate',
        'reset_failed': 'path admission reset failed',
        'stale_odometry': 'POLO_MOTION state=stale_odometry',
        'no_progress': 'Failed to make progress',
        'process_died': 'process has died',
    }
    counts.update(dict.fromkeys(patterns, 0))
    for line in log:
        for name, pattern in patterns.items():
            counts[name] += int(pattern in line)
    return counts


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--limit', type=int)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    for run in args.runs:
        print(run, 'n p50 p95 p99 max (ms)')
        with (run / 'events').open() as events, (run / 'log').open() as log:
            summarize(analyze(events, log)[:args.limit])
        if (run / 'bypass.log').exists():
            with (run / 'log').open() as log, (run / 'bypass.log').open() as bypass:
                print('full run', mission_counts(log, bypass))
