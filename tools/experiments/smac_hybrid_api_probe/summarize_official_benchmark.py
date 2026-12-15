#!/usr/bin/env python3
"""Summarize official-plugin A/B timings and compare paths to offline replay."""
import argparse
import json
import statistics
from pathlib import Path


def p95(values):
    values = sorted(values)
    pos = .95 * (len(values) - 1)
    i = int(pos)
    return values[i] + (values[min(i + 1, len(values) - 1)] - values[i]) * (pos - i)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--results', default='official-benchmark-out.json')
    parser.add_argument('--reference', required=True)
    args = parser.parse_args()
    results = json.loads((args.directory / args.results).read_text())
    reference = json.loads((args.directory / args.reference).read_text())
    values = {(variant, metric): [] for variant in (0, 1)
              for metric in ('capture_ms', 'lock_hold_ms', 'transform_ms', 'search_ms', 'total_ms')}
    counts, mismatches = {}, []
    seen = set()
    for result in results:
        iteration, case, variant = map(int, result['name'].split(':'))
        if not 0 <= iteration < 32 or (iteration, case, variant) in seen:
            raise ValueError('duplicate or invalid run')
        seen.add((iteration, case, variant))
        if not 0 <= case < 24 or variant not in (0, 1):
            raise ValueError('invalid case identifier')
        expected = reference[3 * case + variant]
        points = [p for segment in expected['segments'] for p in segment['points']]
        actual = result['points']
        if not (expected['ok'] == result['ok'] and len(points) == len(actual) and
                all(len(a) == len(b) and all(abs(x - y) <= 1e-5 for x, y in zip(a, b))
                    for a, b in zip(points, actual))):
            mismatches.append(result['name'])
        if iteration < 2:
            continue
        key = case, variant
        counts[key] = counts.get(key, 0) + 1
        for metric in ('capture_ms', 'lock_hold_ms', 'transform_ms', 'search_ms', 'total_ms'):
            values[variant, metric].append(result[metric])
    if len(seen) != 1536 or len(counts) != 48 or any(count != 30 for count in counts.values()):
        raise ValueError('expected 30 repetitions per configuration and case')
    stats = {}
    for variant in (0, 1):
        stats['enhanced' if variant else 'baseline'] = {
            metric: {'median': statistics.median(values[variant, metric]),
                     'p95': p95(values[variant, metric]), 'max': max(values[variant, metric])}
            for metric in ('capture_ms', 'lock_hold_ms', 'transform_ms', 'search_ms', 'total_ms')}
    left, right = stats['baseline']['total_ms'], stats['enhanced']['total_ms']
    print(json.dumps({'n_per_variant': sum(count for (_, variant), count in counts.items() if variant == 0),
                      'timings_ms': stats, 'path_mismatch_count': len(mismatches),
                      'path_mismatch_examples': mismatches[:8],
                      'median_change_pct': 100 * (right['median'] / left['median'] - 1),
                      'p95_change_pct': 100 * (right['p95'] / left['p95'] - 1)}, indent=2))


    if mismatches:
        raise SystemExit('path mismatch: timing evidence rejected')


if __name__ == '__main__':
    main()
