#!/usr/bin/env python3
"""Summarize alternating offline Smac timing samples without emitting paths."""
import argparse
import json
import statistics
from pathlib import Path


def p95(values):
    ordered = sorted(values)
    pos = .95 * (len(ordered) - 1)
    lower = int(pos)
    return ordered[lower] + (ordered[min(lower + 1, len(ordered) - 1)] - ordered[lower]) * (pos - lower)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--results', default='bench-out.json', help='result filename in directory')
    parser.add_argument('--fixture', default='bench.json', help='fixture filename in directory')
    parser.add_argument('--reference', default='valout.json', help='reference filename in directory')
    args = parser.parse_args()
    fixtures = json.loads((args.directory / args.fixture).read_text())['cases']
    results = json.loads((args.directory / args.results).read_text())
    reference = json.loads((args.directory / args.reference).read_text())
    if len(fixtures) != len(results):
        raise ValueError('benchmark input/output length mismatch')
    times = {False: [], True: []}
    counts = {}
    mismatches = []
    for case, result in zip(fixtures, results):
        if result['name'] != case['name']:
            raise ValueError('benchmark input/output order mismatch')
        iteration, index, variant = map(int, case['name'].split(':'))
        if variant not in (0, 1) or bool(variant) != case['apply_clearance'] or not 0 <= index < 24:
            raise ValueError('invalid benchmark identifier')
        original = reference[index * 3 + variant]
        expected = [p for segment in original['segments'] for p in segment['points']]
        actual = result['points']
        matches = (original['ok'] == result['ok'] and len(expected) == len(actual) and
                   all(len(a) == len(b) and all(abs(x - y) <= 1e-5 for x, y in zip(a, b))
                       for a, b in zip(expected, actual)))
        if not matches:
            mismatches.append(case['name'])
        if iteration < 2:
            continue
        key = index, variant
        counts[key] = counts.get(key, 0) + 1
        times[bool(variant)].append(result['search_ms'] + result['transform_ms'])
    if len(counts) != 48 or any(count != 30 for count in counts.values()):
        raise ValueError('expected 30 samples per configuration for each of 24 cases')
    stats = {('inflated' if key else 'baseline'): {
        'n': len(values), 'median_ms': statistics.median(values),
        'p95_ms': p95(values), 'max_ms': max(values)} for key, values in times.items()}
    print(json.dumps({'timings': stats, 'path_mismatches': mismatches,
                      'median_change_pct': 100 * (stats['inflated']['median_ms'] /
                                                  stats['baseline']['median_ms'] - 1),
                      'p95_change_pct': 100 * (stats['inflated']['p95_ms'] /
                                               stats['baseline']['p95_ms'] - 1)}, indent=2))


if __name__ == '__main__':
    main()
