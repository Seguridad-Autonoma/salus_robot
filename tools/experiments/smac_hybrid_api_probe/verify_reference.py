"""Verify the paired historical paths using only the original SALUS master grids."""
import argparse
import json
from pathlib import Path

from analyze_corridors import evaluate
from vary_starts import variants


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture', type=Path)
    parser.add_argument('--prepare-varied', type=Path)
    parser.add_argument('--results', type=Path)
    parser.add_argument('--varied', action='store_true')
    args = parser.parse_args()
    fixture = json.loads(args.fixture.read_text())
    cases = fixture['cases']
    if args.prepare_varied:
        pairs = []
        for i in range(0, 72, 3):
            for pair in zip(variants(cases[i]), variants(cases[i+1])):
                pairs.extend(pair)
        args.prepare_varied.write_text(json.dumps(dict(fixture, cases=pairs)))
        return
    if not args.results:
        parser.error('results required')
    results = json.loads(args.results.read_text())
    stride = 2 if args.varied else 3
    count = 288 if args.varied else 24
    if len(results) != len(cases) or len(cases) < count * stride:
        raise ValueError('incomplete result set')
    accepted = [set(), set()]
    for i in range(count):
        index = i * stride
        base = cases[index]
        for v in (0, 1):
            case, result = cases[index+v], results[index+v]
            if (case['name'] != result['name'] or any(
                    case[field] != base[field] for field in ('start', 'goals', 'map'))):
                raise ValueError('unpaired requests')
            if evaluate(base, result, args.fixture.parent)[0] == 'path_healthy':
                accepted[v].add(i)
    lost = sorted(accepted[0] - accepted[1])
    print(f'base={len(accepted[0])}/{count} enhanced={len(accepted[1])}/{count} lost={lost}')
    if lost or (not args.varied and (len(accepted[1]) < 23 or 7 not in accepted[1])):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
