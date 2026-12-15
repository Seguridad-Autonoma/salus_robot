#!/usr/bin/env python3
"""Build a private alternating benchmark manifest from the offline replay."""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    source = json.loads((args.directory / 'val.json').read_text())
    cases = source['cases']
    if len(cases) < 72:
        raise ValueError('expected 24 historical cases with three variants each')
    expanded = []
    for iteration in range(32):
        for index in range(24):
            # Alternate which variant runs first across cases and repetitions.
            order = (False, True) if (iteration + index) % 2 == 0 else (True, False)
            for enabled in order:
                case = dict(cases[index * 3])
                case['name'] = f'{iteration}:{index}:{int(enabled)}'
                case['apply_clearance'] = enabled
                expanded.append(case)
    output = args.directory / 'bench.json'
    with output.open('x') as stream:
        json.dump({'planner': source['planner'], 'cases': expanded}, stream)
    print(f'Created {len(expanded)} cases in {output}; first two rounds are warm-up')


if __name__ == '__main__':
    main()
