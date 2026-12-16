"""Perturb the starting pose in the local frame, keeping the goal and walls fixed."""
import argparse
import json
import math
from pathlib import Path


def variants(case):
    x, y, yaw = case['start']
    label, suffix = case['name'].rsplit('-', 1)
    for axis, values in [('forward', (-.50, -.25, .25, .50)),
                         ('left', (-.50, -.25, .25, .50)),
                         ('yaw', (-10, -5, 5, 10))]:
        for value in values:
            angle = yaw + (math.pi / 2 if axis == 'left' else 0)
            if axis == 'yaw':
                start = [x, y, yaw + math.radians(value)]
            else:
                start = [x + value * math.cos(angle), y + value * math.sin(angle), yaw]
            yield dict(case, name=f'{label}/{axis}{value:+g}-{suffix}', start=start)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    for name in ('corridors', 'official-corridors'):
        fixture = json.loads((args.directory / f'{name}.json').read_text())
        cases = fixture['cases']
        fixture['cases'] = [case for i in range(0, len(cases), 2)
                            for pair in zip(variants(cases[i]), variants(cases[i+1]))
                            for case in pair]
        (args.directory / f'{name}-varied.json').write_text(json.dumps(fixture))


if __name__ == '__main__':
    main()
