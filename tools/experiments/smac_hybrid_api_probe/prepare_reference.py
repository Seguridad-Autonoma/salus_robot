"""Generate a private plugin reference using an independent NumPy cost oracle."""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def derive(raw, meta, goal, radius=2., scaling=.9, extent=6.):
    resolution = meta['resolution']
    grid = np.frombuffer(raw, dtype=np.uint8).reshape(meta['height'], meta['width'])
    result = grid.copy()
    pending = set(zip(*np.where(grid == 254)))
    reach = math.ceil(radius / resolution)
    corner_radius = math.hypot(1.05, .38)
    n = math.ceil(corner_radius / resolution)
    seeds = np.zeros_like(grid, dtype=bool)
    while pending:
        component = [pending.pop()]
        for y, x in component:
            for yy in range(y - 1, y + 2):
                for xx in range(x - 1, x + 2):
                    if (yy, xx) in pending:
                        pending.remove((yy, xx))
                        component.append((yy, xx))
        span = np.ptp(component, axis=0).max() * resolution
        if span < extent + 2 * corner_radius:
            for y, x in component:
                seeds[max(0, y - n):y + n + 1, max(0, x - n):x + n + 1] = True
        if span >= extent:
            continue
        for y, x in component:
            sy = slice(max(0, y - reach), min(grid.shape[0], y + reach + 1))
            sx = slice(max(0, x - reach), min(grid.shape[1], x + reach + 1))
            rows, cols = np.ogrid[sy, sx]
            dist = np.hypot(rows - y, cols - x) * resolution
            cost = np.where(dist <= radius, 252 * np.exp(-scaling * np.maximum(0, dist - .43)), 0)
            np.maximum(result[sy, sx], cost.astype(np.uint8), out=result[sy, sx])
    gx = math.floor((goal[0] - meta['origin_x']) / resolution)
    gy = math.floor((goal[1] - meta['origin_y']) / resolution)
    if not (0 <= gx < grid.shape[1] and 0 <= gy < grid.shape[0]):
        raise ValueError('goal outside grid')
    floor = int(result[gy, gx])
    if 0 < floor < 253:
        result = np.maximum(grid, result.astype(np.int16) - floor).astype(np.uint8)
    destination = result[gy, gx]
    for y, x in zip(*np.where(seeds & (grid >= 100) & (grid < 253))):
        sy = slice(max(0, y - n), min(grid.shape[0], y + n + 1))
        sx = slice(max(0, x - n), min(grid.shape[1], x + n + 1))
        rows, cols = np.ogrid[sy, sx]
        inside = np.hypot(rows - y, cols - x) * resolution <= corner_radius
        np.maximum(result[sy, sx], grid[y, x], out=result[sy, sx], where=inside)
    result[gy, gx] = destination
    return result.tobytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture', type=Path)
    parser.add_argument('--corridors', action='store_true')
    args = parser.parse_args()
    data = json.loads(args.fixture.read_text())
    cases = data['cases']
    directory = args.fixture.parent
    stride = 2 if args.corridors else 3
    if len(cases) % stride:
        raise ValueError('incomplete input pairs')
    for i in range(0, len(cases), stride):
        base, enhanced = cases[i:i+2]
        for field in ('map', 'start', 'goals'):
            if base[field] != enhanced[field]:
                raise ValueError(f'unpaired {field}')
        source = (directory / base['cost_file']).read_bytes()
        derived = derive(source, base['map'], base['goals'][0])
        filename = f'{args.fixture.stem}-derived-{i//stride}.bin'
        (directory / filename).write_bytes(derived)
        enhanced['cost_file'] = filename
        enhanced['name'] = base['name'].removesuffix('-base') + '-inflated'
    (directory / f'{args.fixture.stem}-reference.json').write_text(json.dumps(data))


if __name__ == '__main__':
    main()
