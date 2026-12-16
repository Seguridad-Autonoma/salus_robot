#!/usr/bin/env python3
"""Measure sampled rectangle clearance to lethal cell centers and cell squares.

Reads the private offline val.json/valout.json and prints only distances.
Segments are sampled at <= 0.04 m and oriented along the segment, matching the
historical metric. This is an estimate, not a continuous swept-volume check.
Requires numpy. Never writes the private route or costmap to the repository.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def measure(case, result, directory):
    metadata = case['map']
    width, height, res = metadata['width'], metadata['height'], metadata['resolution']
    data = np.frombuffer((directory / case['cost_file']).read_bytes(), dtype=np.uint8)
    if data.size != width * height:
        raise ValueError('incorrect map size')
    ys, xs = np.nonzero(data.reshape(height, width) == 254)
    ox = metadata['origin_x'] + (xs + .5) * res
    oy = metadata['origin_y'] + (ys + .5) * res
    points = [p for segment in result['segments'] for p in segment['points']]
    if len(points) < 2 or not len(ox):
        raise ValueError('missing path or lethal obstacles')
    best_center = best_edge = float('inf')
    half = res / 2
    for a, b in zip(points, points[1:]):
        length = math.dist(a[:2], b[:2])
        if length < 1e-9:
            continue
        c, s = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        # Any cell farther than 5 m from this segment's first point cannot
        # improve a clearance already under 3 m for this 1.05 m footprint.
        near = (ox - a[0]) ** 2 + (oy - a[1]) ** 2 < (5 + length) ** 2
        nx, ny = ox[near], oy[near]
        count = math.ceil(length / .04)
        for n in range(count + 1):
            x, y = a[0] + n / count * length * c, a[1] + n / count * length * s
            dx, dy = nx - x, ny - y
            u, v = dx * c + dy * s, dy * c - dx * s
            center = np.hypot(np.maximum.reduce([np.zeros_like(u), u - 1.05, -.12 - u]),
                              np.maximum(0, np.abs(v) - .38))
            if not center.size:
                continue
            best_center = min(best_center, float(center.min()))
            # A square lies within sqrt(2)*half of its center. A cell whose
            # center cannot improve the current minimum need not be checked.
            selected = center <= best_edge + math.sqrt(2) * half
            if not np.any(selected):
                continue
            u, v, dx, dy = u[selected], v[selected], dx[selected], dy[selected]
            local_half = half * (abs(c) + abs(s))
            overlap_local = ((u + local_half >= -.12) & (u - local_half <= 1.05) &
                             (v + local_half >= -.38) & (v - local_half <= .38))
            rx = np.array([a * c - b * s for a, b in ((-.12, -.38), (-.12, .38),
                                                        (1.05, -.38), (1.05, .38))])
            ry = np.array([a * s + b * c for a, b in ((-.12, -.38), (-.12, .38),
                                                        (1.05, -.38), (1.05, .38))])
            overlap_world = ((dx + half >= rx.min()) & (dx - half <= rx.max()) &
                             (dy + half >= ry.min()) & (dy - half <= ry.max()))
            if np.any(overlap_local & overlap_world):
                best_edge = 0.0
                continue
            distances = []
            # Corners of each cell measured against the oriented rectangle.
            for sx in (-half, half):
                for sy in (-half, half):
                    cu, cv = u + sx * c + sy * s, v + sy * c - sx * s
                    distances.append(np.hypot(np.maximum.reduce([np.zeros_like(cu), cu - 1.05, -.12 - cu]),
                                              np.maximum(0, np.abs(cv) - .38)))
            # Corners of the rectangle measured against each cell square.
            for px, py in zip(rx, ry):
                distances.append(np.hypot(np.maximum(0, np.abs(px - dx) - half),
                                          np.maximum(0, np.abs(py - dy) - half)))
            best_edge = min(best_edge, min(float(d.min()) for d in distances))
    if not math.isfinite(best_edge) or best_center >= 3 or best_edge >= 3:
        raise ValueError('clearance not within the proven local search bound')
    return {'center_m': best_center, 'cell_edge_m': best_edge}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--fixture', default='val.json')
    parser.add_argument('--results', default='valout.json')
    parser.add_argument('--case', type=int, default=7, help='index of historical capture, 0..23')
    args = parser.parse_args()
    if not 0 <= args.case < 24:
        parser.error('case must be in 0..23')
    cases = json.loads((args.directory / args.fixture).read_text())['cases']
    results = json.loads((args.directory / args.results).read_text())
    base = 3 * args.case
    for index in (base, base + 1):
        if cases[index]['name'] != results[index]['name'] or not results[index]['ok']:
            raise ValueError('replay result does not match a successful input')
    print(json.dumps({'case': args.case,
                      'baseline': measure(cases[base], results[base], args.directory),
                      'inflated': measure(cases[base], results[base + 1], args.directory)}, indent=2))


if __name__ == '__main__':
    main()
