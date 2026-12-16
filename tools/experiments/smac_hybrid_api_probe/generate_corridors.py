#!/usr/bin/env python3
"""Generate anonymized synthetic corridor maps for offline Smac comparisons.

Maps have contiguous physical-width wall boundaries and Nav2-like original
inflation. Outputs are synthetic fixtures, not evidence of Gazebo or hardware.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def centerline(geometry, x):
    if geometry == 'straight' or geometry == 'narrowing':
        return np.zeros_like(x) + 20., np.zeros_like(x)
    if geometry == 'oblique':
        return 12. + .35 * x, np.zeros_like(x) + .35
    if geometry == 'curved':
        return 20. + 4. * np.sin(math.pi * (x - 4.) / 32.), 4. * math.pi / 32. * np.cos(math.pi * (x - 4.) / 32.)
    raise ValueError(f'unsupported geometry {geometry}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='new directory for generated files')
    parser.add_argument("--scaling", type=float, default=1.0)
    parser.add_argument('--official-plugin-fixture', action='store_true',
                        help='also write derived maps for the official replay plugin')
    args = parser.parse_args()
    spec = json.loads(Path(__file__).with_name('corridor_fixtures.json').read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    width, height, res = spec['width_cells'], spec['height_cells'], spec['resolution_m']
    x = (np.arange(width) + .5) * res
    y = (np.arange(height) + .5)[:, None] * res
    planner = {'tolerance': .5, 'allow_unknown': True, 'max_planning_time': 6.,
               'max_iterations': 3000000, 'motion_model_for_search': 'DUBIN',
               'minimum_turning_radius': 3., 'angle_quantization_bins': 64,
               'reverse_penalty': 2.8, 'change_penalty': 1.8,
               'non_straight_penalty': 1.15, 'cost_penalty': 3.5, 'smooth_path': False}
    cases = []
    official_cases = []
    for geometry in spec['geometries']:
        center, slope = centerline(geometry, x)
        for corridor_width in spec['corridor_widths_m']:
            local_width = np.full_like(x, corridor_width)
            if geometry == 'narrowing':
                local_width -= .5 * np.exp(-((x - 20.) / 3.) ** 2)
            distance = np.abs(y - center) / np.sqrt(1. + slope ** 2)
            # A one-cell-thick wall spans the map, with no openings at its ends.
            lethal = np.abs(distance - local_width / 2.) <= res * .55
            grid = np.zeros((height, width), dtype=np.uint8)
            radius = spec['global_inflation_radius_m']
            cell_radius = math.ceil(radius / res)
            inscribed = spec['robot_inscribed_radius_m']
            for dy in range(-cell_radius, cell_radius + 1):
                for dx in range(-cell_radius, cell_radius + 1):
                    dist = math.hypot(dx, dy) * res
                    if dist > radius:
                        continue
                    cost = 254 if dist == 0 else 253 if dist <= inscribed else int(
                        252 * math.exp(-spec['global_cost_scaling_per_m'] * (dist - inscribed)))
                    src_y = slice(max(0, -dy), min(height, height - dy))
                    src_x = slice(max(0, -dx), min(width, width - dx))
                    dst_y = slice(max(0, dy), min(height, height + dy))
                    dst_x = slice(max(0, dx), min(width, width + dx))
                    np.maximum(grid[dst_y, dst_x], lethal[src_y, src_x] * np.uint8(cost),
                               out=grid[dst_y, dst_x])
            name = f'{geometry}-{corridor_width:g}'
            filename = f'{name}.bin'
            (args.output / filename).write_bytes(grid.tobytes())
            def pose(xpos):
                cy, tangent = centerline(geometry, np.array([xpos]))
                return [xpos, float(cy[0]), math.atan(float(tangent[0]))]
            common = {'name': name, 'cost_file': filename,
                      'map': {'width': width, 'height': height, 'resolution': res,
                              'origin_x': 0., 'origin_y': 0.},
                      'start': pose(5.125), 'goals': [pose(35.125)]}
            if args.official_plugin_fixture:
                derived = grid.copy()
                for dy in range(-8, 9):
                    for dx in range(-8, 9):
                        dist = math.hypot(dx, dy) * res
                        if dist > 2.0:
                            continue
                        cost = np.uint8(252 * math.exp(-args.scaling * max(0., dist - .43)))
                        src_y = slice(max(0, -dy), min(height, height - dy))
                        src_x = slice(max(0, -dx), min(width, width - dx))
                        dst_y = slice(max(0, dy), min(height, height + dy))
                        dst_x = slice(max(0, dx), min(width, width + dx))
                        np.maximum(derived[dst_y, dst_x], lethal[src_y, src_x] * cost,
                                   out=derived[dst_y, dst_x])
                derived_filename = f'{name}-derived.bin'
                (args.output / derived_filename).write_bytes(derived.tobytes())
            for enabled in (False, True):
                named = name + ('-inflated' if enabled else '-base')
                cases.append({**common, 'name': named, 'apply_clearance': enabled})
                if args.official_plugin_fixture:
                    official_cases.append({**common, 'name': named,
                                           'cost_file': derived_filename if enabled else filename})
    (args.output / 'corridors.json').write_text(json.dumps({'planner': planner, 'cases': cases}, indent=2))
    if args.official_plugin_fixture:
        (args.output / 'official-corridors.json').write_text(
            json.dumps({'planner': planner, 'cases': official_cases}, indent=2))
    print(f'Generated {len(cases)} synthetic requests in {args.output}')


if __name__ == '__main__':
    main()
