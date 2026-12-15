"""Build a private, isolated simulation fixture from the final WP49 snapshot."""
import argparse
import json
import math
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('replay', 'profile', 'output'):
        parser.add_argument(arg, type=Path)
    parser.add_argument('mode', choices=['stopped', 'approach', 'early'])
    parser.add_argument("--lateral", type=float, default=0.)
    parser.add_argument("--heading-deg", type=float, default=0.)
    args = parser.parse_args()
    case = json.loads((args.replay / 'val.json').read_text())['cases'][21]
    waypoints = yaml.safe_load((args.profile / 'route_fixture_relative.yaml').read_text())[
        'waypoints_relative_to_datum']
    # Historical expanded mission index 74 matches input index 48, confirmed
    # by offsets to the previous and following checkpoints, not by label.
    gx, gy, _ = case['goals'][0]
    ox = waypoints[48]['east_m'] - gx
    oy = waypoints[48]['north_m'] - gy
    grid = case['map']
    cells = (args.replay / case['cost_file']).read_bytes()
    size = grid['resolution']
    assert len(cells) == grid['width'] * grid['height']
    parts = []
    for i, value in enumerate(cells):
        if value != 254:
            continue
        x = grid['origin_x'] + ox + (i % grid['width'] + .5) * size
        y = grid['origin_y'] + oy + (i // grid['width'] + .5) * size
        body = (f'<pose>{x} {y} 1 0 0 0</pose><geometry><box>'
                f'<size>{size} {size} 2</size></box></geometry>')
        for tag in ('collision', 'visual'):
            parts.append(f'<{tag} name="{tag}_{i}">{body}</{tag}>')
    model = '<model name="recorded_cells"><static>true</static><link name="walls">'
    model += ''.join(parts) + '</link></model>'
    world = (args.profile / 'free_georeferenced_private.world').read_text()
    assert world.count('</world>') == 1 and parts
    (args.output / 'replay.world').write_text(world.replace('</world>', model + '</world>'))
    x, y, yaw = case['start']
    x, y = x + ox, y + oy
    first = 48
    if args.mode != 'stopped':
        index = 46 if args.mode == 'approach' else 44
        first = index + 1
        x, y = waypoints[index]['east_m'], waypoints[index]['north_m']
        yaw = math.atan2(waypoints[first]['north_m'] - y, waypoints[first]['east_m'] - x)
    x -= args.lateral * math.sin(yaw)
    y += args.lateral * math.cos(yaw)
    yaw += math.radians(args.heading_deg)
    replacements = dict(world='/polo/replay.world', spawn_x=x, spawn_y=y, spawn_yaw=yaw,
                        web_waypoints_file='/polo/waypoints_private.yaml')
    lines = (args.profile / 'launch_args_private.txt').read_text().splitlines()
    for i, line in enumerate(lines):
        key = line.partition(':=')[0]
        if key in replacements:
            lines[i] = f'{key}:={replacements[key]}'
    (args.output / 'launch.txt').write_text('\n'.join(lines) + '\n')
    (args.output / 'waypoints_private.yaml').write_bytes(
        (args.profile / 'waypoints_private.yaml').read_bytes())
    mission = 'patrol_mission_private.json'
    data = json.loads((args.profile / mission).read_text())
    doc = data['PatrullaSencillaPolo']
    doc['waypoints'] = doc['waypoints'][first:50]
    (args.output / mission).write_text(json.dumps(data))
    print(f'{len(parts)//2} static boxes, {len(doc["waypoints"])} original waypoints')


if __name__ == '__main__':
    main()
