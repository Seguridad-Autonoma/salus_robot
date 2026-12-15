"""Compare ground truth with the last published plan before each traced acceptance."""
import argparse
import json
import re
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--wp22', action='store_true')
    parser.add_argument('--profile', type=Path)
    parser.add_argument("--box-offset", type=float, nargs=2, default=(0., 0.))
    args = parser.parse_args()
    trace = [json.loads(line) for line in (args.directory / 'trace.jsonl').read_text().splitlines()]
    if args.wp22:
        events = (args.directory / 'bypass.log').read_text().splitlines()
        skip = next(float(line.split()[1]) for line in events
                    if ' ROUTE_CHECKPOINT_SKIPPED ' in line and "'input_index': '20'" in line)
        trace = [row for row in trace if abs(row[2] - skip) <= 40]
    plans = [(t, p) for t, k, _, frame, p in trace if k == 'plan' and frame == 'map' and p]
    actual = [p for _, k, _, frame, p in trace if k == 'truth' and frame == 'map']
    events = (args.directory / 'decisions.log').read_text().splitlines()
    accepted = []
    for line in events:
        match = re.search(r'\[([0-9]+\.[0-9]+)\].*planner=(\w+) event=accepted', line)
        if not match:
            continue
        t = float(match.group(1))
        candidates = [p for stamp, p in plans if 0 <= t-stamp < .5]
        if candidates:
            accepted.append((match.group(2), candidates[-1]))
    if args.wp22:
        import yaml
        pt = yaml.safe_load((args.profile / 'route_fixture_relative.yaml').read_text())[
            'waypoints_relative_to_datum'][20]
        cx, cy = pt['east_m'], pt['north_m']
        title = 'WP22 · Entorno del punto ocupado'
        span = 60.
        cy += 4.
    else:
        cx, cy = 54., 86.
        title = 'WP49 · Llegada desde el tramo previo con un obstáculo adicional'
        span = 90.
    if not actual or not accepted:
        raise RuntimeError('no corresponding trace found')
    image = Image.new('RGB', (1440, 540), '#f0f5f7')
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype('DejaVuSans.ttf', 18)
    bold = ImageFont.truetype('DejaVuSans-Bold.ttf', 24)
    draw.text((34, 20), title, font=bold, fill='#132942')
    panel = Image.new('RGB', (1370, 360), 'white')
    plot = ImageDraw.Draw(panel)
    scale = 1370 / span

    def xy(p):
        return 685+(p[0]-cx)*scale, 180-(p[1]-cy)*scale

    def box(x, y, width, height):
        plot.rectangle([xy((x-width/2, y+height/2)), xy((x+width/2, y-height/2))], fill='#b84937')

    if args.wp22:
        box(cx + args.box_offset[0], pt["north_m"] + args.box_offset[1], 1.6, 2)
    else:
        import xml.etree.ElementTree as ET
        root = ET.parse(args.directory / 'replay.world')
        for pose in root.findall(".//model[@name='recorded_cells']/link/collision/pose"):
            x, y, *_ = map(float, pose.text.split())
            box(x, y, .25, .25)
        if 'data: true' in (args.directory / 'extra.log').read_text():
            box(80, 84.4, 1.6, 2)
    for name, path in reversed(accepted):
        plot.line([xy(p) for p in path], width=8, fill='#945bc0' if name == 'GridBased' else '#77a2c0')
    plot.line([xy(p) for p in actual], width=3, fill='#005b45')
    plot.line([(25, 330), (25+scale*5, 330)], width=3, fill='#132942')
    plot.text((25, 300), '5 m', font=font, fill='#132942')
    image.paste(panel, (35, 72))
    draw.text((35, 449), 'Verde · recorrido Gazebo     Violeta · GridBased     Azul · DirectCandidate     Rojo · obstáculos modelados',
              font=font, fill='#132942')
    draw.text((35, 486), 'Planes publicados hasta 0,5 s antes de cada aceptación, asociados por tiempo. Norte hacia arriba.',
              font=font, fill='#132942')
    image.save(args.output)


if __name__ == '__main__':
    main()
