#!/usr/bin/env python3
"""Render private offline replay maps and paths without absolute coordinates."""
import argparse
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output_directory', type=Path)
    parser.add_argument('--fixture')
    parser.add_argument('--results')
    parser.add_argument('--label', default='WP49')
    parser.add_argument('--case', type=int, default=7)
    parser.add_argument('--synthetic', action='store_true', help='render paired corridor results')
    args = parser.parse_args()
    if not 0 <= args.case < 24:
        parser.error('case must be in 0..23')
    cases = json.loads((args.directory / (args.fixture or ('corridors.json' if args.synthetic else 'val.json'))).read_text())['cases']
    results = json.loads((args.directory / (args.results or ('corridors-out.json' if args.synthetic else 'valout.json'))).read_text())
    base = (2 if args.synthetic else 3) * args.case
    grid = cases[base]['map']
    width, height, resolution = grid['width'], grid['height'], grid['resolution']
    paths = [(results[index]['points'] if 'points' in results[index] else
              [p for seg in results[index]['segments'] for p in seg['points']])
             for index in (base, base + 1)]
    if not all(paths):
        raise ValueError('both paths are required')
    for index in (base, base + 1):
        if cases[index]['name'] != results[index]['name']:
            raise ValueError('fixture/results mismatch')
    maps = [(args.directory / cases[index]['cost_file']).read_bytes() for index in (base, base + 1)]
    if any(len(data) != width * height for data in maps):
        raise ValueError('map size mismatch')
    points = paths[0] + paths[1]
    xmin, xmax = min(p[0] for p in points) - 3., max(p[0] for p in points) + 3.
    ymin, ymax = min(p[1] for p in points) - 3., max(p[1] for p in points) + 3.
    pw, ph = 700, 395
    scale = min(pw / (xmax - xmin), ph / (ymax - ymin))
    xmid, ymid = (xmin + xmax) / 2, (ymin + ymax) / 2
    font = ImageFont.truetype('DejaVuSans.ttf', 17)
    bold = ImageFont.truetype('DejaVuSans-Bold.ttf', 20)
    small = ImageFont.truetype('DejaVuSans.ttf', 14)
    args.output_directory.mkdir(parents=True, exist_ok=True)
    def draw_image(filename, title, map_indices, path_indices):
        image = Image.new('RGB', (1480, 550), '#f3f6fa')
        draw = ImageDraw.Draw(image)
        draw.text((25, 14), title, font=bold, fill='#102b46')
        for panel, (map_index, path_index) in enumerate(zip(map_indices, path_indices)):
            left, top = 25 + panel * 730, 76
            draw.rectangle((left, top, left + pw, top + ph), fill='white', outline='#aab8c5')
            def pos(x, y):
                return (left + pw / 2 + (x - xmid) * scale,
                        top + ph / 2 - (y - ymid) * scale)
            minx = max(0, math.floor((xmid - pw / (2 * scale) - grid['origin_x']) / resolution))
            maxx = min(width - 1, math.ceil((xmid + pw / (2 * scale) - grid['origin_x']) / resolution))
            miny = max(0, math.floor((ymid - ph / (2 * scale) - grid['origin_y']) / resolution))
            maxy = min(height - 1, math.ceil((ymid + ph / (2 * scale) - grid['origin_y']) / resolution))
            for y in range(miny, maxy + 1):
                for x in range(minx, maxx + 1):
                    cost = maps[map_index][y * width + x]
                    if cost == 255 or cost == 0:
                        continue
                    color = '#c92c2c' if cost == 254 else (255, 246 - cost // 2, 233 - 9 * cost // 10)
                    xx = grid['origin_x'] + x * resolution
                    yy = grid['origin_y'] + y * resolution
                    a, b = pos(xx, yy + resolution), pos(xx + resolution, yy)
                    draw.rectangle((a[0], a[1], b[0], b[1]), fill=color)
            path = [pos(p[0], p[1]) for p in paths[path_index]]
            draw.line(path, fill='white', width=8, joint='curve')
            draw.line(path, fill=('#7140b2' if path_index == 0 else '#00866c'), width=4, joint='curve')
            x, y = path[0]; draw.ellipse((x-5,y-5,x+5,y+5), fill='#193b59')
            draw.text((left, 46), ['Base', 'Preferencia adicional'][panel], font=font, fill='#102b46')
            bar = 2 * scale
            draw.line((left + 18, top + ph - 22, left + 18 + bar, top + ph - 22), fill='#102b46', width=3)
            draw.text((left + 18, top + ph - 44), '2 m', font=small, fill='#102b46')
        draw.text((25, 490), 'Rojo · obstáculo letal    Ámbar más intenso · mayor costo    Punto oscuro · inicio', font=font, fill='#344e66')
        draw.text((25, 517), 'Cálculo offline con la misma escala y orientación en ambos paneles.', font=small, fill='#344e66')
        image.save(args.output_directory / filename)
    if args.synthetic:
        name = cases[base]['name'].removesuffix('-base')
        draw_image('pasillo-sintetico-offline.png', f'Pasillo sintético {name} · rutas offline', (0, 0), (0, 1))
        print('Created one synthetic offline comparison')
    else:
        draw_image(f'{args.label.lower()}-rutas-offline.png', f'{args.label} · Rutas sobre el mapa original', (0, 0), (0, 1))
        draw_image(f'{args.label.lower()}-costmaps-offline.png', f'{args.label} · Costos originales y derivados', (0, 1), (1, 1))
        print('Created two anonymized offline comparisons')


if __name__ == '__main__':
    main()
