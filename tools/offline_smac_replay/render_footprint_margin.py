#!/usr/bin/env python3
"""Render private paired Smac cases with projected Rover footprints.

Usage:
  python3 tools/offline_smac_replay/render_footprint_margin.py \
    --analysis-dir /path/to/analisis-polo-22 \
    --output /path/to/private-output/footprint-margin.svg

This script reads supervisor/input.json and supervisor/results.json from the
private analysis directory and writes only the requested image. It never
copies costmaps or route coordinates into the repository.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace



# Canonical Nav2 rectangle plus its 0.05 m configured padding.
FOOTPRINT = ((1.10, .43), (1.10, -.43), (-.17, -.43), (-.17, .43))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/salus_navigation"))


def footprint(grid, x, y, yaw, padding=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + fx*c - fy*s, y + fx*s + fy*c) for fx, fy in FOOTPRINT]


def expanded_hits_lethal(grid, pose, padding):
    from salus_navigation.restart_clearance import footprint_cells

    cells = footprint_cells(grid, *pose, padding)
    return cells is not None and any(value == 254 for value in cells)


def margin_for_path(grid, points):
    samples = []
    for p, q in zip(points, points[1:]):
        count = max(1, math.ceil(math.dist(p[:2], q[:2]) / .05))
        dyaw = math.remainder(q[2] - p[2], 2 * math.pi)
        samples.extend((p[0] + (q[0]-p[0])*i/count,
                        p[1] + (q[1]-p[1])*i/count,
                        p[2] + dyaw*i/count) for i in range(count))
    samples.append(tuple(points[-1]))
    worst = (float("inf"), None)
    for pose in samples:
        if expanded_hits_lethal(grid, pose, 0.0):
            return 0.0, pose
        lo, hi = 0.0, 6.0
        if not expanded_hits_lethal(grid, pose, hi):
            candidate = (hi, pose)
        else:
            for _ in range(11):
                mid = (lo + hi) / 2
                if expanded_hits_lethal(grid, pose, mid):
                    hi = mid
                else:
                    lo = mid
            candidate = (lo, pose)
        if candidate[0] < worst[0]:
            worst = candidate
    return worst


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis-dir", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    root = args.analysis_dir
    case_file, result_file = root / "supervisor/input.json", root / "supervisor/results.json"
    cases = json.loads(case_file.read_text())["cases"]
    results = json.loads(result_file.read_text())
    pairs = []
    for lap in range(2):
        chosen = {}
        for case, result in zip(cases, results):
            if result["ok"] and result["name"].startswith((f"V1-{lap}-0", f"V2-{lap}-0")):
                chosen[result["name"][:2]] = (case, result)
        if set(chosen) != {"V1", "V2"}:
            raise SystemExit(f"missing successful V1/V2 pair for incident {lap + 1}")
        if chosen["V1"][0]["cost_file"] != chosen["V2"][0]["cost_file"]:
            raise SystemExit("paired cases do not use the same costmap")
        pairs.append(chosen)

    W, H = 1440, 930
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
           '<rect width="100%" height="100%" fill="#f1f5f8"/>',
           '<style>text{font-family:DejaVu Sans,Arial,sans-serif;fill:#142d44}.muted{fill:#466076}</style>',
           '<text x="40" y="53" font-size="27" font-weight="bold">Waypoint 22 bypass / projected footprint and lethal clearance</text>',
           '<text class="muted" x="42" y="88" font-size="15">Offline Smac pairs on identical incident costmaps · 1 cm margin search, conservative 0.25 m grid raster</text>']
    colors = {"V1":"#2f60bc", "V2":"#007e69"}
    margins = {}
    for lap, chosen in enumerate(pairs):
        ox, oy, scale = 40 + lap*700, 160, 14.0
        case = chosen["V2"][0]
        m = case["map"]
        raw = (root / case["cost_file"]).read_bytes()
        grid = SimpleNamespace(**m, stamp_s=1.0, data=raw)
        def xy(x,y): return ox+(x-13588)*scale, oy+(6564-y)*scale
        svg.append(f'<rect x="{ox}" y="112" width="664" height="718" rx="12" fill="white"/>')
        svg.append(f'<text x="{ox+18}" y="145" font-size="19" font-weight="bold">Incident {lap+1} · paired V1/V2</text>')
        # Plot the local 39 m by 39 m costmap crop. Lethal occupancy is red;
        # unknown values remain visible as gray and are not treated as lethal.
        for row in range(156):
            for col in range(156):
                wx, wy = 13588 + (col+.5)*.25, 6564 - (row+.5)*.25
                ix = math.floor((wx-m["origin_x"])/m["resolution"])
                iy = math.floor((wy-m["origin_y"])/m["resolution"])
                if not (0 <= ix < m["width"] and 0 <= iy < m["height"]):
                    continue
                cost = raw[iy*m["width"]+ix]
                if cost == 254: color = "#c52d38"
                elif cost == 255: color = "#e1e6eb"
                elif cost > 96: color = "#f0c475"
                else: continue
                x0,y0 = xy(13588+col*.25, 6564-row*.25)
                svg.append(f'<rect x="{x0:.2f}" y="{y0:.2f}" width="{scale*.25:.2f}" height="{scale*.25:.2f}" fill="{color}"/>')
        svg.append(f'<text class="muted" x="{ox+16}" y="805" font-size="13">Red: lethal occupancy · Gray: unknown · Orange: inflated cost</text>')
        for key in ("V1","V2"):
            result = chosen[key][1]
            points = [p for segment in result["segments"] for p in segment["points"]]
            margin, pose = margin_for_path(grid, points)
            margins[(lap,key)] = margin
            curve = [xy(p[0],p[1]) for p in points]
            d = " ".join(("M" if i == 0 else "L")+f"{x:.2f},{y:.2f}" for i,(x,y) in enumerate(curve))
            svg.append(f'<path d="{d}" fill="none" stroke="white" stroke-width="5"/><path d="{d}" fill="none" stroke="{colors[key]}" stroke-width="3"/>')
            # Draw a footprint every ~3 m and highlight the least-clear pose.
            last = None
            for p in points:
                here = xy(p[0],p[1])
                if last is None or math.dist(here,last) >= 3*scale:
                    poly = [xy(*v) for v in footprint(grid,*p[:3])]
                    svg.append(f'<polygon points="{" ".join(f"{x:.2f},{y:.2f}" for x,y in poly)}" fill="{colors[key]}" fill-opacity=".12" stroke="{colors[key]}" stroke-width="1.2"/>')
                    last = here
            poly = [xy(*v) for v in footprint(grid,*pose)]
            svg.append(f'<polygon points="{" ".join(f"{x:.2f},{y:.2f}" for x,y in poly)}" fill="#ffd857" fill-opacity=".85" stroke="#101820" stroke-width="2"/>')
            px,py=xy(pose[0],pose[1]); svg.append(f'<circle cx="{px:.2f}" cy="{py:.2f}" r="4" fill="#101820"/>')
            lx = ox+18+(0 if key=="V1" else 330)
            svg.append(f'<text x="{lx}" y="759" font-size="14" font-weight="bold" fill="{colors[key]}">{key} minimum lethal margin ≈ {margin:.2f} m</text>')
    # Clear legend and label the yellow outlined vehicle footprint.
    svg.append('<text x="55" y="865" font-size="15">Green = V2 original successor yaw · Blue = V1 current approach yaw · Yellow/black = minimum-clearance footprint</text>')
    svg.append('<text class="muted" x="55" y="897" font-size="13">Margin is the maximum rectangular footprint expansion before a lethal grid cell intersects; conservative against the costmap raster.</text>')
    svg.append('</svg>')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(svg))
    for (lap,key),value in margins.items():
        print(f"incident={lap+1} {key}_minimum_lethal_margin_m={value:.3f}")
    print(f"image={args.output}")


if __name__ == "__main__":
    main()
