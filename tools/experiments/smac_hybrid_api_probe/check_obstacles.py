"""Small static obstacle fixtures with a completely closed-road negative control."""
import json
from pathlib import Path
import subprocess

import numpy as np

from analyze_corridors import evaluate
from prepare_reference import derive


def main():
    data = json.loads(Path('val.json').read_text())
    meta = dict(width=160, height=160, resolution=.25, origin_x=0., origin_y=0.)
    cases = []
    for label, rectangles in [
            ('clear', []), ('central', [(78, 82, 76, 84)]),
            ('both', [(67, 74, 64, 71), (83, 90, 89, 99)]),
            ('near-goal', [(139, 143, 87, 91)]), ('closed', [(78, 82, 0, 160)])]:
        grid = np.zeros((160, 160), np.uint8)
        y, x = np.ogrid[:160, :160]
        for xmin, xmax, ymin, ymax in rectangles:
            dist = np.hypot(np.maximum(0, np.maximum(xmin-x, x-xmax+1)),
                            np.maximum(0, np.maximum(ymin-y, y-ymax+1))) * .25
            value = np.where(dist == 0, 254, np.where(dist <= 1.5, 252*np.exp(-1.4*(dist-.17)), 0))
            np.maximum(grid, value.astype(np.uint8), out=grid)
        goal = [35.125, 20.125, 0.]
        for variant, raw in [('base', grid.tobytes()), ('enhanced', derive(grid.tobytes(), meta, goal))]:
            name = f'obstacle-{label}-{variant}'
            Path(name+'.bin').write_bytes(raw)
            cases.append(dict(name=name, map=meta, cost_file=name+'.bin',
                              start=[5.125, 20.125, 0.], goals=[goal]))
    Path('obstacles.json').write_text(json.dumps(dict(planner=data['planner'], cases=cases)))
    subprocess.run(['aligned-build/reproduce', 'obstacles.json', 'obstacles-out.json'], check=True)
    results = json.loads(Path('obstacles-out.json').read_text())
    if len(results) != len(cases):
        raise ValueError('incomplete run')
    failed = False
    for i in range(0, len(cases), 2):
        reasons = [evaluate(cases[i], result, Path('.'))[0] for result in results[i:i+2]]
        print(cases[i]['name'], *reasons)
        if i == len(cases) - 2:
            failed |= any(result['ok'] and any(s['points'] for s in result['segments'])
                          for result in results[i:i+2])
        else:
            failed |= reasons[0] == 'path_healthy' and reasons[1] != 'path_healthy'
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
