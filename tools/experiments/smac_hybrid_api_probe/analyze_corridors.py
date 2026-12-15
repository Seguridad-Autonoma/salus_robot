#!/usr/bin/env python3
"""Compare synthetic corridor plans against the original SALUS verifier."""
import json
import math
from pathlib import Path

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from salus_navigation.maneuver_guard import inspect_maneuver
from salus_navigation.path_health import CostmapView, PathHealthPolicy


def evaluate(case, result, directory):
    points = result.get('points')
    if points is None:
        points = [point for segment in result.get('segments', []) for point in segment['points']]
    if not result.get('ok') or not points:
        return 'no_path', None
    path = RosPath()
    path.header.frame_id = 'map'
    for x, y, yaw in points:
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        path.poses.append(pose)
    costmap = CostmapView(**case['map'], data=(directory / case['cost_file']).read_bytes(), stamp_s=1.)
    start = case['start']
    health = PathHealthPolicy().evaluate(path, robot_x=start[0], robot_y=start[1],
                                         costmap=costmap, now_s=1., track_active_state=False,
                                         inspect_full_candidate=True)
    guard = inspect_maneuver(tuple(tuple(p[:2]) for p in points), robot_yaw=start[2],
                             goals=tuple(tuple(p[:2]) for p in case['goals']))
    return guard.reason or health.reason, health.max_cost


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--fixture', default='corridors.json')
    parser.add_argument('--results', default='corridors-out.json')
    args = parser.parse_args()
    cases = json.loads((args.directory / args.fixture).read_text())['cases']
    results = json.loads((args.directory / args.results).read_text())
    if len(cases) != len(results) or len(cases) % 2:
        raise ValueError('fixture/result mismatch')
    regressions = improvements = 0
    for i in range(0, len(cases), 2):
        left, right = cases[i:i + 2]
        a, b = results[i:i + 2]
        if left['name'] != a['name'] or right['name'] != b['name'] or left['cost_file'] != right['cost_file']:
            raise ValueError('fixture/result pairing mismatch')
        old = evaluate(left, a, args.directory)
        new = evaluate(left, b, args.directory)
        regressions += old[0] == 'path_healthy' and new[0] != 'path_healthy'
        improvements += old[0] != 'path_healthy' and new[0] == 'path_healthy'
        print(f"{left['name'][:-5]} base={old[0]} inflated={new[0]}")
    print(f'comparisons={len(cases) // 2} regressions={regressions} improvements={improvements}')


if __name__ == '__main__':
    main()
