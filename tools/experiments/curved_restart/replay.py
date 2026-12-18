"""Evaluate individual restart opportunities, without driving or publishing."""
import json
import math
import sys
from collections import Counter

from salus_navigation.path_health import CostmapView
from salus_navigation.restart_clearance import restart_arc_is_clear
from test_waypoint_permit import setup_transition
from zone import simulate


def approach_blocked(points, speed, k):
    # Conservative veto if the approach box sweeps three returns in two seconds.
    for i in range(21):
        s = i * .1 * speed
        c, h = math.cos(k*s), math.sin(k*s)
        dx, dy = (h/k, (1-c)/k) if k else (s, 0.)
        if sum(-.30 <= (x-dx)*c+(y-dy)*h <= 2.05 and
               abs((y-dy)*c-(x-dx)*h) <= .68 for x, y in points) >= 3:
            return True
    return False


def evaluate(row):
    ts, age, speed, omega, points = row
    k = omega / speed
    data = bytearray(160 * 160)
    for x, y in points:
        col, line = math.floor(80+x*10), math.floor(80+y*10)
        if 0 <= col < 160 and 0 <= line < 160:
            data[line*160+col] = 254
    grid = CostmapView(.1, 160, 160, -8., -8., 10.-age, data)
    clear = restart_arc_is_clear(grid, x=0., y=0., yaw=0., curvature=k, now_s=10.)
    limit = 0. if approach_blocked(points, speed, k) else speed
    for curved in (False, True):
        safe = simulate(points, speed, k, curved=curved, age=age,
                        other_limit=limit, validated=clear)
        route, server, cmd = setup_transition()
        route._publish_bypass_permit()
        server._restart_permission = (k, 9.96, 3, 12_200_000_000) if clear else None
        cmd.linear.x, cmd.angular.z = safe, safe*k
        released = server._try_restart_locked(cmd, 10.)
        if released:
            assert server._arbiter.command.call_args.args[0] == 1.2 <= safe
        yield released


if __name__ == "__main__":
    with open(sys.argv[1]) as stream:
        print(Counter(tuple(evaluate(json.loads(line))) for line in stream))
