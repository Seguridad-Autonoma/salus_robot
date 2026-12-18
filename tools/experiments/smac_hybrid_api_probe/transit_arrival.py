"""Offline transit fallback. Never changes mission points or credits a visit."""
import math


def alternatives(point, *, transit, next_xy, start, obstacle, tolerance, rejection):
    """Yield temporary planner targets only after an ordinary clearance rejection."""
    if (not transit or point.role != 'normal' or point.action_json or point.yaw_explicit
            or next_xy is None or obstacle is None
            or rejection != 'candidate_invalid:clearance_degraded'):
        return
    target = (point.map_x, point.map_y)
    if not all(v is not None and math.isfinite(v)
               for v in (*target, *start, *next_xy, *obstacle, tolerance)):
        return
    distance = math.dist(start[:2], target)
    if tolerance <= 0 or min(distance, math.dist(target, next_xy)) <= tolerance:
        return
    x, y = target
    ux, uy = (x-start[0])/distance, (y-start[1])/distance
    if ux*(next_xy[0]-x) + uy*(next_xy[1]-y) <= 0:
        return
    side = ux*(obstacle[1]-y) - uy*(obstacle[0]-x)
    if side == 0:
        return
    offset = math.copysign(tolerance/2, side)
    yield (x+uy*offset, y-ux*offset, start[2])
    yield (x+ux*tolerance*.75, y+uy*tolerance*.75, start[2])


def choose(point, *, original, plan, validate, tolerance, **context):
    """Return a proposed path. The caller still tracks the original checkpoint."""
    if original is not None:
        return original
    for target in alternatives(point, tolerance=tolerance, **context):
        path = plan(target)
        if (path and math.dist(path[-1][:2], (point.map_x, point.map_y)) <= tolerance
                and validate(path)):
            return path
    return None
