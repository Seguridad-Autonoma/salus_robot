"""Simulated patrol reference curves for a persistent obstacle on approach."""
from math import atan2, ceil, cos, dist, isfinite, radians, sin

from geometry_msgs.msg import PoseStamped
from salus_interfaces.srv import EvaluatePathHealth

from .blocked_waypoint import bypass_checkpoint


def preview_target(route, chunk, key, start, horizon):
    occurrence = next((item for item in chunk.checkpoint_occurrences
                       if item[1:] == (key[2], key[1])), None)
    if occurrence is None or occurrence != chunk.checkpoint_occurrences[-1]:
        return None
    replacement = bypass_checkpoint(route, chunk, occurrence, robot_xy=start, horizon_m=horizon)
    return replacement.waypoints[0] if replacement else None


def _segment(a, b, incoming, outgoing):
    # Quintic Hermite interpolation with zero endpoint curvature.
    length = dist(a, b)
    count = ceil(length / .2)
    for i in range(count):
        u = i / count
        blend = u**3 * (10 - 15*u + 6*u*u)
        left = length * u * (1-u)**3 * (1+3*u)
        right = -length * (1-u) * u**3 * (4-3*u)
        yield tuple(x + (y-x)*blend + left*f(incoming) + right*f(outgoing)
                    for x, y, f in zip(a, b, (cos, sin)))


def _radius(a, b, c):
    area2 = abs((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]))
    return dist(a, b)*dist(b, c)*dist(c, a)/(2*area2) if area2 else float("inf")


def detours(start, heading, pending, successor):
    """Two hypotheses for the 4 m turning radius profile, used only as planning references."""
    center = (pending.map_x, pending.map_y)
    goal = (successor.map_x, successor.map_y)
    if any(x is None or not isfinite(x) for x in (*start, heading, *center, *goal,
                                                   successor.yaw_deg)):
        return
    axis = atan2(goal[1]-center[1], goal[0]-center[0])
    dx, dy = cos(axis), sin(axis)
    approach = (center[0]-start[0])*dx + (center[1]-start[1])*dy
    if not 0 < approach <= 18. or cos(heading-axis) <= 0 or dist(center, goal) < 40.:
        return

    def offset(along, lateral):
        return (center[0]+along*dx-lateral*dy, center[1]+along*dy+lateral*dx)

    for side in (1, -1):
        entry, exit_point = offset(-1.6, side*3.4), offset(2., side*3.4)
        merge = offset(16., 0.)
        final = offset(dist(center, goal) - 20., 0.)
        points = [*_segment(start, entry, heading, axis),
                  *_segment(entry, exit_point, axis, axis),
                  *_segment(exit_point, merge, axis, axis),
                  *_segment(merge, final, axis, axis),
                  *_segment(final, goal, axis, radians(successor.yaw_deg)), goal]
        radius = min(_radius(a, b, c) for a, b, c in zip(points, points[1:], points[2:]))
        if radius >= 4.:
            yield side, radius, points


def probe_request(points, successor, stamp):
    req = EvaluatePathHealth.Request()
    req.context = EvaluatePathHealth.Request.PROBE
    req.path.header.frame_id = "map"
    req.path.header.stamp = stamp
    for i, (x, y) in enumerate(points):
        pose = PoseStamped()
        pose.header = req.path.header
        pose.pose.position.x, pose.pose.position.y = x, y
        heading = (atan2(points[i+1][1]-y, points[i+1][0]-x)
                   if i+1 < len(points) else radians(successor.yaw_deg))
        pose.pose.orientation.z = sin(heading/2)
        pose.pose.orientation.w = cos(heading/2)
        req.path.poses.append(pose)
    req.goals = [req.path.poses[-1]]
    return req
