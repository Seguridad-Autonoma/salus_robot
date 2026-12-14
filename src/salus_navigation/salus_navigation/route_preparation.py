"""Validation, yaw resolution and expansion; deliberately free of ROS."""
from __future__ import annotations
from math import atan2, cos, degrees, hypot, isfinite, sin
from .route_model import PreparedRoute, RouteWaypoint
from .route_actions import parse_actions


def use_curve_tangent_policy(value: str) -> bool:
    """Resolve the public route yaw mode; empty is the current default."""
    if value in ("", "route_tangent"):
        return True
    if value == "legacy":
        return False
    raise ValueError("auto_yaw_policy must be empty, route_tangent or legacy")


def validate_inputs(lats, lons, yaws, actions, roles) -> str:
    if not lats or len(lats) != len(lons) or len(lats) != len(yaws): return "lats, lons and yaws_deg must be non-empty and equally sized"
    if actions and len(actions) != len(lats): return "waypoint_action_jsons length must match lats/lons when provided"
    if roles and len(roles) != len(lats): return "waypoint_roles length must match lats/lons when provided"
    if any(not isfinite(float(v)) for values in (lats, lons) for v in values): return "coordinates must be finite"
    if any(value not in ("", "normal", "hard") for value in roles): return "waypoint roles must be normal or hard"
    for index, value in enumerate(actions):
        if parse_actions(value, index)[2]: return parse_actions(value, index)[2]
    return ""


def _bearing(start: RouteWaypoint, end: RouteWaypoint) -> float | None:
    dx = float(end.map_x or 0.0) - float(start.map_x or 0.0)
    dy = float(end.map_y or 0.0) - float(start.map_y or 0.0)
    return atan2(dy, dx) if hypot(dx, dy) > 1e-9 else None


def resolve_yaws(
    points: list[RouteWaypoint], loop: bool, *, curve_tangent: bool = False,
) -> list[RouteWaypoint]:
    result = list(points)
    for index, point in enumerate(result):
        if isfinite(point.yaw_deg):
            continue
        if not curve_tangent:
            if index + 1 < len(result) or loop:
                origin, following = point, result[(index + 1) % len(result)]
            else:
                origin, following = result[index - 1] if index else point, point
            yaw = degrees(atan2(
                (following.map_y or 0.0) - (origin.map_y or 0.0),
                (following.map_x or 0.0) - (origin.map_x or 0.0),
            ))
            result[index] = RouteWaypoint(**{**point.__dict__, "yaw_deg": yaw})
            continue
        previous = result[index - 1] if index else (
            result[-1] if loop and len(result) > 1 else None
        )
        following = result[(index + 1) % len(result)] if (
            index + 1 < len(result) or (loop and len(result) > 1)
        ) else None
        incoming = _bearing(previous, point) if previous is not None else None
        outgoing = _bearing(point, following) if following is not None else None
        if incoming is None:
            yaw = outgoing if outgoing is not None else 0.0
        elif outgoing is None:
            yaw = incoming
        else:
            x, y = cos(incoming) + cos(outgoing), sin(incoming) + sin(outgoing)
            yaw = outgoing if hypot(x, y) <= 1e-6 else atan2(y, x)
        yaw = degrees(yaw)
        result[index] = RouteWaypoint(**{**point.__dict__, "yaw_deg": yaw})
    return result


def dispatch_yaws(
    points: tuple[RouteWaypoint, ...],
    *,
    approach_xy: tuple[float, float] | None = None,
    approach_heading_deg: float | None = None,
    curve_tangent: bool = False,
    preserve_first_route_yaw: bool = False,
) -> list[float]:
    """Return Nav2 yaws, preserving route tangents only when requested."""
    yaws = [float(point.yaw_deg) for point in points]
    if not points:
        return yaws

    # A bypass is still joining the original route.  In particular, a
    # singleton successor must keep the heading already resolved from that
    # route instead of inheriting the robot's temporary approach heading.
    if preserve_first_route_yaw:
        return yaws

    first = points[0]
    approach_yaw = None
    if approach_xy is not None:
        values = (approach_xy[0], approach_xy[1], first.map_x, first.map_y)
        if all(value is not None and isfinite(value) for value in values):
            dx = float(first.map_x) - float(approach_xy[0])
            dy = float(first.map_y) - float(approach_xy[1])
            if hypot(dx, dy) > 1e-9:
                approach_yaw = degrees(atan2(dy, dx))
    if (curve_tangent and first.key and not first.yaw_explicit
            and approach_heading_deg is not None
            and isfinite(approach_heading_deg)):
        # An intermediate corner is approached along a finite leg. Comparing
        # its tangent with today's robot heading can freeze a pre-turn heading
        # in the goal and force a later Dubins replan to loop back into it.
        # Keep the existing sharp-join rule, but measure that join against the
        # approach leg when that leg itself is not a sharp lateral join.
        # A singleton or sharp lateral join retains the established reference.
        approach_turn = (
            abs((approach_yaw - approach_heading_deg + 180.0) % 360.0 - 180.0)
            if approach_yaw is not None else None
        )
        reference_yaw = (
            approach_yaw if len(points) > 1 and approach_turn is not None
            and approach_turn <= 60.0
            else approach_heading_deg
        )
        turn = abs((yaws[0] - reference_yaw + 180.0) % 360.0 - 180.0)
        if turn > 60.0:
            yaws[0] = float(reference_yaw)
        return yaws
    if approach_yaw is not None and not first.yaw_explicit and (
        first.key or not curve_tangent
    ):
        turn = abs((yaws[0] - approach_yaw + 180.0) % 360.0 - 180.0)
        if not curve_tangent or turn > 60.0:
            yaws[0] = approach_yaw

    if curve_tangent:
        return yaws

    if len(points) < 2 or points[-1].yaw_explicit:
        return yaws
    previous, terminal = points[-2], points[-1]
    values = (previous.map_x, previous.map_y, terminal.map_x, terminal.map_y)
    if not all(value is not None and isfinite(value) for value in values):
        return yaws
    dx = float(terminal.map_x) - float(previous.map_x)
    dy = float(terminal.map_y) - float(previous.map_y)
    if hypot(dx, dy) > 1e-9:
        yaws[-1] = degrees(atan2(dy, dx))
    return yaws


def drop_loop_closure(points: list[RouteWaypoint], loop: bool, tolerance_m: float = 0.05) -> list[RouteWaypoint]:
    return points[:-1] if loop and len(points) > 2 and points[0].distance_to(points[-1]) <= tolerance_m else points


def expand(
    points: list[RouteWaypoint], spacing_m: float, loop: bool,
    *, curve_tangent: bool = False,
) -> list[RouteWaypoint]:
    if spacing_m <= 0.0 or len(points) < 2: return points
    result: list[RouteWaypoint] = []
    pairs = list(zip(points, points[1:] + ([points[0]] if loop else [])))
    for first, second in pairs:
        result.append(first)
        distance = first.distance_to(second); count = int(distance // spacing_m)
        for step in range(1, count + 1):
            travelled = step * spacing_m
            # Keep the final leg into a real checkpoint useful for steering.
            # A sample just before the endpoint creates two near-coincident
            # through-poses with potentially different required headings.
            if distance - travelled < spacing_m / 2.0:
                break
            fraction = travelled / distance
            leg_yaw = (
                degrees(_bearing(first, second) or 0.0)
                if curve_tangent else first.yaw_deg
            )
            result.append(RouteWaypoint(
                first.lat + (second.lat - first.lat) * fraction,
                first.lon + (second.lon - first.lon) * fraction,
                leg_yaw, first.input_index, False,
                map_x=(first.map_x or 0.0)
                + ((second.map_x or 0.0) - (first.map_x or 0.0)) * fraction,
                map_y=(first.map_y or 0.0)
                + ((second.map_y or 0.0) - (first.map_y or 0.0)) * fraction,
            ))
    if not loop:
        # ``pairs`` contributes each segment origin.  Preserve the final
        # original point explicitly so an open route always ends at a real
        # checkpoint rather than at its last synthetic sample.
        result.append(points[-1])
    return result


def prepare(points: list[RouteWaypoint], *, loop: bool, input_count: int, spacing_m: float, chunk_span_m: float, chunk_max_waypoints: int, curve_tangent: bool = False) -> PreparedRoute:
    points = drop_loop_closure(points, loop)
    points = resolve_yaws(points, loop, curve_tangent=curve_tangent)
    return PreparedRoute(
        tuple(expand(points, spacing_m, loop, curve_tangent=curve_tangent)),
        loop, input_count,
        spacing_m, chunk_span_m, chunk_max_waypoints,
        auto_yaw_policy="route_tangent" if curve_tangent else "",
    )


def entry_heading_candidates(original, start_xy, start_yaw, first_xy, second_xy):
    """Try the usual heading, then headings between it and a forward arc."""
    bearing = degrees(atan2(first_xy[1] - start_xy[1], first_xy[0] - start_xy[0]))
    exit_heading = degrees(atan2(second_xy[1] - first_xy[1], second_xy[0] - first_xy[0]))
    offset = (bearing - start_yaw + 180.0) % 360.0 - 180.0
    # A circle tangent to the starting pose turns through twice the bearing offset.
    # Limit that target heading to the direction of the outgoing leg.
    arc_heading = start_yaw + 2.0 * offset
    exit_delta = (exit_heading - start_yaw + 180.0) % 360.0 - 180.0
    if offset * exit_delta > 0.0 and abs(exit_delta) < abs(2.0 * offset):
        arc_heading = exit_heading
    delta = (arc_heading - original + 180.0) % 360.0 - 180.0
    candidates = [original]
    for fraction in (0.5, 0.25, 0.75, 1.0):
        candidate = (original + fraction * delta + 180.0) % 360.0 - 180.0
        if all(abs((candidate - other + 180.0) % 360.0 - 180.0) >= 2.0
               for other in candidates):
            candidates.append(candidate)
    return candidates
