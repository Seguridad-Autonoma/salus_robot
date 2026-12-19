"""Finite route windows whose boundaries are real mission checkpoints."""
from dataclasses import dataclass
from math import hypot, isfinite

from .route_model import PreparedRoute, RouteChunk, RouteWaypoint


@dataclass(frozen=True)
class DispatchStart:
    """Forward-only start resolution applied before every chunk dispatch."""

    index: int | None
    skipped_reached: int = 0
    skipped_synthetic: int = 0


def preference_waypoints(
    route: PreparedRoute, chunk: RouteChunk, target_index: int,
) -> tuple[RouteWaypoint, ...]:
    """Reference the dispatched sequence and its immediate incoming segment."""
    if not chunk.waypoints:
        return ()
    if target_index > 0:
        return (route.waypoints[target_index - 1], *chunk.waypoints)
    if route.loop:
        return (route.waypoints[-1], *chunk.waypoints)
    return chunk.waypoints


def forward_entry_preference(
    start: tuple[float, float],
    points: tuple[tuple[float, float], ...],
) -> tuple[tuple[float, float], ...]:
    """Join the retained leg 12 m ahead of the omitted checkpoint or start projection."""
    if len(points) < 2:
        return points
    first, next_point = points[:2]
    dx, dy = next_point[0] - first[0], next_point[1] - first[1]
    length = hypot(dx, dy)
    if length < 1.0:
        return points
    ux, uy = dx / length, dy / length
    projection = (start[0] - first[0]) * ux + (start[1] - first[1]) * uy
    distance = max(0.0, projection) + 12.0
    if distance >= length:
        return (start, *points[1:])
    join = first[0] + distance * ux, first[1] + distance * uy
    return (start, join, *points[1:])


def _distance_to_waypoint(point, x: float, y: float) -> float:
    return hypot((point.map_x or 0.0) - x, (point.map_y or 0.0) - y)


def _passed_synthetic_segment(start, end, x: float, y: float, tolerance: float) -> bool:
    ax, ay = float(start.map_x or 0.0), float(start.map_y or 0.0)
    bx, by = float(end.map_x or 0.0), float(end.map_y or 0.0)
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1.0e-9:
        return False
    ratio = ((x - ax) * dx + (y - ay) * dy) / length_sq
    if ratio <= 0.0:
        return False
    ratio = min(1.0, ratio)
    projected_x, projected_y = ax + ratio * dx, ay + ratio * dy
    return hypot(x - projected_x, y - projected_y) <= tolerance


def resolve_dispatch_start(
    route: PreparedRoute,
    start: int,
    *,
    robot_xy: tuple[float, float] | None,
    reached_tolerance_m: float,
    synthetic_segment_tolerance_m: float,
    protected_indices: set[int] | None = None,
) -> DispatchStart:
    """Resolve a chunk start without moving backwards or skipping actions.

    This is the small forward-only equivalent of the legacy executor's two
    pre-dispatch guards.  Reached waypoints are skipped by radius, then a
    synthetic point is skipped only when the robot is already beyond its
    outgoing segment.  Action checkpoints are protected even when they are
    within the reached tolerance.
    """
    points = route.waypoints
    total = len(points)
    if not points:
        return DispatchStart(None)
    requested = max(0, int(start))
    if not route.loop and requested >= total:
        return DispatchStart(None)
    current = requested % total if route.loop else requested
    if robot_xy is None or not all(isfinite(float(value)) for value in robot_xy):
        return DispatchStart(current)

    x, y = map(float, robot_xy)
    protected = {int(index) for index in (protected_indices or set())}
    protected.update(
        index for index, point in enumerate(points) if point.key and point.action_json
    )
    reached_tolerance = max(0.05, float(reached_tolerance_m))
    segment_tolerance = max(0.05, float(synthetic_segment_tolerance_m))
    max_steps = max(0, total - 1)
    skipped_reached = 0
    # Every original checkpoint is an observable mission boundary. Patrol
    # consumes ROUTE_CHECKPOINT_REACHED, including the EXIT_LOOP checkpoint,
    # so pre-dispatch pruning may only skip synthetic geometry.
    while (
        skipped_reached < max_steps
        and current not in protected
        and not points[current].key
    ):
        if _distance_to_waypoint(points[current], x, y) > reached_tolerance:
            break
        next_index = current + 1
        if route.loop:
            next_index %= total
        elif next_index >= total:
            current = total
            break
        current = next_index
        skipped_reached += 1

    skipped_synthetic = 0
    while (
        current < total
        and skipped_synthetic < max_steps
        and not points[current].key
        and current not in protected
    ):
        next_index = current + 1
        if route.loop:
            next_index %= total
        elif next_index >= total:
            break
        if next_index == current or not _passed_synthetic_segment(
            points[current], points[next_index], x, y, segment_tolerance
        ):
            break
        current = next_index
        skipped_synthetic += 1

    return DispatchStart(current, skipped_reached, skipped_synthetic)


def _legacy_pair_eligible(point) -> bool:
    """Return whether a real point may be the soft first pose of a pair."""
    return bool(
        point.key
        and point.role == "normal"
        and not point.action_json
        and not point.yaw_explicit
    )


def _route_distance(points, start: int, end: int, *, loop: bool) -> float:
    """Return ordered polyline distance from ``start`` through ``end``."""
    if start == end:
        return 0.0
    total = len(points)
    distance = 0.0
    index = start
    while index != end:
        following = (index + 1) % total if loop else index + 1
        if following >= total:
            raise ValueError("route distance reaches past an open route")
        distance += points[index].distance_to(points[following])
        index = following
    return distance


def _next_key_index(route: PreparedRoute, index: int, start: int) -> int | None:
    """Find the next original checkpoint without crossing the active window."""
    total = len(route.waypoints)
    current = index
    for _ in range(total - 1):
        current = (current + 1) % total if route.loop else current + 1
        if not route.loop and current >= total:
            return None
        if current == start:
            return None
        if route.waypoints[current].key:
            return current
    return None


def _build_adaptive_dense_chunk(
    route: PreparedRoute,
    start: int,
    iteration: int,
    *,
    dense_leg_max_m: float,
    dense_horizon_m: float,
) -> RouteChunk | None:
    """Build a legacy-pair window extended across a dense ordered run.

    This is deliberately ordered, not a spatial-clustering operation: only the
    next waypoint in route order can extend a window.  A normal checkpoint may
    be an interior through-pose; hard checkpoints remain terminal boundaries.
    """
    if dense_leg_max_m <= 0.0 or dense_horizon_m <= 0.0:
        raise ValueError("adaptive dense distances must be positive")
    points = route.waypoints
    total = len(points)
    if not points or (not route.loop and start >= total):
        return None

    start %= total
    selected = []
    checkpoint_iterations = []
    index = start
    current_iteration = int(iteration)
    first = points[index]
    first_is_pairable = _legacy_pair_eligible(first)
    key_indices = []

    while True:
        point = points[index]
        selected.append(point)
        if point.key:
            checkpoint_iterations.append(current_iteration)
            key_indices.append(index)
            # Preserve the existing hard-boundary behavior: a hard point is a
            # terminal, never an interior of an adaptive window.
            if len(key_indices) == 1 and not first_is_pairable:
                break
            if len(key_indices) > 1 and not _legacy_pair_eligible(point):
                break

            next_key = _next_key_index(route, index, start)
            if next_key is None:
                break
            # The first two real checkpoints are the legacy-pair baseline.
            # Extending beyond them requires both adjacent legs to be dense
            # and the ordered physical horizon to remain bounded.
            if len(key_indices) >= 2:
                previous_key = key_indices[-2]
                previous_leg = _route_distance(
                    points, previous_key, index, loop=route.loop)
                next_leg = _route_distance(
                    points, index, next_key, loop=route.loop)
                span_to_next = _route_distance(
                    points, start, next_key, loop=route.loop)
                if (
                    previous_leg > dense_leg_max_m
                    or next_leg > dense_leg_max_m
                    or span_to_next > dense_horizon_m
                ):
                    break

        next_index = index + 1
        if route.loop:
            next_index %= total
            if next_index == start:
                break
            # A single NavigateThroughPoses request must never contain a full
            # circuit.  If it did, its terminal pose could coincide with the
            # robot at dispatch and Nav2 could legitimately return success
            # without traversing the intermediate checkpoints.  Leave the
            # final point for the next finite window instead.
            if (next_index + 1) % total == start:
                break
            if next_index == 0 and index != 0:
                current_iteration += 1
        elif next_index >= total:
            break
        index = next_index

    if not any(point.key for point in selected):
        raise ValueError("route chunk has no original checkpoint")
    if not selected[-1].key:
        last_key = max(
            (offset for offset, point in enumerate(selected) if point.key),
            default=-1,
        )
        selected = selected[:last_key + 1]
        checkpoint_iterations = checkpoint_iterations[:len(
            [point for point in selected if point.key]
        )]
    end = ((start + len(selected) - 1) % total if route.loop
           else start + len(selected) - 1)
    return RouteChunk(
        tuple(selected), start, end, iteration, tuple(checkpoint_iterations)
    )


def _build_legacy_pair_chunk(
    route: PreparedRoute, start: int, iteration: int
) -> RouteChunk | None:
    points = route.waypoints
    total = len(points)
    if not points or (not route.loop and start >= total):
        return None
    start %= total
    selected = []
    checkpoint_iterations = []
    index = start
    current_iteration = int(iteration)
    first = points[index]
    first_is_pairable = _legacy_pair_eligible(first)

    while True:
        point = points[index]
        selected.append(point)
        if point.key:
            checkpoint_iterations.append(current_iteration)
            # A hard starting checkpoint is a singleton.  A normal starting
            # checkpoint may continue until the next real checkpoint.
            if len(selected) == 1 and not first_is_pairable:
                break
            if len(selected) > 1 or not first_is_pairable:
                break
        next_index = index + 1
        if route.loop:
            next_index %= total
            if next_index == start:
                break
            if next_index == 0 and index != 0:
                current_iteration += 1
        elif next_index >= total:
            break
        index = next_index

    if not any(point.key for point in selected):
        raise ValueError("route chunk has no original checkpoint")
    if not selected[-1].key:
        # An open route always has a final key, but keep the invariant explicit
        # for malformed prepared routes and loop closure edge cases.
        last_key = max(
            (offset for offset, point in enumerate(selected) if point.key),
            default=-1,
        )
        selected = selected[:last_key + 1]
        checkpoint_iterations = checkpoint_iterations[:1]
    end = (start + len(selected) - 1) % total if route.loop else start + len(selected) - 1
    return RouteChunk(
        tuple(selected), start, end, iteration, tuple(checkpoint_iterations)
    )


def _join_straight_pair(route, chunk, dispatch_xy, nav_horizon_m):
    """Join two synthetic-led singletons only if the entire pair fits.

    Starting on a guide disables the usual pair. Never take a prefix of
    another pair, move a horizon stop, or change the lap of a checkpoint.
    """
    points = route.waypoints
    if (chunk is None or dispatch_xy is None or nav_horizon_m is None
            or route.auto_yaw_policy != "route_tangent"
            or chunk.start == 0 or chunk.end <= chunk.start
            or points[chunk.start].key or chunk.end + 1 >= len(points)
            or points[chunk.end + 1].key):
        return chunk
    end = next((i for i in range(chunk.end + 1, len(points)) if points[i].key), None)
    if end is None or end - chunk.start + 1 > route.chunk_max_waypoints:
        return chunk
    selected = points[chunk.start:end + 1]
    if any(p.role != "normal" or p.action_json or p.yaw_explicit for p in selected):
        return chunk
    # Include the preceding pose to reject a turn at the first guide.
    segment = points[chunk.start - 1:end + 1]
    if any(v is None or not isfinite(v) for p in segment for v in (p.map_x, p.map_y)):
        return chunk
    origin, terminal = segment[0], segment[-1]
    dx = terminal.map_x - origin.map_x
    dy = terminal.map_y - origin.map_y
    length = hypot(dx, dy)
    if not 0 < length <= route.chunk_span_m:
        return chunk
    previous = 0.
    for p in selected:
        x, y = p.map_x - origin.map_x, p.map_y - origin.map_y
        along = (x * dx + y * dy) / length
        if along <= previous or abs(x * dy - y * dx) > .05 * length:
            return chunk
        previous = along
    candidate = RouteChunk(selected, chunk.start, end, chunk.iteration,
                           (chunk.iteration, chunk.iteration))
    bounded = limit_chunk_to_horizon(
        route, candidate, robot_xy=dispatch_xy, max_goal_distance_m=nav_horizon_m)
    return candidate if bounded is candidate else chunk


def build_chunk(
    route: PreparedRoute,
    start: int,
    iteration: int = 0,
    *,
    mode: str = "single_checkpoint",
    adaptive_dense_leg_max_m: float = 8.0,
    adaptive_dense_horizon_m: float = 35.0,
    dispatch_xy: tuple[float, float] | None = None,
    nav_horizon_m: float | None = None,
) -> RouteChunk | None:
    if mode == "legacy_pair":
        return _build_legacy_pair_chunk(route, start, iteration)
    if mode == "adaptive_dense":
        chunk = _build_adaptive_dense_chunk(
            route,
            start,
            iteration,
            dense_leg_max_m=float(adaptive_dense_leg_max_m),
            dense_horizon_m=float(adaptive_dense_horizon_m),
        )
        return _join_straight_pair(route, chunk, dispatch_xy, nav_horizon_m)
    if mode != "single_checkpoint":
        raise ValueError(
            "mode must be 'single_checkpoint', 'legacy_pair' or 'adaptive_dense'"
        )
    points = route.waypoints; total = len(points)
    if not points or (not route.loop and start >= total): return None
    start %= total; selected = []; index = start
    while not route.loop or len(selected) < max(1, total - 1):
        point = points[index]
        selected.append(point)
        # Every original checkpoint is the terminal of its finite request.
        # Synthetic samples may precede it to provide reach/horizon geometry,
        # but a future checkpoint must never become another hard pose in the
        # same NavigateThroughPoses goal.  This also makes a chunk that starts
        # directly on a key contain exactly that one key.
        if point.key:
            index += 1
            if route.loop:
                index %= total
            break
        index += 1
        if not route.loop and index >= total: break
        index %= total
        # Count/span are soft limits.  Once crossed, retain synthetic geometry
        # until the next original checkpoint so a synthetic point never
        # becomes a success, brake or action boundary.
    if route.loop and selected and not selected[-1].key:
        last_checkpoint = max(
            (offset for offset, point in enumerate(selected) if point.key),
            default=-1,
        )
        selected = selected[:last_checkpoint + 1]
        index = (start + len(selected)) % total
    if selected and not any(point.key for point in selected):
        raise ValueError("route chunk has no original checkpoint")
    return RouteChunk(tuple(selected), start, (index-1) % total if route.loop else index-1, iteration)


def next_start(route: PreparedRoute, chunk: RouteChunk) -> int:
    return (chunk.end + 1) % len(route.waypoints) if route.loop else chunk.end + 1


def limit_chunk_to_horizon(
    route: PreparedRoute,
    chunk: RouteChunk,
    *,
    robot_xy: tuple[float, float],
    max_goal_distance_m: float,
) -> RouteChunk | None:
    """End a long request at the last reachable pose before leaving the horizon.

    All poses in the request must fit the conservative radial horizon around
    the dispatch pose. This bounds goals within the rolling global costmap's
    usable interior; a synthetic terminal is only a navigation subgoal.
    """
    limit = float(max_goal_distance_m)
    if not isfinite(limit) or limit <= 0.0:
        raise ValueError("max_goal_distance_m must be finite and positive")
    x, y = map(float, robot_xy)
    if not all(isfinite(value) for value in (x, y)):
        raise ValueError("robot_xy must be finite")
    first_outside = next((
        offset for offset, point in enumerate(chunk.waypoints)
        if _distance_to_waypoint(point, x, y) > limit
    ), None)
    if first_outside is None:
        return chunk
    terminal = first_outside - 1
    if terminal < 0:
        return None
    selected = chunk.waypoints[:terminal + 1]
    key_count = sum(point.key for point in selected)
    total = len(route.waypoints)
    end = (chunk.start + terminal) % total if route.loop else chunk.start + terminal
    return RouteChunk(
        selected, chunk.start, end, chunk.iteration,
        chunk.checkpoint_iterations[:key_count],
    )


def passed_guide_count(points, robot_xy, tolerance):
    """Project only onto a straight, ordered prefix ending at the first checkpoint."""
    end = next((i for i, p in enumerate(points) if p.key), 0)
    if not end or not isfinite(tolerance) or tolerance <= 0:
        return 0
    if any(p.action_json or p.yaw_explicit or p.role != "normal" for p in points[:end]):
        return 0
    coords = [(p.map_x, p.map_y) for p in points[:end + 1]]
    if any(v is None or not isfinite(v) for xy in [*coords, robot_xy] for v in xy):
        return 0
    x, y = coords[0]
    dx, dy = coords[-1][0] - x, coords[-1][1] - y
    length = hypot(dx, dy)
    if length < 1e-6:
        return 0

    def project(xy):
        a, b = xy[0] - x, xy[1] - y
        return (a * dx + b * dy) / length, abs(a * dy - b * dx) / length

    along, lateral = project(robot_xy)
    if not 0 < along < length or lateral > tolerance:
        return 0
    previous = 0.
    count = 1
    for xy in coords[1:-1]:
        offset, deviation = project(xy)
        if not previous < offset < length or deviation > .05:
            return 0
        previous = offset
        count += int(offset < along)
    return count


def _join_lap_windows(route, bounded, robot_xy, horizon_m, leg_max, dense_horizon):
    """Retain both dense windows intact when their only new turn is straight."""
    points = route.waypoints
    if (not route.loop or bounded.end != len(points) - 1
            or bounded.waypoints != points[bounded.start:]):
        return None
    successor = _build_adaptive_dense_chunk(
        route, 0, bounded.iteration + 1, dense_leg_max_m=leg_max,
        dense_horizon_m=dense_horizon)
    if successor is None or len(successor.waypoints) < 2:
        return None
    poses = bounded.waypoints + successor.waypoints
    if (len(poses) >= len(points) or len(poses) > 32
            or any(not _legacy_pair_eligible(p)
                   or p.map_x is None or p.map_y is None
                   or not isfinite(p.map_x) or not isfinite(p.map_y) for p in poses)):
        return None
    if (any(not 2.5 < a.distance_to(b) < horizon_m for a, b in zip(poses, poses[1:]))
            or any(_distance_to_waypoint(p, *robot_xy) <= 2.5 for p in poses)):
        return None
    a, b = bounded.waypoints[-2:]
    c = successor.waypoints[0]
    dot = (b.map_x-a.map_x)*(c.map_x-b.map_x) + (b.map_y-a.map_y)*(c.map_y-b.map_y)
    if dot < .98 * a.distance_to(b) * b.distance_to(c):
        return None
    return RouteChunk(poses, bounded.start, successor.end, bounded.iteration,
                      bounded.checkpoint_iterations + successor.checkpoint_iterations,
                      rolling=True)


def rolling_itinerary(route: PreparedRoute, bounded: RouteChunk, *,
                      robot_xy: tuple[float, float], horizon_m: float,
                      patrol_connector: bool = False, dense_leg_max_m: float = 8.0,
                      dense_horizon_m: float = 35.0) -> RouteChunk:
    """Carry the ordered itinerary to a natural boundary, not a straight/arc seam.

    The simulation tree limits each planner call to five poses and 120 m.
    A lap may close on a required action, never carry it into the interior.
    """
    points = route.waypoints
    total = len(points)
    start = bounded.start
    if (route.auto_yaw_policy != "route_tangent" or horizon_m != 120.0
            or route.chunk_span_m != horizon_m or route.chunk_max_waypoints < 5
            or len(bounded.waypoints) < 2 or not bounded.waypoints[0].key
            or not bounded.waypoints[-1].key or not all(map(isfinite, robot_xy))):
        return bounded
    joined = _join_lap_windows(route, bounded, robot_xy, horizon_m,
                               dense_leg_max_m, dense_horizon_m)
    if joined is not None:
        return joined
    # The next occurrence of the action just completed can close the lap.
    # Keep it outside the initial five-pose window. Only the terminal can
    # execute actions, after all intermediate occurrences have been credited.
    predecessor = points[start - 1]
    close_on_action = (
        route.loop and 5 < total <= 32 and predecessor.key
        and bool(predecessor.action_json) and not predecessor.yaw_explicit
        and predecessor.role in ("normal", "hard")
    )
    count = (total if close_on_action else total - 1) if route.loop else total - start
    if count <= len(bounded.waypoints):
        return bounded
    selected, iterations = [], []
    prev = robot_xy
    incoming = None
    # A long ring may contain a remote hairpin. Retain only a verified
    # prefix ending on an original, nearly straight transit checkpoint.
    straight_end = 0
    for offset in range(count):
        index = (start + offset) % total
        p = points[index]
        terminal = patrol_connector and not route.loop and index == total - 1
        final_action = close_on_action and offset == total - 1
        if (p.action_json and not final_action) or (
                (p.yaw_explicit or p.role != "normal") and not (terminal or final_action)):
            break
        if any(v is None or not isfinite(v) for v in (p.map_x, p.map_y)):
            return bounded
        dx, dy = p.map_x - prev[0], p.map_y - prev[1]
        length = hypot(dx, dy)
        if not 2.5 < length < horizon_m:
            if route.loop and straight_end:
                break
            return bounded
        direction = dx / length, dy / length
        if incoming is not None:
            cosine = incoming[0]*direction[0] + incoming[1]*direction[1]
            # Allow gradual bends, never fold back or bend on a generated guide.
            if cosine < .7 or (not selected[-1].key and cosine < .9999):
                if route.loop and straight_end:
                    break
                return bounded
            if route.loop and selected[-1].key and cosine >= .98:
                straight_end = offset
            if offset >= 32:
                if not straight_end:
                    return bounded
                break
            if offset == 1:
                lateral = length_prev * abs(incoming[0]*direction[1] - incoming[1]*direction[0])
                if lateral > 1.2 and not route.loop:
                    return bounded
        if p.key:
            iterations.append(bounded.iteration + (start + offset)//total)
        selected.append(p)
        prev, incoming, length_prev = (p.map_x, p.map_y), direction, length
    if route.loop and len(selected) < count and straight_end:
        selected = selected[:straight_end]
        iterations = iterations[:sum(p.key for p in selected)]
    size = len(bounded.waypoints)
    if (len(selected) <= size or tuple(selected[:size]) != bounded.waypoints
            or not selected[-1].key
            or (not (close_on_action and len(selected) == total)
                and _distance_to_waypoint(selected[-1], *robot_xy) <= 2.5)):
        return bounded
    return RouteChunk(tuple(selected), start, (start + len(selected) - 1) % total,
                      bounded.iteration, tuple(iterations), rolling=True)
