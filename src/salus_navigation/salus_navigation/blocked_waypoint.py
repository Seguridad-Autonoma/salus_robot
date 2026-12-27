"""Conservative occupancy evidence for a single pending patrol checkpoint."""

from dataclasses import replace
import math

from .restart_clearance import footprint_cells
from .route_checkpoint_tracker import CheckpointOccurrence, IntermediateCheckpointTracker
from .route_chunker import limit_chunk_to_horizon
from .route_model import RouteChunk
from .route_preparation import expand

TRANSIT_RANGE_M = 18.
RETRY_RANGE_M = 8.


def eligible_checkpoint(point):
    return point.key and point.role == "normal" and not point.action_json and not point.yaw_explicit


def approach_retry(route, start, iteration, robot_xy, grid, *, refresh_range, tolerance):
    """End a retry on the credited leg, so normal advancement still targets its successor."""
    if not 0 < start < len(route.waypoints):
        return None
    previous, target = route.waypoints[start - 1:start + 1]
    if (not eligible_checkpoint(previous) or not eligible_checkpoint(target)
            or any(p.map_x is None or p.map_y is None for p in (previous, target))
            or math.dist(robot_xy, (previous.map_x, previous.map_y)) > tolerance
            or math.dist(robot_xy, (target.map_x, target.map_y)) <= TRANSIT_RANGE_M
            or previous.distance_to(target) > RETRY_RANGE_M + refresh_range - tolerance):
        return None
    guide = expand([previous, target], RETRY_RANGE_M, False, curve_tangent=True)[1]
    if guide.key or not tolerance < math.dist(robot_xy, (guide.map_x, guide.map_y)) <= RETRY_RANGE_M:
        return None
    cells = footprint_cells(grid, guide.map_x, guide.map_y, math.radians(guide.yaw_deg), .35)
    if not cells or max(cells) >= 253:
        return None
    return RouteChunk((guide,), start - 1, start - 1, iteration)


def approach_point(point, start):
    """Sample the final metre along the line from the rover to the checkpoint."""
    yaw = math.atan2(point.map_y - start[1], point.map_x - start[0])
    return replace(point, map_x=point.map_x - math.cos(yaw),
                   map_y=point.map_y - math.sin(yaw), yaw_deg=math.degrees(yaw))


def next_checkpoint_occurrence(route, chunk, occurrence, mission_id):
    """Return the next real checkpoint after an active occurrence in a loop."""
    if not route.loop or not route.waypoints or occurrence not in chunk.checkpoint_occurrences:
        return None
    offset, _input_index, iteration = occurrence
    origin_absolute = chunk.start + offset
    total = len(route.waypoints)
    origin = origin_absolute % total
    if route.waypoints[origin] != chunk.waypoints[offset]:
        return None
    for advance in range(1, total + 1):
        absolute = origin_absolute + advance
        index = absolute % total
        point = route.waypoints[index]
        if not point.key:
            continue
        next_iteration = iteration + absolute // total - origin_absolute // total
        key = (mission_id, next_iteration, point.input_index)
        return key, point, (index, point.input_index, next_iteration)
    return None


class WaypointOccupancy:
    """Require consecutive lethal observations for the same checkpoint occurrence."""

    def __init__(self):
        self._clear = False
        self._preview_ready = False
        self._key = None
        self._first_stamp = None
        self._last_stamp = None
        self._received_at = None

    def observe(self, key, point, grid, *, received_at):
        if key != self._key:
            self._key = key
            self._first_stamp = None
            self._last_stamp = None
            self._received_at = None
        self._clear = False
        if not math.isfinite(grid.stamp_s) or grid.stamp_s <= 0:
            self._first_stamp = None
            return
        if self._last_stamp is not None and grid.stamp_s <= self._last_stamp:
            return
        previously_confirmed = self.confirmed(key, now=received_at)
        if self._received_at is not None and received_at - self._received_at > 2.0:
            self._first_stamp = None
        self._last_stamp = grid.stamp_s
        self._received_at = received_at
        values = (point.map_x, point.map_y, point.yaw_deg, grid.resolution,
                  grid.origin_x, grid.origin_y)
        if (not eligible_checkpoint(point) or grid.resolution <= 0
                or any(value is None or not math.isfinite(value) for value in values)
                or len(grid.data) != grid.width * grid.height):
            self._first_stamp = None
            return
        cells = footprint_cells(grid, point.map_x, point.map_y, math.radians(point.yaw_deg), .35)
        self._clear = bool(cells) and max(cells) < 253
        if cells is None or 255 in cells or 254 not in cells:
            self._first_stamp = None
        elif self._first_stamp is None:
            self._first_stamp = grid.stamp_s

        # A single boundary cell can disappear on the next map. Delay only
        # the decision to cancel the active goal, never obstacle reporting.
        self._preview_ready = previously_confirmed or bool(cells and cells.count(254) > 1)

    def ready_for_preview(self, key, *, now):
        return self._preview_ready and self.confirmed(key, now=now)

    def cleared(self, key, *, now, after_stamp=None):
        """Only a recent, known free footprint can undo a pending bypass."""
        return (self._clear and self._key == key
                and (after_stamp is None or self._last_stamp > after_stamp)
                and 0 <= now - self._received_at < 1.0)

    def suspected(self, key, *, now):
        return (key == self._key and self._first_stamp is not None
                and 0 <= now - self._received_at < 1.0)

    def confirmed(self, key, *, now):
        return (self._key == key and self._first_stamp is not None
                and self._last_stamp - self._first_stamp >= 1.0
                and 0 <= now - self._received_at < 1.0)


def held_approach(evidence, key, point, start, grid, now):
    """Check the last metre again if a previously occupied target clears under hold."""
    evidence.observe(key, approach_point(point, start), grid, received_at=now)
    if evidence.cleared(key, now=now):
        return "clear"
    return "blocked" if evidence.ready_for_preview(key, now=now) else "wait"


def bypass_checkpoint(route, chunk, occurrence, *, robot_xy, horizon_m, retain_suffix=False):
    """Start a provisional Nav2 request at the next real checkpoint.

    Leave the prepared route and the current chunk intact until the
    replacement is authorized. Indices here refer to the expanded route.
    """
    offset, input_index, iteration = occurrence
    if (not route.loop or not 0 <= offset < len(chunk.waypoints)
            or not math.isfinite(horizon_m) or horizon_m <= 0):
        return None
    point = chunk.waypoints[offset]
    if (not eligible_checkpoint(point) or point.input_index != input_index
            or occurrence not in chunk.checkpoint_occurrences):
        return None
    total = len(route.waypoints)
    origin = (chunk.start + offset) % total
    if route.waypoints[origin] != point:
        return None
    for advance in range(1, total):
        absolute = origin + advance
        index = absolute % total
        successor = route.waypoints[index]
        if not successor.key:
            continue
        coords = (successor.map_x, successor.map_y)
        if (any(value is None or not math.isfinite(value) for value in (*robot_xy, *coords))
                or math.dist(robot_xy, coords) > horizon_m):
            return None
        # A hard successor remains a terminal goal and keeps its action.
        next_iteration = iteration + absolute // total
        cut = offset + advance
        if (retain_suffix and eligible_checkpoint(successor)
                and cut < len(chunk.waypoints) - 1 and chunk.waypoints[cut] == successor):
            # The original window already enforces action and density boundaries.
            # Skip the incoming guides, keeping each remaining visit on its lap.
            laps = tuple(lap for pos, _, lap in chunk.checkpoint_occurrences if pos >= cut)
            suffix = RouteChunk(chunk.waypoints[cut:], index, chunk.end, next_iteration, laps)
            return limit_chunk_to_horizon(
                route, suffix, robot_xy=robot_xy, max_goal_distance_m=horizon_m)
        return RouteChunk((successor,), index, index, next_iteration, (next_iteration,))
    return None


def blocked_guide_count(points, grid, *, now_s):
    """Trim only a contiguous blocked prefix with a real goal in this window."""
    if (not any(p.key for p in points) or grid is None
            or not 0 < grid.stamp_s or not 0 <= now_s - grid.stamp_s < 1.
            or not math.isfinite(grid.resolution) or grid.resolution <= 0
            or not all(map(math.isfinite, (grid.origin_x, grid.origin_y)))
            or len(grid.data) != grid.width * grid.height):
        return 0
    for index, point in enumerate(points):
        if point.key or point.action_json or any(
                v is None or not math.isfinite(v)
                for v in (point.map_x, point.map_y, point.yaw_deg)):
            return index
        cells = footprint_cells(grid, point.map_x, point.map_y, math.radians(point.yaw_deg), .35)
        if not cells or 255 in cells or 254 not in cells:
            return index
    return 0


def transit_failure(reason, previous, attempt):
    """Only terminal maneuver decisions or a failed real retry justify a preview."""
    maneuvers = {
        "maneuver:NEEDS_OPERATOR:PLANNER_LOOP": "PLANNER_LOOP",
        "maneuver:NEEDS_OPERATOR:PLANNER_U_TURN": "PLANNER_U_TURN",
    }
    if reason in maneuvers:
        return maneuvers[reason]
    failures = {
        "candidate_invalid:clearance_degraded": "WAYPOINT_INSUFFICIENT_CLEARANCE",
        "NO_VALID_PATH": "NO_VALID_PATH",
    }
    if attempt > 0 and previous in failures:
        return failures.get(reason)
    return None


class TransitVisit:
    """A provisional detour can credit the original point only from later odometry."""

    def __init__(self, key, point, successor, reason, released_s, max_age_s, *, guided=False):
        self.guide_point = point if guided else None
        self.key = key
        self.successor = successor
        self.reason = reason
        self.released_s = released_s
        occurrence = CheckpointOccurrence(key[2], key[1], point.map_x, point.map_y)
        self.tracker = IntermediateCheckpointTracker((occurrence,), max_age_s=max_age_s)

    def observe(self, sample, now_ros_s, now_steady_s):
        if sample.source_stamp_s <= self.released_s:
            return None
        evidence = self.tracker.observe(sample, now_ros_s=now_ros_s, now_steady_s=now_steady_s)
        return evidence if evidence.accepted else None


def passage_guides(grid, point):
    """Midline of the nearest bounded, low-cost strip along the checkpoint tangent."""
    if (not .05 <= grid.resolution <= .25 or len(grid.data) != grid.width * grid.height
            or not all(math.isfinite(v) for v in (grid.origin_x, grid.origin_y,
                       point.map_x, point.map_y, point.yaw_deg))):
        return None
    yaw = math.radians(point.yaw_deg)
    dx, dy = math.cos(yaw), math.sin(yaw)

    def xy(along, side):
        return point.map_x + along*dx - side*dy, point.map_y + along*dy + side*dx

    # Project one turning radius on either side of the obstruction. Open
    # terrain does not need a guide. Unknown space cannot bound a passage.
    def profile(side):
        peak = 0
        for step in range(-16, 17):
            x, y = xy(step * .25, side)
            col = math.floor((x - grid.origin_x) / grid.resolution)
            row = math.floor((y - grid.origin_y) / grid.resolution)
            if not (0 <= col < grid.width and 0 <= row < grid.height):
                return 255
            peak = max(peak, grid.data[row * grid.width + col])
        return peak

    if not 100 <= profile(0.) < 255:
        return None
    choices = []
    for sign in (-1, 1):
        start = None
        for i in range(1, 17):
            peak = profile(sign * (i - .5) * .25)
            if peak == 255:
                break
            if peak < 100:
                if start is None:
                    start = i
            elif start is not None:
                if (i - start) * .25 >= .76:
                    choices.append(sign * (start + i - 2) * .125)
                break
    for side in sorted(choices, key=abs):
        entry, exit_xy = xy(-4., side), xy(4., side)
        # A low-cost strip can start behind an obstacle. Check the metre
        # before entry too, then try the other side if access is blocked.
        for x, y in (xy(-5., side), entry, exit_xy):
            cells = footprint_cells(grid, x, y, yaw, .35)
            if not cells or max(cells) >= 253:
                break
        else:
            return entry, exit_xy
    return None
