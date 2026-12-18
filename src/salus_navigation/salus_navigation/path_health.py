"""Deterministic health checks for a Nav2 path, isolated from BT plumbing."""

from __future__ import annotations

import hashlib
import math
import struct
import time
from collections.abc import Sequence
from dataclasses import dataclass

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav2_msgs.msg import Costmap
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from salus_interfaces.msg import ControllerPathEvent, PathHealth, ProjectedKeepoutState
from salus_interfaces.srv import EvaluatePathHealth, ValidateCollisionRestart
from tf2_ros import Buffer, TransformException, TransformListener

from .restart_clearance import candidate_start_curvature, footprint_cells, restart_arc_is_clear
from .maneuver_guard import ManeuverConfig, ManeuverWait, inspect_maneuver, guard_reason, forward_suffix


@dataclass(frozen=True)
class CostmapView:
    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float
    stamp_s: float
    # Humble represents Costmap.data as array.array('B'); retain it instead of
    # materializing a Python tuple for the whole rolling grid on every update.
    data: Sequence[int]


@dataclass(frozen=True)
class HealthResult:
    state: int
    reason: str
    costmap_age_s: float
    max_cost: int
    checked_samples: int
    cross_track_error_m: float
    far_x: float | None = None
    far_y: float | None = None


def path_signature(path: Path) -> tuple[object, ...]:
    poses = path.poses
    if not poses:
        return (path.header.frame_id, 0)
    return (path.header.frame_id, len(poses), tuple((round(item.pose.position.x, 2), round(item.pose.position.y, 2)) for item in (poses[0], poses[len(poses) // 2], poses[-1])))


def point_to_segment_distance(x: float, y: float, ax: float, ay: float, bx: float, by: float) -> tuple[float, float]:
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1.0e-9:
        return math.hypot(x - ax, y - ay), 0.0
    ratio = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
    return math.hypot(x - (ax + ratio * dx), y - (ay + ratio * dy)), ratio


def cross_track_error(path: Path, x: float, y: float) -> tuple[float, float]:
    if len(path.poses) < 2:
        return 0.0, 0.0
    best_distance, progress, walked = float("inf"), 0.0, 0.0
    for left, right in zip(path.poses, path.poses[1:]):
        ax, ay = left.pose.position.x, left.pose.position.y
        bx, by = right.pose.position.x, right.pose.position.y
        length = math.hypot(bx - ax, by - ay)
        distance, ratio = point_to_segment_distance(x, y, ax, ay, bx, by)
        if distance < best_distance:
            best_distance, progress = distance, walked + ratio * length
        walked += length
    return best_distance, progress


class PathHealthPolicy:
    """Pure policy: geometry, hysteresis and progress; no ROS side effects."""

    def __init__(self, *, max_distance_m=12.0, sample_step_m=0.25, high_cost=100, lethal_cost=253, high_samples=3, cross_track_replan_m=0.9, cross_track_recover_m=0.6, cross_track_confirmations=3, cooldown_s=1.5, costmap_timeout_s=1.5, progress_timeout_s=5.0, near_horizon_m=5.35, far_persistence_s=1.0) -> None:
        if not math.isfinite(max_distance_m) or max_distance_m <= 0.0:
            raise ValueError("max_distance_m must be finite and positive")
        self.max_distance_m, self.sample_step_m = max_distance_m, sample_step_m
        self.high_cost, self.lethal_cost, self.high_samples = high_cost, lethal_cost, high_samples
        self.cross_track_replan_m, self.cross_track_recover_m = cross_track_replan_m, cross_track_recover_m
        self.cross_track_confirmations, self.cooldown_s = cross_track_confirmations, cooldown_s
        self.costmap_timeout_s, self.progress_timeout_s = costmap_timeout_s, progress_timeout_s
        if not 0.0 < near_horizon_m < max_distance_m:
            raise ValueError("near_horizon_m must be inside the inspected path")
        if not math.isfinite(far_persistence_s) or far_persistence_s <= 0.0:
            raise ValueError("far_persistence_s must be finite and positive")
        self.near_horizon_m, self.far_persistence_s = near_horizon_m, far_persistence_s
        self._cross_count = 0; self._last_replan_s = -float("inf")
        self._signature = None; self._best_progress = 0.0; self._progress_at_s = 0.0
        self._far_since_s = None
        self._far_last_stamp_s = None
        self._far_observation_count = 0
        self._far_xy = None
        self._keepout_revision = None

    @staticmethod
    def _cell_cost(costmap: CostmapView, x: float, y: float) -> int:
        col = math.floor((x - costmap.origin_x) / costmap.resolution)
        row = math.floor((y - costmap.origin_y) / costmap.resolution)
        if not (0 <= col < costmap.width and 0 <= row < costmap.height):
            return 0
        return int(costmap.data[row * costmap.width + col])

    def _footprint_cost(self, costmap: CostmapView, x: float, y: float, yaw: float) -> int:
        # Canonical footprint corners plus centre: sufficient conservative
        # raster sampling for a 0.25 m global costmap without hidden geometry.
        corners = ((0.0, 0.0), (1.05, .38), (1.05, -.38), (-.12, -.38), (-.12, .38))
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        return max(self._cell_cost(costmap, x + dx * cos_yaw - dy * sin_yaw, y + dx * sin_yaw + dy * cos_yaw) for dx, dy in corners)

    def _result(self, state, reason, age, maximum, checked, error, far_xy=None):
        return HealthResult(state, reason, age, maximum, checked, error,
                            None if far_xy is None else far_xy[0],
                            None if far_xy is None else far_xy[1])

    def _reset_far_observation(self):
        self._far_since_s = None
        self._far_last_stamp_s = None
        self._far_observation_count = 0
        self._far_xy = None

    def evaluate(self, path: Path, *, robot_x: float, robot_y: float,
                 costmap: CostmapView | None, now_s: float,
                 tf_available=True, track_active_state=True,
                 keepout_revision: int | None = None,
                 inspect_full_candidate: bool = False) -> HealthResult:
        if not tf_available:
            if track_active_state:
                self._reset_far_observation()
            return self._result(PathHealth.STOP_AND_WAIT, "tf_unavailable", float("inf"), 0, 0, 0.0)
        if costmap is None:
            if track_active_state:
                self._reset_far_observation()
            return self._result(PathHealth.STOP_AND_WAIT, "costmap_unavailable", float("inf"), 0, 0, 0.0)
        age = max(0.0, now_s - costmap.stamp_s)
        if age > self.costmap_timeout_s:
            if track_active_state:
                self._reset_far_observation()
            return self._result(PathHealth.STOP_AND_WAIT, "costmap_stale", age, 0, 0, 0.0)
        if len(path.poses) < 2:
            return self._result(PathHealth.REPLAN, "path_too_short", age, 0, 0, 0.0)

        if track_active_state and keepout_revision is not None:
            if (self._keepout_revision is not None
                    and keepout_revision != self._keepout_revision):
                self._keepout_revision = keepout_revision
                self._reset_far_observation()
                return self._result(PathHealth.REPLAN, "keepout_revision_changed",
                                    age, 0, 0, 0.0)
            self._keepout_revision = keepout_revision

        signature = path_signature(path)
        error, progress = cross_track_error(path, robot_x, robot_y)
        if not track_active_state:
            # A candidate is evaluated independently.  Its validity must not
            # reset the progress, hysteresis or cooldown of the active path.
            return self._evaluate_geometry(path, progress, error, costmap, now_s, age,
                                           track_active_state=False,
                                           inspect_full_candidate=inspect_full_candidate)
        if signature != self._signature:
            self._signature, self._best_progress, self._progress_at_s, self._cross_count = signature, progress, now_s, 0
            self._reset_far_observation()
        elif progress > self._best_progress + 0.05:
            self._best_progress, self._progress_at_s = progress, now_s

        if error >= self.cross_track_replan_m:
            self._cross_count += 1
        elif error <= self.cross_track_recover_m:
            self._cross_count = 0

        geometry = self._evaluate_geometry(path, progress, error, costmap, now_s, age,
                                           track_active_state=True)
        if geometry.reason == "far_obstacle_observed":
            far_xy = (geometry.far_x, geometry.far_y)
            if (self._far_xy is not None
                    and math.hypot(far_xy[0] - self._far_xy[0],
                                   far_xy[1] - self._far_xy[1]) > 1.0):
                self._reset_far_observation()
            if self._far_since_s is None:
                self._far_since_s = now_s
                self._far_xy = far_xy
            if self._far_last_stamp_s != costmap.stamp_s:
                self._far_last_stamp_s = costmap.stamp_s
                self._far_observation_count += 1
            if (self._far_observation_count >= 2
                    and now_s - self._far_since_s >= self.far_persistence_s):
                geometry = self._result(PathHealth.REPLAN, "far_obstacle_persistent",
                                        age, geometry.max_cost, geometry.checked_samples, error)
        else:
            self._reset_far_observation()
        if geometry.state == PathHealth.REPLAN:
            self._last_replan_s = now_s
            return geometry

        if now_s - self._last_replan_s >= self.cooldown_s:
            if self._cross_count >= self.cross_track_confirmations:
                self._last_replan_s = now_s
                return self._result(PathHealth.REPLAN, "cross_track_error", geometry.costmap_age_s,
                                    geometry.max_cost, geometry.checked_samples, error)
            if now_s - self._progress_at_s >= self.progress_timeout_s:
                self._last_replan_s = now_s
                return self._result(PathHealth.REPLAN, "progress_stalled", geometry.costmap_age_s,
                                    geometry.max_cost, geometry.checked_samples, error)
        return geometry

    def _evaluate_geometry(self, path: Path, progress: float, error: float,
                           costmap: CostmapView, now_s: float, age: float,
                           track_active_state: bool,
                           inspect_full_candidate: bool = False) -> HealthResult:
        # Only inspect the part the vehicle still has to traverse.  Checking
        # the path behind the rear axle would cause needless replans when a
        # new obstacle appears after the robot has already passed it.
        maximum = checked = sustained = 0
        far_observed = False
        far_xy = None
        remaining = math.inf if inspect_full_candidate else self.max_distance_m
        walked = 0.0
        for left, right in zip(path.poses, path.poses[1:]):
            ax, ay = left.pose.position.x, left.pose.position.y; bx, by = right.pose.position.x, right.pose.position.y
            dx, dy = bx - ax, by - ay; length = math.hypot(dx, dy)
            if length <= 1.0e-6: continue
            segment_start = max(0.0, progress - walked)
            yaw, distance = math.atan2(dy, dx), segment_start
            while distance <= length and remaining >= 0.0:
                ratio = distance / length
                sample_x, sample_y = ax + ratio * dx, ay + ratio * dy
                cost = self._footprint_cost(costmap, sample_x, sample_y, yaw)
                maximum, checked = max(maximum, cost), checked + 1
                if cost >= self.lethal_cost:
                    if not track_active_state or self.max_distance_m - remaining <= self.near_horizon_m:
                        return self._result(PathHealth.REPLAN, "path_collision", age, maximum, checked, error)
                    far_observed = True
                    if far_xy is None:
                        far_xy = (sample_x, sample_y)
                sustained = sustained + 1 if cost >= self.high_cost else 0
                if sustained >= self.high_samples:
                    if not track_active_state or self.max_distance_m - remaining <= self.near_horizon_m:
                        return self._result(PathHealth.REPLAN, "clearance_degraded", age, maximum, checked, error)
                    far_observed = True
                    if far_xy is None:
                        far_xy = (sample_x, sample_y)
                distance += self.sample_step_m; remaining -= self.sample_step_m
            walked += length
            if remaining < 0.0:
                break

        return self._result(PathHealth.KEEP_PATH,
                            "far_obstacle_observed" if far_observed else "path_healthy",
                            age, maximum, checked, error, far_xy)


def costmap_view_from_message(message: Costmap) -> CostmapView:
    """Adapt a received Costmap without copying its cell sequence."""
    meta = message.metadata
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1.0e-9
    return CostmapView(
        meta.resolution, meta.size_x, meta.size_y,
        meta.origin.position.x, meta.origin.position.y, stamp, message.data,
    )


class PathHealthNode(Node):
    """ROS boundary around PathHealthPolicy, consumed by the thin BT plugin."""

    def __init__(self) -> None:
        super().__init__("path_health")
        for name, value in {
            "costmap_topic": "/global_costmap/costmap_raw",
            "service_name": "/path_health/evaluate",
            "health_topic": "/path_health",
            "base_frame": "base_footprint",
            "costmap_timeout_s": 1.5,
            "tf_timeout_s": 1.5,
            "near_horizon_m": 5.35,
            "max_distance_m": 12.0,
            "far_persistence_s": 1.0,
        }.items():
            self.declare_parameter(name, value)
        self.declare_parameter("maneuver_wait_s", 15.0)
        self.declare_parameter("maneuver_return_m", 1.17)
        self.declare_parameter("maneuver_opposing_rad", 3 * math.pi / 4)
        self.declare_parameter("maneuver_loop_rad", 3 * math.pi / 2)
        self._maneuver_config = ManeuverConfig(
            wait_s=float(self.get_parameter("maneuver_wait_s").value),
            return_m=float(self.get_parameter("maneuver_return_m").value),
            opposing_rad=float(self.get_parameter("maneuver_opposing_rad").value),
            loop_rad=float(self.get_parameter("maneuver_loop_rad").value),
        )
        self._maneuver_wait = ManeuverWait(self._maneuver_config)
        self._maneuver_key = None
        self._maneuver_progress_m = 0.0
        # Safety/recovery deadlines must advance even when /clock is paused.
        self.create_timer(0.1, self._tick_maneuver_wait,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._costmap = None
        self._awaiting_initial_path = False
        self._inputs_pub = self.create_publisher(PathHealth, "/path_health/inputs", 1)
        self.create_timer(0.2, self._publish_inputs,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._last_evidence = {}
        self._restart_evidence_enabled = bool(
            self.declare_parameter("experimental_restart_evidence", False).value)
        self._restart_local_grid = None
        self._restart_candidate = None
        self._restart_after_ns = 0
        if self._restart_evidence_enabled:
            self.create_subscription(Costmap, "/local_costmap/costmap_raw",
                                     self._on_restart_local_costmap, 10)
            self.create_subscription(ControllerPathEvent, "/controller_server/path_events",
                                     self._on_restart_controller_event, 10)
            if (self.get_parameter("use_sim_time").value
                    and self.declare_parameter("polo_replan", False).value):
                from builtin_interfaces.msg import Time
                self.create_subscription(Time, "/polo/slow_replan", self._on_slow_replan, 1)
            self.create_service(ValidateCollisionRestart, "/path_health/validate_collision_restart",
                                self._on_validate_collision_restart)
        self._evidence_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self._keepout_revision = None
        self._policy = PathHealthPolicy(
            costmap_timeout_s=float(self.get_parameter("costmap_timeout_s").value),
            max_distance_m=float(self.get_parameter("max_distance_m").value),
            near_horizon_m=float(self.get_parameter("near_horizon_m").value),
            far_persistence_s=float(self.get_parameter("far_persistence_s").value),
        )
        self._pub = self.create_publisher(PathHealth, str(self.get_parameter("health_topic").value), 10)
        self.create_subscription(Costmap, str(self.get_parameter("costmap_topic").value), self._on_costmap, 10)
        keepout_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            ProjectedKeepoutState, "/zones_manager/projected_keepouts",
            self._on_keepouts, keepout_qos,
        )
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._terminal_waypoint = self.create_publisher(
            PoseStamped, "/path_health/terminal_waypoint",
            QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(EvaluatePathHealth, str(self.get_parameter("service_name").value), self._on_evaluate)

    def _on_costmap(self, message):
        self._costmap_frame = message.header.frame_id
        self._costmap = costmap_view_from_message(message)
        self._costmap_received_at = time.monotonic()
        self._costmap_received_ns = time.time_ns()

    def _on_restart_controller_event(self, message):
        if message.kind == ControllerPathEvent.COLLISION_PREDICTED:
            self._restart_after_ns = message.stamp.sec * 1_000_000_000 + message.stamp.nanosec
            self._restart_candidate = None

    def _on_slow_replan(self, stamp):
        # Invalidate only the old plan. ACTIVE evaluation drives the normal
        # planner branch. This request cannot grant a restart permission.
        blocked = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = self.get_clock().now().nanoseconds - blocked
        if (not 0 <= age < 1_000_000_000 or blocked <= self._restart_after_ns
                or self._restart_candidate is None):
            return
        plan = self._restart_candidate[0].header.stamp
        if not 0 < plan.sec * 1_000_000_000 + plan.nanosec <= blocked:
            return
        self._restart_after_ns = blocked
        self._restart_candidate = None
        self.get_logger().info(f"SLOW_REPLAN accepted ns={blocked}")

    def _on_restart_local_costmap(self, message):
        self._restart_local_grid = (message.header.frame_id, costmap_view_from_message(message))

    def _local_restart_arc_is_clear(self, now_s, curvature):
        if self._restart_local_grid is None or curvature is None:
            return False
        frame, grid = self._restart_local_grid
        if not frame:
            return False
        try:
            transform = self._tf_buffer.lookup_transform_core(
                frame, str(self.get_parameter("base_frame").value), rclpy.time.Time())
        except TransformException:
            return False
        stamp = transform.header.stamp
        age = now_s - stamp.sec - stamp.nanosec * 1e-9
        if not 0 <= age <= float(self.get_parameter("tf_timeout_s").value):
            return False
        position = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return restart_arc_is_clear(
            grid, x=position.x, y=position.y, yaw=yaw, curvature=curvature, now_s=now_s,
        )

    def _on_validate_collision_restart(self, request, response):
        candidate = self._restart_candidate
        grid = self._costmap
        local = self._restart_local_grid
        if candidate is None or grid is None or local is None:
            return response
        path, goals = candidate
        stamp = request.path_header.stamp
        path_s = stamp.sec + stamp.nanosec * 1e-9
        blocked = request.blocked_at
        blocked_s = blocked.sec + blocked.nanosec * 1e-9
        if (path.header != request.path_header or len(path.poses) != request.pose_count
                or not min(path_s, grid.stamp_s, local[1].stamp_s) > blocked_s
                or path.header.frame_id != self._costmap_frame):
            return response
        now_s = self.get_clock().now().nanoseconds * 1e-9
        try:
            transform = self._tf_buffer.lookup_transform_core(
                path.header.frame_id, str(self.get_parameter("base_frame").value), rclpy.time.Time())
        except TransformException:
            return response
        stamp = transform.header.stamp
        if not 0 <= now_s - stamp.sec - stamp.nanosec * 1e-9 <= float(
                self.get_parameter("tf_timeout_s").value):
            return response
        point = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        maneuver = inspect_maneuver(
            tuple((p.pose.position.x, p.pose.position.y) for p in path.poses),
            robot_yaw=yaw, goals=goals, config=self._maneuver_config,
        )
        health = self._policy.evaluate(
            path, robot_x=point.x, robot_y=point.y, costmap=grid,
            now_s=now_s, track_active_state=False, inspect_full_candidate=True,
        )
        endpoint = path.poses[-1].pose
        last = endpoint.orientation
        target_yaw = math.atan2(2 * (last.w * last.z + last.x * last.y),
                                1 - 2 * (last.y**2 + last.z**2))
        target = goals[-1] if goals else (endpoint.position.x, endpoint.position.y)
        target_cells = footprint_cells(grid, *target, target_yaw, .35)
        response.clear = (
            target_cells is not None and all(cost < 253 for cost in target_cells)
            and not maneuver.reason and health.state == PathHealth.KEEP_PATH
            and restart_arc_is_clear(
                grid, x=point.x, y=point.y, yaw=yaw, curvature=request.curvature, now_s=now_s)
            and self._local_restart_arc_is_clear(now_s, request.curvature)
        )
        if response.clear:
            expiry_ns = int((min(grid.stamp_s, local[1].stamp_s) + 1.0) * 1e9)
            response.valid_until.sec, response.valid_until.nanosec = divmod(expiry_ns, 1_000_000_000)
        return response

    def _lookup_robot(self, frame, now_s):
        # BufferCore queries do not block the subscription executor.
        transform = self._tf_buffer.lookup_transform_core(
            frame, str(self.get_parameter("base_frame").value), rclpy.time.Time())
        stamp = transform.header.stamp
        age = now_s - stamp.sec - stamp.nanosec * 1.0e-9
        if age > float(self.get_parameter("tf_timeout_s").value):
            raise TransformException("transform_stale")
        return transform.transform

    def _publish_inputs(self):
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1.0e-9
        reason = "inputs_fresh"
        if self._costmap is None:
            reason = "costmap_unavailable"
        elif max(now_s - self._costmap.stamp_s,
                 time.monotonic() - self._costmap_received_at) > self._policy.costmap_timeout_s:
            reason = "costmap_stale"
        else:
            try:
                self._lookup_robot(self._costmap_frame, now_s)
            except TransformException:
                reason = "tf_unavailable"
        self._inputs_pub.publish(PathHealth(
            stamp=now.to_msg(), reason=reason,
            state=PathHealth.KEEP_PATH if reason == "inputs_fresh" else PathHealth.STOP_AND_WAIT,
        ))

    def _on_keepouts(self, message):
        self._keepout_revision = int(message.revision)

    def _tick_maneuver_wait(self):
        decision = self._maneuver_wait.snapshot(time.monotonic())
        if decision.state != "CLEAR":
            message = PathHealth()
            message.stamp = self.get_clock().now().to_msg()
            message.state = PathHealth.STOP_AND_WAIT
            message.reason = guard_reason(decision)
            message.wait_remaining_s = decision.remaining_s
            self._pub.publish(message)

    def _publish_evaluation_evidence(self, request, message, evaluated_pose):
        tick = time.monotonic()
        previous = self._last_evidence.get(request.context)
        stamp = request.path.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        outcome = (message.state, message.reason, stamp_ns)
        if previous and previous[0] == outcome and tick - previous[1] < 1.0:
            return
        self._last_evidence[request.context] = (outcome, tick)
        digest = hashlib.sha256(request.path.header.frame_id.encode())
        for pose in request.path.poses:
            position = pose.pose.position
            orientation = pose.pose.orientation
            digest.update(struct.pack(
                "<7d", position.x, position.y, position.z, orientation.x,
                orientation.y, orientation.z, orientation.w,
            ))
        details = {
            "context": request.context,
            "reason": message.reason,
            "path_sha256": digest.hexdigest(),
            "path_stamp_ns": stamp_ns,
            "raw_costmap_stamp_s": self._costmap.stamp_s if self._costmap else "",
            "raw_costmap_received_unix_ns": getattr(self, "_costmap_received_ns", ""),
            "raw_costmap_age_s": message.costmap_age_s,
        }
        if (self._restart_evidence_enabled and evaluated_pose is not None
                and request.context == EvaluatePathHealth.Request.CANDIDATE
                and message.state == PathHealth.KEEP_PATH and self._costmap is not None):
            x, y, yaw = evaluated_pose
            curvature = candidate_start_curvature(request.path, x, y, yaw)
            now_s = message.stamp.sec + message.stamp.nanosec * 1e-9
            details["restart_candidate_curvature"] = curvature
            details["restart_global_arc_clear"] = curvature is not None and restart_arc_is_clear(
                self._costmap, x=x, y=y, yaw=yaw, curvature=curvature,
                now_s=now_s,
            )
            details["restart_local_arc_clear"] = self._local_restart_arc_is_clear(now_s, curvature)
        status = DiagnosticStatus(
            name="path_health/evaluation",
            level=DiagnosticStatus.OK if message.state == PathHealth.KEEP_PATH else DiagnosticStatus.WARN,
            message=message.reason,
            values=[KeyValue(key=key, value=str(value)) for key, value in details.items()],
        )
        report = DiagnosticArray(status=[status])
        report.header.stamp = message.stamp
        self._evidence_pub.publish(report)

    def _on_evaluate(self, request, response):
        if request.context == EvaluatePathHealth.Request.RESET:
            self._restart_candidate = None
            self._awaiting_initial_path = True
            self._maneuver_wait.reset()
            self._maneuver_key = None
            self._maneuver_progress_m = 0.0
            # Reset removes the terminal latch, but does not grant motion.
            # Only an evaluated path may release the automatic stop.
            message = PathHealth()
            message.state = PathHealth.STOP_AND_WAIT
            message.reason = "new_goal_pending_path"
            message.stamp = self.get_clock().now().to_msg()
            self._pub.publish(message)
            response.health = message
            return response
        probe = request.context == EvaluatePathHealth.Request.PROBE
        candidate = probe or request.context == EvaluatePathHealth.Request.CANDIDATE
        maneuver = None
        evaluated_pose = None
        key = None
        evaluated_at = self.get_clock().now()
        now_s = evaluated_at.nanoseconds * 1.0e-9
        path_frame = request.path.header.frame_id
        path_stamp = request.path.header.stamp
        path_stamp_ns = path_stamp.sec * 1_000_000_000 + path_stamp.nanosec
        if (self._restart_evidence_enabled and self._restart_after_ns
                and request.context == EvaluatePathHealth.Request.ACTIVE
                and path_stamp_ns <= self._restart_after_ns):
            result = self._policy._result(PathHealth.REPLAN, "collision_requires_new_plan",
                                          0.0, 0, 0, 0.0)
        elif len(request.path.poses) < 2:
            # There is no active route on the first tick.  This is the one
            # deliberate reason to enter the planner branch without TF.
            result = self._policy._result(PathHealth.REPLAN, "path_missing", 0.0, 0, 0, 0.0)
        elif (candidate
              and request.goals
              and request.goals[-1].header.frame_id == path_frame
              and math.hypot(
                  request.path.poses[-1].pose.position.x - request.goals[-1].pose.position.x,
                  request.path.poses[-1].pose.position.y - request.goals[-1].pose.position.y,
              ) > 0.75):
            result = self._policy._result(PathHealth.STOP_AND_WAIT,
                                          "candidate_invalid:goal_not_reached",
                                          0.0, 0, 0, 0.0)
        elif not path_frame:
            if request.context == EvaluatePathHealth.Request.ACTIVE:
                self._policy._reset_far_observation()
            result = self._policy._result(PathHealth.STOP_AND_WAIT, "path_frame_missing", float("inf"), 0, 0, 0.0)
        elif self._costmap is not None and path_frame != self._costmap_frame:
            if request.context == EvaluatePathHealth.Request.ACTIVE:
                self._policy._reset_far_observation()
            result = self._policy._result(PathHealth.STOP_AND_WAIT, "costmap_frame_mismatch", float("inf"), 0, 0, 0.0)
        else:
            try:
                transform = self._lookup_robot(path_frame, now_s)
                point, rotation = transform.translation, transform.rotation
                yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                                 1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
                evaluated_pose = (point.x, point.y, yaw)
                points = tuple((pose.pose.position.x, pose.pose.position.y)
                               for pose in request.path.poses)
                key = (path_frame, points)  # sparse signatures miss inserted loops
                remaining = points
                if request.context == EvaluatePathHealth.Request.ACTIVE:
                    if key != self._maneuver_key:
                        self._maneuver_key, self._maneuver_progress_m = key, 0.0
                    remaining, self._maneuver_progress_m = forward_suffix(
                        points, (point.x, point.y), self._maneuver_progress_m)
                maneuver = inspect_maneuver(
                    remaining, robot_yaw=yaw,
                    goals=tuple((p.pose.position.x, p.pose.position.y) for p in request.goals),
                    config=self._maneuver_config)
                result = self._policy.evaluate(
                    request.path, robot_x=point.x, robot_y=point.y,
                    costmap=self._costmap, now_s=now_s,
                    track_active_state=request.context == EvaluatePathHealth.Request.ACTIVE,
                    keepout_revision=self._keepout_revision,
                    inspect_full_candidate=probe)
                if candidate and result.state != PathHealth.KEEP_PATH:
                    result = self._policy._result(
                        PathHealth.STOP_AND_WAIT,
                        f"candidate_invalid:{result.reason}",
                        result.costmap_age_s, result.max_cost,
                        result.checked_samples, result.cross_track_error_m)
            except Exception as exc:
                if request.context == EvaluatePathHealth.Request.ACTIVE:
                    self._policy._reset_far_observation()
                # The BT service has a bounded timeout.  A malformed or
                # temporarily unavailable TF lookup must become a safe result,
                # never an unhandled callback that leaves Nav2 waiting.
                result = self._policy._result(
                    PathHealth.STOP_AND_WAIT,
                    f"tf_unavailable:{type(exc).__name__}",
                    float("inf"), 0, 0, 0.0)
        if probe:
            response.health.stamp = evaluated_at.to_msg()
            response.health.checked_samples = result.checked_samples
            response.health.max_cost = result.max_cost
            response.health.costmap_age_s = result.costmap_age_s
            response.health.cross_track_error_m = result.cross_track_error_m
            response.health.state = result.state
            response.health.reason = result.reason
            if maneuver is not None and maneuver.reason:
                response.health.state = PathHealth.STOP_AND_WAIT
                response.health.reason = f"probe_maneuver:{maneuver.reason}"
            return response
        admissible = result.state == PathHealth.KEEP_PATH
        decision = self._maneuver_wait.observe(
            now_s=time.monotonic(), reason="" if maneuver is None else maneuver.reason,
            key=key, candidate=candidate, valid=admissible)
        published = result
        if decision.state != "CLEAR":
            published = self._policy._result(
                PathHealth.STOP_AND_WAIT, guard_reason(decision), result.costmap_age_s,
                result.max_cost, result.checked_samples, result.cross_track_error_m)
            # A good candidate may be copied, but cannot release an old active
            # path. Only its subsequent ACTIVE observation clears the stop.
            if not (candidate and admissible and maneuver is not None
                    and not maneuver.reason and decision.state == "WAITING_REPLAN"):
                result = published
        message = PathHealth(); message.stamp = self.get_clock().now().to_msg(); message.state, message.reason = published.state, published.reason
        if self._awaiting_initial_path:
            if published.state == PathHealth.KEEP_PATH and published.checked_samples > 0:
                self._awaiting_initial_path = False
            elif published.state != PathHealth.STOP_AND_WAIT:
                # The planner still sees REPLAN, but the command arbiter
                # must retain the stop until a path has passed admission.
                message.state, message.reason = PathHealth.STOP_AND_WAIT, "new_goal_pending_path"
        message.costmap_age_s, message.max_cost, message.checked_samples, message.cross_track_error_m = result.costmap_age_s, result.max_cost, result.checked_samples, result.cross_track_error_m
        message.wait_remaining_s = decision.remaining_s
        self._pub.publish(message)
        if self._restart_evidence_enabled and candidate:
            self._restart_candidate = (
                (request.path, tuple((p.pose.position.x, p.pose.position.y) for p in request.goals))
                if result.state == PathHealth.KEEP_PATH else None
            )
        if (candidate and result.state == PathHealth.KEEP_PATH and request.goals
                and request.goals[-1].header.frame_id == path_frame == "map"
                and path_stamp_ns > 0):
            reference = PoseStamped(header=request.path.header, pose=request.goals[-1].pose)
            self._terminal_waypoint.publish(reference)
        self._publish_evaluation_evidence(request, message, evaluated_pose)
        response.health = PathHealth()
        response.health.stamp = message.stamp
        response.health.wait_remaining_s = decision.remaining_s
        response.health.state, response.health.reason = result.state, result.reason
        response.health.costmap_age_s = result.costmap_age_s
        response.health.max_cost = result.max_cost
        response.health.checked_samples = result.checked_samples
        response.health.cross_track_error_m = result.cross_track_error_m
        return response


def main(args=None):
    rclpy.init(args=args); node = PathHealthNode()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.shutdown()
