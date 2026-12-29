"""ROS adapter for the navigation snapshot contract defined in ADR 0004."""

from dataclasses import dataclass
import copy
import math
import threading
import time
from typing import Any, Dict, Optional, Tuple

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PolygonStamped
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from salus_interfaces.msg import NavSnapshotLayers, NavTelemetry, ProjectedKeepoutState
from salus_interfaces.srv import GetNavScene, GetNavSnapshot
from salus_navigation.live_scene import encode_scene
from nav2_msgs.msg import CollisionMonitorState
from salus_navigation.snapshot_renderer import (
    Grid,
    KeepoutPolygon,
    Polyline,
    SnapshotScene,
    Transform2D,
    render,
    validate_png_compression,
)


@dataclass(frozen=True)
class Cached:
    message: Any
    first_received_monotonic: float
    last_received_monotonic: float | None = None

    @property
    def freshness_received_monotonic(self) -> float:
        """Return the receipt used by a headerless stream's freshness policy."""
        return (
            self.last_received_monotonic
            if self.last_received_monotonic is not None
            else self.first_received_monotonic
        )


@dataclass(frozen=True)
class SelectedPlan:
    """A plan plus whether it is retained action state rather than fresh ROS data."""

    cached: Cached
    retained: bool


@dataclass
class ActivePlanRetention:
    """Keep a diagnostic plan only for the navigation action that produced it.

    Nav2 publishes ``/plan`` on planning/replanning, rather than as a sensor
    stream. Its header therefore becomes old while a healthy action is still
    executing. A retained plan is visual-only: it is discarded as soon as the
    corresponding navigation action is no longer active and never changes the
    snapshot's required TF/costmap freshness gates.
    """

    goal_active: bool = False
    telemetry_seen: bool = False
    held_plan: Cached | None = None

    def update_goal(
        self,
        goal_active: bool,
        *,
        fresh_plan: Cached | None = None,
    ) -> None:
        """Track action lifetime and latch a plan published before acceptance."""
        was_active = self.goal_active
        self.telemetry_seen = True
        self.goal_active = bool(goal_active)
        if not self.goal_active:
            self.held_plan = None
        elif not was_active and fresh_plan is not None:
            # Nav2 normally publishes the initial /plan before the action
            # acceptance reaches nav_command_server telemetry.  That plan is
            # valid diagnostic state for this action if it is still fresh.
            self.held_plan = fresh_plan

    def update_plan(self, cached: Cached) -> None:
        if self.goal_active:
            self.held_plan = cached

    def select(self, fresh_plan: Cached | None, *, telemetry_fresh: bool) -> SelectedPlan | None:
        # Once telemetry has explicitly reported an inactive action, a fresh
        # /plan message from that completed action must not be rendered.
        if self.telemetry_seen and not self.goal_active:
            return None
        if fresh_plan is not None:
            return SelectedPlan(fresh_plan, retained=False)
        if self.goal_active and telemetry_fresh:
            return SelectedPlan(self.held_plan, retained=True) if self.held_plan else None
        return None


def is_fresh(stamp_ns: int, now_ns: int, received_monotonic: float,
             now_monotonic: float, max_age_s: float, startup_grace_s: float) -> bool:
    """Pure freshness policy from ADR 0004."""
    if stamp_ns <= 0 or now_ns <= 0:
        return now_monotonic - received_monotonic <= startup_grace_s
    age_ns = now_ns - stamp_ns
    return 0 <= age_ns <= int(max_age_s * 1_000_000_000)


def apply_grid_update(grid: OccupancyGrid, update: OccupancyGridUpdate) -> Optional[OccupancyGrid]:
    """Return a copied grid with one valid Nav2 incremental update applied."""
    width, height = int(update.width), int(update.height)
    x, y = int(update.x), int(update.y)
    if (width <= 0 or height <= 0 or x < 0 or y < 0
            or x + width > grid.info.width or y + height > grid.info.height
            or len(update.data) != width * height):
        return None
    result = copy.deepcopy(grid)
    # Patch the private signed-byte array without rebuilding the whole grid as a list.
    values = result.data
    for row in range(height):
        source = row * width
        target = (y + row) * int(grid.info.width) + x
        values[target:target + width] = update.data[source:source + width]
    result.header.stamp = update.header.stamp
    if update.header.frame_id:
        result.header.frame_id = update.header.frame_id
    return result


class NavSnapshotServer(Node):
    """Owns ROS I/O only; rendering is delegated to ``snapshot_renderer``."""

    def __init__(self) -> None:
        super().__init__("nav_snapshot_server")
        defaults = {
            "get_snapshot_service": "/nav_snapshot_server/get_nav_snapshot",
            "local_costmap_topic": "/local_costmap/costmap",
            "local_costmap_updates_topic": "/local_costmap/costmap_updates",
            "global_costmap_topic": "/global_costmap/costmap",
            "global_costmap_updates_topic": "/global_costmap/costmap_updates",
            "projected_keepouts_topic": "/zones_manager/projected_keepouts",
            "local_footprint_topic": "/local_costmap/published_footprint",
            "stop_zone_topic": "/stop_zone_raw",
            "collision_polygons_topic": "/collision_monitor/polygons",
            "scan_topic": "/scan_clean",
            "plan_topic": "/plan",
            "nav_telemetry_topic": "/nav_command_server/telemetry",
            "mission_path_topic": "/route_executor/mission_path",
            "active_chunk_path_topic": "/route_executor/active_chunk_path",
            "base_frame": "base_footprint",
            "snapshot_extent_m": 30.0,
            "snapshot_size_px": 384,
            "snapshot_global_inset_px": 160,
            "snapshot_png_compression": 6,
            "snapshot_timeout_ms": 500,
            "tf_timeout_s": 0.2,
            "local_costmap_max_age_s": 2.0,
            "dynamic_layer_max_age_s": 2.0,
            "startup_grace_s": 5.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._parameter = {name: self.get_parameter(name).value for name in defaults}
        self._parameter["snapshot_extent_m"] = max(5.0, float(self._parameter["snapshot_extent_m"]))
        self._parameter["snapshot_size_px"] = max(128, min(1024, int(self._parameter["snapshot_size_px"])))
        self._parameter["snapshot_global_inset_px"] = max(
            32,
            min(self._parameter["snapshot_size_px"] // 2, int(self._parameter["snapshot_global_inset_px"])),
        )
        self._parameter["snapshot_png_compression"] = validate_png_compression(
            self._parameter["snapshot_png_compression"]
        )
        self._parameter["snapshot_timeout_ms"] = max(100, int(self._parameter["snapshot_timeout_ms"]))
        self._parameter["tf_timeout_s"] = max(0.05, float(self._parameter["tf_timeout_s"]))
        self._parameter["local_costmap_max_age_s"] = max(0.1, float(self._parameter["local_costmap_max_age_s"]))
        self._parameter["dynamic_layer_max_age_s"] = max(0.1, float(self._parameter["dynamic_layer_max_age_s"]))
        self._parameter["startup_grace_s"] = max(0.0, float(self._parameter["startup_grace_s"]))
        self._lock = threading.Lock()
        self._cache: Dict[str, Cached] = {}
        self._plan_retention = ActivePlanRetention()
        # Rendering may take longer than a costmap publication period.  Keep
        # subscriptions and the service in different groups so a request can
        # never starve freshness-critical cache updates.
        self._cache_callbacks = MutuallyExclusiveCallbackGroup()
        self._service_callbacks = MutuallyExclusiveCallbackGroup()
        self._tf = Buffer(cache_time=Duration(seconds=10.0))
        self._listener = TransformListener(self._tf, self)
        grid_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscribe = lambda message_type, topic, callback, qos: self.create_subscription(
            message_type, topic, callback, qos, callback_group=self._cache_callbacks)
        subscribe(
            OccupancyGrid, self._parameter["local_costmap_topic"],
            lambda msg: self._cache_message("local", msg), grid_qos)
        subscribe(
            OccupancyGrid, self._parameter["global_costmap_topic"],
            lambda msg: self._cache_message("global", msg), grid_qos)
        subscribe(
            OccupancyGridUpdate, self._parameter["local_costmap_updates_topic"],
            lambda msg: self._cache_grid_update("local", msg), 10)
        subscribe(
            OccupancyGridUpdate, self._parameter["global_costmap_updates_topic"],
            lambda msg: self._cache_grid_update("global", msg), 10)
        projected_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                   reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscribe(
            ProjectedKeepoutState, self._parameter["projected_keepouts_topic"],
            lambda msg: self._cache_message("keepout", msg), projected_qos)
        subscribe(
            PolygonStamped, self._parameter["local_footprint_topic"],
            lambda msg: self._cache_message("footprint", msg), 10)
        subscribe(
            PolygonStamped, self._parameter["stop_zone_topic"],
            lambda msg: self._cache_message("stop_zone", msg), 10)
        subscribe(
            MarkerArray, self._parameter["collision_polygons_topic"],
            lambda msg: self._cache_message("collision", msg), 10)
        subscribe(
            LaserScan, self._parameter["scan_topic"],
            lambda msg: self._cache_message("scan", msg), qos_profile_sensor_data)
        for key, topic in (("slow", "/slow_zone_raw"), ("critical", "/critical_slow_zone_raw")):
            subscribe(PolygonStamped, topic,
                      lambda msg, key=key: self._cache_message(key, msg), 1)
        subscribe(CollisionMonitorState, "/collision_monitor_state",
                  lambda msg: self._cache_message("monitor", msg), 1)
        subscribe(Path, self._parameter["plan_topic"], self._cache_plan, 10)
        subscribe(
            NavTelemetry,
            self._parameter["nav_telemetry_topic"],
            self._cache_nav_telemetry,
            10,
        )
        route_path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        subscribe(
            Path,
            self._parameter["mission_path_topic"],
            lambda msg: self._cache_message("mission_path", msg),
            route_path_qos,
        )
        subscribe(
            Path,
            self._parameter["active_chunk_path_topic"],
            lambda msg: self._cache_message("active_chunk_path", msg),
            route_path_qos,
        )
        self.create_service(
            GetNavSnapshot,
            self._parameter["get_snapshot_service"],
            self._on_snapshot,
            callback_group=self._service_callbacks,
        )

        self.create_service(
            GetNavScene, "/nav_snapshot_server/get_nav_scene", self._on_scene,
            callback_group=self._service_callbacks,
        )

    def _cache_message(self, key: str, message: Any) -> None:
        with self._lock:
            previous = self._cache.get(key)
            now = time.monotonic()
            first = previous.first_received_monotonic if previous else now
            self._cache[key] = Cached(message, first, now)

    def _cache_plan(self, message: Path) -> None:
        with self._lock:
            previous = self._cache.get("plan")
            now = time.monotonic()
            first = previous.first_received_monotonic if previous else now
            cached = Cached(message, first, now)
            self._cache["plan"] = cached
            self._plan_retention.update_plan(cached)

    def _cache_nav_telemetry(self, message: NavTelemetry) -> None:
        with self._lock:
            previous = self._cache.get("nav_telemetry")
            now = time.monotonic()
            first = previous.first_received_monotonic if previous else now
            self._cache["nav_telemetry"] = Cached(message, first, now)
            plan = self._cache.get("plan")
            fresh_plan = (
                plan if plan is not None and self._stamp_age_ok(plan, False)
                else None
            )
            self._plan_retention.update_goal(
                bool(message.goal_active), fresh_plan=fresh_plan
            )

    def _cache_grid_update(self, key: str, update: OccupancyGridUpdate) -> None:
        with self._lock:
            previous = self._cache.get(key)
            if previous is None:
                return
            updated = apply_grid_update(previous.message, update)
            if updated is not None:
                self._cache[key] = Cached(
                    updated, previous.first_received_monotonic, time.monotonic()
                )

    def _copy_cache(self) -> tuple[Dict[str, Cached], ActivePlanRetention]:
        with self._lock:
            return dict(self._cache), ActivePlanRetention(
                goal_active=self._plan_retention.goal_active,
                telemetry_seen=self._plan_retention.telemetry_seen,
                held_plan=self._plan_retention.held_plan,
            )

    def _stamp_age_ok(
        self,
        cached: Cached,
        required: bool,
        *,
        use_last_received: bool = False,
    ) -> bool:
        stamp = self._message_stamp(cached.message)
        stamp_ns = int(getattr(stamp, "sec", 0)) * 1_000_000_000 + int(getattr(stamp, "nanosec", 0))
        now_ns = self.get_clock().now().nanoseconds
        max_age = float(self._parameter["local_costmap_max_age_s"] if required else self._parameter["dynamic_layer_max_age_s"])
        received = (
            cached.freshness_received_monotonic
            if use_last_received
            else cached.first_received_monotonic
        )
        if use_last_received and stamp_ns <= 0:
            age_s = time.monotonic() - received
            return 0.0 <= age_s <= max_age
        return is_fresh(
            stamp_ns, now_ns, received, time.monotonic(),
            max_age, float(self._parameter["startup_grace_s"]),
        )

    @staticmethod
    def _message_stamp(message: Any) -> TimeMsg:
        header = getattr(message, "header", None)
        if header is not None:
            return header.stamp
        newest = TimeMsg()
        for marker in getattr(message, "markers", ()):
            stamp = marker.header.stamp
            if (stamp.sec, stamp.nanosec) > (newest.sec, newest.nanosec):
                newest = stamp
        return newest

    @staticmethod
    def _grid(message: OccupancyGrid, transform: Optional[Transform2D] = None) -> Optional[Grid]:
        info = message.info
        values = (info.resolution, info.origin.position.x, info.origin.position.y)
        if (info.width <= 0 or info.height <= 0 or not all(math.isfinite(value) for value in values)
                or info.resolution <= 0.0 or len(message.data) != info.width * info.height):
            return None
        return Grid(message.header.frame_id, float(info.resolution),
                    (float(info.origin.position.x), float(info.origin.position.y)),
                    int(info.width), int(info.height), message.data, transform)

    def _transform(self, target: str, source: str, stamp: TimeMsg | Time) -> Optional[Transform2D]:
        if not target or not source or target == source:
            return Transform2D(source, target, 0.0, 0.0, 0.0)
        try:
            lookup_time = stamp if isinstance(stamp, Time) else Time.from_msg(stamp)
            transform = self._tf.lookup_transform(target, source, lookup_time, Duration(seconds=float(self._parameter["tf_timeout_s"])))
        except TransformException as exc:
            self.get_logger().warning(
                f"TF {source} -> {target} at {lookup_time.nanoseconds} ns: "
                f"{type(exc).__name__}: {exc}",
                throttle_duration_sec=5.0,
            )
            return None
        q = transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = transform.transform.translation
        return Transform2D(source, target, float(t.x), float(t.y), yaw)

    def _polyline(self, message: PolygonStamped, color: Tuple[int, int, int], target: str) -> Optional[Polyline]:
        points = tuple((float(point.x), float(point.y)) for point in message.polygon.points)
        source = message.header.frame_id or str(self._parameter["base_frame"])
        transform = self._transform(target, source, message.header.stamp)
        return Polyline(source, points, color, 2, True, transform) if len(points) >= 3 and transform else None

    def _scan(self, message: LaserScan, target: str) -> Optional[Polyline]:
        points = []
        for index, distance in enumerate(message.ranges):
            if not math.isfinite(distance) or distance < message.range_min or distance > message.range_max:
                continue
            angle = message.angle_min + index * message.angle_increment
            points.append((float(distance * math.cos(angle)), float(distance * math.sin(angle))))
        source = message.header.frame_id or str(self._parameter["base_frame"])
        transform = self._transform(target, source, message.header.stamp)
        return Polyline(source, tuple(points), (99, 117, 255), 1, False, transform) if points and transform else None

    def _path(
        self,
        message: Path,
        target: str,
        color: Tuple[int, int, int],
        *,
        use_latest_transform: bool = False,
        thickness: int = 2,
    ) -> Optional[Polyline]:
        points = tuple((float(pose.pose.position.x), float(pose.pose.position.y)) for pose in message.poses)
        source = message.header.frame_id or (message.poses[0].header.frame_id if message.poses else "") or str(self._parameter["base_frame"])
        stamp = Time() if use_latest_transform else message.header.stamp
        transform = self._transform(target, source, stamp)
        return Polyline(source, points, color, thickness, False, transform) if len(points) >= 2 and transform else None

    def _collision(self, message: MarkerArray, target: str) -> Tuple[Polyline, ...]:
        result = []
        for marker in message.markers:
            if len(marker.points) < 2:
                continue
            quaternion = marker.pose.orientation
            yaw = math.atan2(
                2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
            )
            cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
            points = tuple((
                float(marker.pose.position.x + cos_yaw * point.x - sin_yaw * point.y),
                float(marker.pose.position.y + sin_yaw * point.x + cos_yaw * point.y),
            ) for point in marker.points)
            color = (int(marker.color.b * 255), int(marker.color.g * 255), int(marker.color.r * 255))
            source = marker.header.frame_id or str(self._parameter["base_frame"])
            transform = self._transform(target, source, marker.header.stamp)
            if transform is None:
                continue
            marker_color = color if any(color) else (0, 200, 255)
            if marker.type == Marker.LINE_LIST:
                result.extend(
                    Polyline(source, tuple(points[index:index + 2]), marker_color, 2, False, transform)
                    for index in range(0, len(points) - 1, 2)
                )
            else:
                closed = marker.type == Marker.LINE_STRIP and len(points) >= 3 and points[0] != points[-1]
                result.append(Polyline(source, points, marker_color, 2, closed, transform))
        return tuple(result)

    def _keepouts(self, message: ProjectedKeepoutState, target: str) -> Tuple[KeepoutPolygon, ...]:
        source = message.header.frame_id or "map"
        # Keepouts are fixed in map.  Their publication stamp identifies the
        # accepted geometry revision, not a historical map->odom pose.  Use
        # the current transform so an old transient-local state still follows
        # the latest localization correction.
        transform = self._transform(target, source, Time())
        if transform is None:
            return ()
        return tuple(
            KeepoutPolygon(
                source,
                tuple((float(point.x), float(point.y)) for point in polygon.outer.points),
                tuple(tuple((float(point.x), float(point.y)) for point in hole.points) for hole in polygon.holes),
                transform,
            )
            for polygon in message.polygons
            if len(polygon.outer.points) >= 3
        )

    def _layers(self, values: Dict[str, bool]) -> NavSnapshotLayers:
        response = NavSnapshotLayers()
        for field, value in values.items():
            setattr(response, field, bool(value))
        return response

    def _failure(self, response: GetNavSnapshot.Response, error: str, frame_id: str = "") -> GetNavSnapshot.Response:
        response.ok = False
        response.error = error
        if isinstance(response, GetNavScene.Response):
            return response
        response.mime = ""
        response.width = response.height = 0
        response.frame_id = frame_id
        response.stamp = self.get_clock().now().to_msg()
        response.layers = NavSnapshotLayers()
        response.image_png = []
        return response

    def _on_scene(self, request: GetNavScene.Request, response: GetNavScene.Response) -> GetNavScene.Response:
        return self._on_snapshot(request, response)

    def _live_metadata(self, cache, selected):
        now = self.get_clock().now().nanoseconds
        ages = {}
        for key in ("local", "global", "scan", "plan", "footprint", "stop_zone",
                    "slow", "critical", "collision", "monitor", "nav_telemetry"):
            entry = selected.cached if key == "plan" and selected else cache.get(key)
            if entry is None:
                continue
            stamp = self._message_stamp(entry.message)
            ns = stamp.sec * 10**9 + stamp.nanosec
            if key in ("nav_telemetry", "monitor"):
                ages[key] = round(1000 * (time.monotonic() - entry.freshness_received_monotonic))
            elif 0 < ns <= now:
                ages[key] = (now - ns) // 10**6
        diagnostic = {}
        for key in ("nav_telemetry", "monitor"):
            entry = cache.get(key)
            if not entry or not self._stamp_age_ok(entry, False, use_last_received=True):
                continue
            msg = entry.message
            if key == "nav_telemetry":
                diagnostic.update(mode="manual" if msg.manual_enabled else
                                  (msg.active_action if msg.goal_active else "idle"),
                                  stop=msg.collision_stop_active, failure=msg.failure_code,
                                  command=round(msg.cmd_vel_linear_x, 2) if msg.cmd_vel_available
                                  and math.isfinite(msg.cmd_vel_linear_x) else None)
            else:
                diagnostic.update(monitor=int(msg.action_type), zone=msg.polygon_name)
        return dict(ages=ages, diagnostic=diagnostic, stamp_ms=now // 10**6,
                    retained=bool(selected and selected.retained))

    def _on_snapshot(self, _request, response):
        started = time.monotonic()
        cache, plan_retention = self._copy_cache()
        local_cached = cache.get("local")
        if local_cached is None:
            return self._failure(response, "MISSING_LOCAL_COSTMAP: no local costmap received")
        local = self._grid(local_cached.message)
        if local is None:
            return self._failure(response, "INVALID_LOCAL_COSTMAP: invalid grid metadata", local_cached.message.header.frame_id)
        if not self._stamp_age_ok(local_cached, True):
            return self._failure(response, "STALE_LOCAL_COSTMAP: local costmap exceeded age limit", local.frame_id)
        base = str(self._parameter["base_frame"])
        robot = self._transform(local.frame_id, base, local_cached.message.header.stamp)
        if robot is None:
            return self._failure(response, "MISSING_LOCAL_TF: base_footprint transform unavailable", local.frame_id)
        dynamic = lambda key: cache.get(key) if key in cache and self._stamp_age_ok(cache[key], False) else None
        global_cached, keepout_cached = dynamic("global"), cache.get("keepout")
        global_grid = self._grid(global_cached.message) if global_cached else None
        keepouts, global_keepouts = (), ()
        if keepout_cached is not None:
            keepouts = self._keepouts(keepout_cached.message, local.frame_id)
            if global_grid is not None:
                global_keepouts = self._keepouts(keepout_cached.message, global_grid.frame_id)
        footprint_cached, stop_cached = dynamic("footprint"), dynamic("stop_zone")
        scan_cached, collision_cached = dynamic("scan"), dynamic("collision")
        fresh_plan_cached = dynamic("plan")
        plan_selection = plan_retention.select(
            fresh_plan_cached,
            telemetry_fresh=(
                "nav_telemetry" in cache
                and self._stamp_age_ok(
                    cache["nav_telemetry"], False, use_last_received=True
                )
            ),
        )
        plan_cached = plan_selection.cached if plan_selection else None
        plan_uses_latest_transform = bool(plan_selection and plan_selection.retained)
        # Mission and chunk paths are retained route state, not sensor data.
        # They remain valid until route_executor explicitly publishes an empty
        # path, and map->local projection must use the latest localization.
        mission_cached = cache.get("mission_path")
        chunk_cached = cache.get("active_chunk_path")
        global_plan = self._path(
            plan_cached.message,
            global_grid.frame_id,
            (171, 238, 68),
            use_latest_transform=plan_uses_latest_transform,
        ) if plan_cached and global_grid else None
        global_mission = self._path(
            mission_cached.message, global_grid.frame_id, (255, 180, 0),
            use_latest_transform=True,
        ) if mission_cached and global_grid else None
        global_chunk = self._path(
            chunk_cached.message, global_grid.frame_id, (0, 165, 255),
            use_latest_transform=True, thickness=3,
        ) if chunk_cached and global_grid else None
        robot_global_transform = self._transform(global_grid.frame_id, base, local_cached.message.header.stamp) if global_grid else None
        polygons = self._collision(collision_cached.message, local.frame_id) if collision_cached else ()
        if isinstance(response, GetNavScene.Response):
            for key in ("slow", "critical"):
                zone = dynamic(key)
                if zone:
                    line = self._polyline(zone.message, (0, 165, 255), local.frame_id)
                    if line:
                        polygons += (line,)
        scene = SnapshotScene(
            local_costmap=local,
            center_xy=(robot.x, robot.y),
            extent_m=self._parameter["snapshot_extent_m"],
            size_px=self._parameter["snapshot_size_px"],
            global_inset_px=self._parameter["snapshot_global_inset_px"],
            vector_keepouts=keepouts,
            global_vector_keepouts=global_keepouts,
            global_costmap=global_grid,
            footprint=self._polyline(footprint_cached.message, (255, 240, 203), local.frame_id) if footprint_cached else None,
            stop_zone=self._polyline(stop_cached.message, (80, 143, 255), local.frame_id) if stop_cached else None,
            collision_polygons=polygons,
            scan=self._scan(scan_cached.message, local.frame_id) if scan_cached else None,
            mission_path=self._path(
                mission_cached.message, local.frame_id, (255, 180, 0),
                use_latest_transform=True,
            ) if mission_cached else None,
            plan=self._path(
                plan_cached.message,
                local.frame_id,
                (171, 238, 68),
                use_latest_transform=plan_uses_latest_transform,
            ) if plan_cached else None,
            active_chunk_path=self._path(
                chunk_cached.message, local.frame_id, (0, 165, 255),
                use_latest_transform=True, thickness=3,
            ) if chunk_cached else None,
            global_mission_path=global_mission,
            global_plan=global_plan,
            global_active_chunk_path=global_chunk,
            robot_global=(robot_global_transform.x, robot_global_transform.y) if robot_global_transform else None,
        )
        try:
            if isinstance(response, GetNavScene.Response):
                response.scene_json = encode_scene(
                    scene, robot, robot_global_transform, revision=_request.route_revision,
                    **self._live_metadata(cache, plan_selection))
                response.ok = True
                return response
            rendered = render(
                scene,
                png_compression=self._parameter["snapshot_png_compression"],
            )
        except RuntimeError as exc:
            return self._failure(response, str(exc), local.frame_id)
        except Exception as exc:  # diagnostics retain the public stable prefix
            self.get_logger().error(f"snapshot internal error: {exc}")
            return self._failure(response, f"INTERNAL_ERROR: {exc}", local.frame_id)
        response.ok = True
        response.error = ""
        response.mime = "image/png"
        response.width, response.height = rendered.width, rendered.height
        response.frame_id = rendered.frame_id
        response.stamp = self.get_clock().now().to_msg()
        response.layers = self._layers(rendered.layers)
        response.image_png = list(rendered.png)
        elapsed_ms = (time.monotonic() - started) * 1000.0
        if elapsed_ms > float(self._parameter["snapshot_timeout_ms"]):
            self.get_logger().warning(f"snapshot generation exceeded target: {elapsed_ms:.1f} ms")
        return response


def main() -> None:
    rclpy.init()
    node = NavSnapshotServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
