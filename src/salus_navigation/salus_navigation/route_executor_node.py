"""ROS adapter for the small, testable route-domain policies.

The node owns mission lifecycle only.  It never sends a velocity command or a
Nav2 action: every waypoint crosses nav_command_server.
"""
from __future__ import annotations

import json
import threading
import time
import uuid
from dataclasses import replace
from math import atan2, cos, degrees, hypot, isfinite, radians, sin

import rclpy
from .localization_recovery import guard_values, recovered
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathThroughPoses
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap

from .blocked_waypoint import (
    RETRY_RANGE_M, TRANSIT_RANGE_M, approach_retry,
    TransitVisit, WaypointOccupancy, blocked_guide_count, bypass_checkpoint, transit_failure,
    approach_point, eligible_checkpoint, held_approach, next_checkpoint_occurrence, passage_guides,
)
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from salus_interfaces.srv import CheckRouteGuides, EvaluatePathHealth
from .successor_probe import detours, preview_target, probe_request
from .path_health import costmap_view_from_message
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from robot_localization.srv import FromLL
from salus_interfaces.msg import NavEvent, NavTelemetry, PathHealth
from salus_interfaces.msg import PlannerTrace, WaypointArrival, WaypointBypassPermit
from salus_interfaces.srv import (
    BrakeNav, CancelNavGoal, CancelRouteMission, GetRouteMissionState,
    SetNavigationProfile, SetNavGoalLL, SetRouteMissionLL,
)

from .maneuver_guard import inspect_maneuver
from .route_anchor import AnchorSelection, select_anchor
from .route_checkpoint_tracker import (
    CheckpointOccurrence, IntermediateCheckpointTracker, PoseSample,
)
from .route_chunker import (
    build_chunk, forward_entry_preference, limit_chunk_to_horizon, next_start,
    passed_guide_count, preference_waypoints, resolve_dispatch_start, rolling_itinerary,
)
from .route_model import RouteChunk, RouteMission, RoutePhase, RouteWaypoint
from .route_preparation import (
    dispatch_yaws, entry_heading_candidates, prepare, use_curve_tangent_policy, validate_inputs,
)
from .restart_clearance import footprint_cells
from .route_progress import project
from .route_recovery import (
    BlockedRecoveryPolicy, RecoveryAction, RecoveryObservation, RecoveryState,
    candidate_rejected, checkpoint_within_tolerance, is_costmap_data_issue,
    pending_checkpoint_suffix, profile_change_allowed,
)
from .route_state_machine import resume_after_link_loss, transition
from .nav_command_server import diagnostic_level
from .planner_failure import operator_block_reason
from .route_actions import ActionExecution, ActionState, parse_actions


TERMINAL_NAV_RESULTS = frozenset(
    ("succeeded", "aborted", "cancelled", "goal rejected")
)


def terminal_nav_result_is_current(
    *,
    request_pending: bool,
    goal_active: bool,
    result_text: str,
    result_event_id: int,
    request_event_floor: int,
    last_result_event_id: int,
) -> bool:
    """Accept only terminal telemetry causally newer than this goal request."""
    if request_pending or goal_active or result_text not in TERMINAL_NAV_RESULTS:
        return False
    return int(result_event_id) > max(
        int(request_event_floor), int(last_result_event_id)
    )


TERMINAL_POSE_NOT_REACHED = "candidate_invalid:terminal_pose_not_reached"
TERMINAL_CHECKPOINT_RADIUS_M = 2.5
PATROL_TERMINAL_RECOVERY_RADIUS_M = 3.0


def chunk_goal_request(
    chunk,
    prepared,
    *,
    approach_xy=None,
    approach_heading_deg=None,
    preserve_first_route_yaw=False,
) -> SetNavGoalLL.Request:
    """Translate one finite route window without changing checkpoint semantics."""
    if chunk is None or not chunk.waypoints:
        raise ValueError("route chunk contains no waypoint")
    request = SetNavGoalLL.Request()
    request.lats = [float(point.lat) for point in chunk.waypoints]
    request.lons = [float(point.lon) for point in chunk.waypoints]
    request.map_xs = [float(point.map_x) for point in chunk.waypoints]
    request.map_ys = [float(point.map_y) for point in chunk.waypoints]
    # Automatic route tangents are the public default; explicit legacy mode
    # retains the finite-window approach and terminal adjustment.
    request.yaws_deg = dispatch_yaws(
        chunk.waypoints,
        approach_xy=approach_xy,
        approach_heading_deg=approach_heading_deg,
        curve_tangent=prepared.auto_yaw_policy == "route_tangent",
        preserve_first_route_yaw=preserve_first_route_yaw,
    )
    request.lat, request.lon, request.yaw_deg = (
        request.lats[0], request.lons[0], request.yaws_deg[0]
    )
    request.optional_prefix = (
        not chunk.waypoints[0].key and any(point.key for point in chunk.waypoints)
    )
    request.loop = False
    after_chunk = next_start(prepared, chunk)
    request.suppress_success_brake = (
        prepared.loop or after_chunk < len(prepared.waypoints)
    )
    return request


class RouteStartGuard:
    """Require positive authorization from a live active guard on both clocks."""

    def __init__(self):
        self.sample = None

    def update(self, stamp, received, values):
        self.sample = None
        if values.get("mode") == "active" and values.get("route_ready") == "True":
            self.sample = stamp, received

    def ready(self, now, steady):
        if self.sample is None:
            return False
        stamp, received = self.sample
        return stamp > 0 and 0 <= now - stamp <= .5 and 0 <= steady - received <= .5


class RouteExecutorNode(Node):
    """Keep a pending preparation separate from the active mission."""

    def __init__(self) -> None:
        super().__init__("route_executor")
        self.declare_parameter("waypoint_reached_tolerance_m", 1.2)
        self.declare_parameter("route_execution_mode", "adaptive_dense")
        self.declare_parameter("adaptive_dense_leg_max_m", 20.0)
        self.declare_parameter("adaptive_dense_horizon_m", 60.0)
        self.declare_parameter("nav_goal_horizon_m", 120.0)
        self.declare_parameter("route_progress_pose_max_age_s", 0.5)
        self.declare_parameter("require_fresh_route_start_pose", False)
        required = self.declare_parameter("require_gnss_route_ready", False).value
        self._route_start_guard = RouteStartGuard() if required else None
        self.declare_parameter("fromll_timeout_s", 2.0)
        self.declare_parameter("blocked_persistence_s", 1.5)
        self._checkpoint_wait = None
        # Match the marking range of the global obstacle layer in both profiles.
        self._checkpoint_refresh_range = float(
            self.declare_parameter("checkpoint_refresh_range_m", 15.0).value)
        self._guide_map = None
        self._waypoint_occupancy = WaypointOccupancy()
        self._approach_occupancy = WaypointOccupancy()
        self._lookahead_occupancy = WaypointOccupancy()
        self._lookahead_occupancy_key = None
        self._reported_lookahead_occupied_waypoint = None
        self._waypoint_bypass = None
        self._permit_timer = None
        self._reported_occupied_waypoint = None
        self._early_occupied_bypass = bool(
            self.declare_parameter("early_occupied_bypass", False).value)
        self._waypoint_occupancy_enabled = bool(
            self.declare_parameter("experimental_waypoint_occupancy_evidence", False).value)
        self.declare_parameter("blocked_retry_wait_s", 5.0)
        self._retry_goal_timeout_s = float(self.declare_parameter("retry_goal_request_timeout_s", 15.0).value)
        if not isfinite(self._retry_goal_timeout_s) or self._retry_goal_timeout_s <= 0.0:
            raise ValueError("retry_goal_request_timeout_s must be finite and positive")
        self.declare_parameter("blocked_retry_max_attempts", 3)
        self.declare_parameter("blocked_retry_reanchor_tolerance_m", 8.0)
        self.declare_parameter("route_segment_start_tolerance_m", 5.0)
        self.declare_parameter("costmap_clear_timeout_s", 3.0)
        self.declare_parameter("nav_cancel_timeout_s", 15.0)
        self.declare_parameter("profile_coordinator_discovery_timeout_s", 5.0)
        self.declare_parameter("profile_transaction_timeout_s", 24.0)
        self._lock = threading.RLock()
        self._remote_link_paused = False
        self._localization_paused = False
        self._localization_fault_active = False
        self._localization_cleared_ns = -1
        self._mission = RouteMission()
        self._preparation = None
        self._preparation_epoch = 0
        self._preparation_rejection = ""
        self._pose = None
        self._pose_heading_deg = None
        self._pose_sample = None
        self._pose_stopped = False
        self._chunk = None
        self._checkpoint_tracker = None
        self._checkpoint_tracker_key = None
        self._reached_occurrences = set()
        self._transit_visit = None
        self._target_offset = 0
        self._goal_epoch = 0
        self._goal_request_pending = False
        self._last_dispatch_start = None
        self._goal_result_event_floor = -1
        self._last_result_event_id = -1
        self._action: ActionExecution | None = None
        self._action_future = None
        self._active_profile = "urban"
        self._path_health = None
        self._successor_probe = None
        self._adopt_successor = False
        self._probed_occurrence = None
        if self.declare_parameter("experimental_successor_probe", False).value:
            self._successor_probe = self.create_client(EvaluatePathHealth, "/path_health/evaluate")
            self._adopt_successor = self.declare_parameter(
                "experimental_adopt_successor", False).value
        self._terminal_pose_wait = None
        self._terminal_pose_rejection = None
        self._candidate_rejection = ""
        self._path_inputs = None
        self._candidate_retry_at_ns = None
        self._candidate_goal_deadline_s = None
        self._candidate_goal_future = None
        self._collision_stop = False
        self._nav_failure_code = ""
        self._recovery = BlockedRecoveryPolicy(
            short_clearance_retry=self.declare_parameter("short_clearance_retry", False).value,
            persistence_s=float(self.get_parameter("blocked_persistence_s").value),
            retry_wait_s=float(self.get_parameter("blocked_retry_wait_s").value),
            max_attempts=int(self.get_parameter("blocked_retry_max_attempts").value),
        )
        self._recovery_clears = None
        self._recovery_checkpoint_reached = False
        self._event_id = 0
        self._nav_cancel_timeout_s = max(
            0.1, float(self.get_parameter("nav_cancel_timeout_s").value)
        )
        self._route_execution_mode = str(
            self.get_parameter("route_execution_mode").value
        )
        if self._route_execution_mode not in (
            "single_checkpoint", "legacy_pair", "adaptive_dense"
        ):
            raise ValueError(
                "route_execution_mode must be single_checkpoint, legacy_pair or adaptive_dense"
            )
        self._adaptive_dense_leg_max_m = float(
            self.get_parameter("adaptive_dense_leg_max_m").value
        )
        self._adaptive_dense_horizon_m = float(
            self.get_parameter("adaptive_dense_horizon_m").value
        )
        if self._adaptive_dense_leg_max_m <= 0.0:
            raise ValueError("adaptive_dense_leg_max_m must be positive")
        if self._adaptive_dense_horizon_m <= 0.0:
            raise ValueError("adaptive_dense_horizon_m must be positive")
        self._nav_goal_horizon_m = float(
            self.get_parameter("nav_goal_horizon_m").value
        )
        if not isfinite(self._nav_goal_horizon_m) or self._nav_goal_horizon_m <= 0.0:
            raise ValueError("nav_goal_horizon_m must be finite and positive")
        self._route_progress_pose_max_age_s = float(
            self.get_parameter("route_progress_pose_max_age_s").value
        )
        if not 0.0 < self._route_progress_pose_max_age_s <= 2.0:
            raise ValueError("route_progress_pose_max_age_s must be in (0, 2]")
        simulated = bool(self.get_parameter("use_sim_time").value)
        # The real core always installs WaypointGoalChecker. In integration_sim
        # the collision hold enables both that checker and waypoint evidence.
        self._require_retry_adoption = not simulated or self._waypoint_occupancy_enabled
        sim_rolling = self.declare_parameter("sim_rolling_horizon", False).value
        real_rolling = self.declare_parameter("real_rolling_horizon", False).value
        if real_rolling and not simulated and not self.get_parameter("require_fresh_route_start_pose").value:
            raise ValueError("real rolling horizon requires a fresh route start pose")
        self._rolling = (
            (sim_rolling if simulated else real_rolling)
            and self._nav_goal_horizon_m == 120.0
            and self._route_execution_mode == "adaptive_dense"
        )
        self._set_goal = self.create_client(
            SetNavGoalLL, "/nav_command_server/set_goal_ll"
        )
        self._rolling_client = (
            self.create_client(
                SetNavGoalLL, "/nav_command_server/sim_rolling_goal_ll" if simulated
                else "/nav_command_server/rolling_goal_ll")
            if self._rolling else None
        )
        self._nav_cancel_group = ReentrantCallbackGroup()
        self._cancel_goal = self.create_client(
            CancelNavGoal,
            "/nav_command_server/cancel_goal",
            callback_group=self._nav_cancel_group,
        )
        self._brake = self.create_client(BrakeNav, "/nav_command_server/brake")
        self._profile_group = ReentrantCallbackGroup()
        self._apply_profile = self.create_client(
            SetNavigationProfile, "/navigation_profile_coordinator/apply",
            callback_group=self._profile_group)
        self._clear_costmaps = (
            self.create_client(ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap"),
            self.create_client(
                ClearEntireCostmap,
                "/global_costmap/clear_entirely_global_costmap",
            ),
        )
        self._fromll = [
            self.create_client(FromLL, "/fromLL"),
            self.create_client(FromLL, "/navsat_transform/fromLL"),
        ]
        self._planner_trace = self.create_publisher(PlannerTrace, "/planner_server/trace", 10)
        self._arrival_dispatch_ns = None
        self._arrival_plan_ns = None
        self._arrival_measurement = None
        self.create_subscription(
            WaypointArrival, "/controller_server/waypoint_arrival", self._on_arrival_evidence, 10)
        self.create_subscription(Odometry, "/odometry/global", self._on_pose, 10)
        self.create_subscription(NavTelemetry, "/nav_command_server/telemetry", self._on_telemetry, 10)
        self.create_subscription(PathHealth, "/path_health", self._on_path_health, 10)
        self.create_subscription(PathHealth, "/path_health/inputs", self._on_path_inputs, 1)
        self.create_service(CheckRouteGuides, "/route_executor/check_guides",
                            self._check_remaining_guides)
        if self._waypoint_occupancy_enabled:
            self._bypass_hold = self.create_client(
                Trigger, "/nav_command_server/hold_for_waypoint_bypass")
            if self._early_occupied_bypass:
                self._early_hold = self.create_client(
                    Trigger, "/nav_command_server/hold_for_early_bypass")
                if self.declare_parameter("experimental_keep_validated_successor", False).value:
                    self.create_subscription(
                        PoseStamped, "/path_health/terminal_waypoint", self._on_bypass_terminal, 8)
                self._permit_pub = self.create_publisher(
                    WaypointBypassPermit, "/route_executor/bypass_permit", 1)
                self._permit_timer = self.create_timer(
                    .025, self._publish_bypass_permit,
                    clock=Clock(clock_type=ClockType.STEADY_TIME))
                self._permit_timer.cancel()
            self.create_subscription(NavEvent, "/nav_command_server/events",
                                     self._on_bypass_event, 10)
            self.create_subscription(Costmap, "/global_costmap/costmap_raw",
                                     self._on_waypoint_costmap, 10)
        self._events = self.create_publisher(NavEvent, "/nav_command_server/events", 10)
        route_path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, "/salus/remote_link_pause_due", self._on_remote_link_pause, route_path_qos,
        )
        self.create_subscription(
            Bool, "/localization/gnss_guard/pause_due", self._on_localization_pause, route_path_qos,
        )
        self.create_subscription(DiagnosticArray, "/localization/gnss_guard/status",
                                 self._on_guard_status, 1)
        self._mission_path = self.create_publisher(
            Path, "/route_executor/mission_path", route_path_qos
        )
        self._chunk_path = self.create_publisher(
            Path, "/route_executor/active_chunk_path", route_path_qos
        )
        self.create_service(
            Trigger, "/route_executor/resume_remote_link", self._resume_remote_link,
        )
        self.create_service(
            Trigger, "/route_executor/release_idle_remote_link", self._release_idle_remote_link,
        )
        self.create_service(
            Trigger, "/route_executor/release_localization_pause", self._release_localization_pause,
        )
        self.create_service(SetRouteMissionLL, "/route_executor/set_route_mission_ll", self._set)
        self.create_service(CancelRouteMission, "/route_executor/cancel_route_mission", self._cancel)
        self.create_service(GetRouteMissionState, "/route_executor/get_route_mission_state", self._state)
        self.create_service(SetNavigationProfile, "/route_executor/set_navigation_profile",
                            self._set_profile, callback_group=self._profile_group)
        self._preference_path = self.create_publisher(Path, "/route_executor/preference_path", 1)
        self._transit_hint = self.create_publisher(
            Path, "/route_executor/transit_hint",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.25, self._publish_preference_path)
        self._require_preference_ack = bool(
            self.declare_parameter("require_route_preference_ack", False).value)
        self._preference_ack = None
        self._preference_publication = None
        self._preference_dispatch = None
        if self._require_preference_ack:
            self.create_subscription(
                Path, "/route_executor/preference_applied", self._on_preference_applied, 1)
            self.create_timer(0.05, self._tick_preference_dispatch,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.1, self._tick_preparation)
        # Safety/recovery deadlines must advance even when /clock is paused.
        self.create_timer(0.2, self._tick_recovery,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.05, self._tick_action)
        self._preview_entry = bool(self.declare_parameter("preview_patrol_entry", False).value)
        self._entry_preview = None
        self._forward_entry_reference = None
        if self._preview_entry:
            self._entry_health = self._successor_probe or self.create_client(
                EvaluatePathHealth, "/path_health/evaluate")
            self._entry_planner = ActionClient(
                self, ComputePathThroughPoses, "/compute_path_through_poses")
            self.create_timer(0.1, self._tick_entry_preview,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))


    def _on_pose(self, message: Odometry) -> None:
        received_steady_s = self._steady_now()
        source_stamp_s = (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1.0e-9
        )
        position = message.pose.pose.position
        orientation = getattr(message.pose.pose, "orientation", None)
        quaternion = None if orientation is None else (
            orientation.x, orientation.y, orientation.z, orientation.w,
        )
        heading_deg = None
        if quaternion is not None and all(isfinite(value) for value in quaternion):
            x, y, z, w = quaternion
            norm = hypot(hypot(x, y), hypot(z, w))
            if norm > 1.0e-12:
                x, y, z, w = (value / norm for value in quaternion)
            else:
                x = y = z = w = 0.0
            if norm > 1.0e-12:
                heading_deg = degrees(atan2(
                    2.0 * (w * z + x * y),
                    1.0 - 2.0 * (y * y + z * z),
                ))
        sample = PoseSample(
            float(position.x), float(position.y),
            source_stamp_s, received_steady_s,
        )
        with self._lock:
            # Evaluate receipt freshness after waiting for the mission lock.
            # Reusing ``received_steady_s`` here would make the steady-clock
            # age identically zero and hide callback/lock backlog.
            now_steady_s = self._steady_now()
            now_ros_s = self.get_clock().now().nanoseconds * 1.0e-9
            self._pose = position
            self._pose_heading_deg = heading_deg
            self._pose_sample = sample
            twist = message.twist.twist if hasattr(message, "twist") else None
            self._pose_stopped = twist is not None and hypot(twist.linear.x, twist.linear.y) < .05
            visit = getattr(self, "_transit_visit", None)
            if (visit and self._mission.phase == RoutePhase.ACTIVE
                    and self._mission.mission_id == visit.key[0]):
                observed = visit.observe(sample, now_ros_s, now_steady_s)
                if observed:
                    self._record_checkpoint_reached(
                        observed.occurrence, "fresh_odometry_radius", distance_m=observed.distance_m)
                    # Fresh post-release odometry settled the original visit.
                    # Only an unobserved visit must wait for its successor.
                    self._transit_visit = None
            tracker = self._checkpoint_tracker
            # A fresh physical visit remains valid while SetNavGoalLL is
            # pending.  Waiting for its response can let the robot leave the
            # first soft checkpoint before it can ever be credited, causing a
            # blocked retry to resend that already traversed pose.
            if (
                self._mission.phase != RoutePhase.ACTIVE
                or tracker is None
            ):
                return
            evidence = tracker.observe(
                sample,
                now_ros_s=now_ros_s,
                now_steady_s=now_steady_s,
            )
            if evidence.accepted and evidence.occurrence is not None:
                self._record_checkpoint_reached(
                    evidence.occurrence,
                    "fresh_odometry_radius",
                    distance_m=evidence.distance_m,
                )

    def _on_guard_status(self, message):
        stamp = message.header.stamp
        values = guard_values(message)
        with self._lock:
            if self._route_start_guard is not None:
                self._route_start_guard.update(
                    stamp.sec + stamp.nanosec * 1e-9, self._steady_now(), values)
            if (self._localization_paused and not self._localization_fault_active
                    and self._mission.phase not in (RoutePhase.ACTIVE, RoutePhase.PREPARING)
                    and recovered(values, stamp.sec * 10**9 + stamp.nanosec,
                                  self._localization_cleared_ns, self.get_clock().now().nanoseconds)):
                self._clear_localization_hold_locked()

    def _clear_localization_hold_locked(self):
        self._localization_paused = False
        if self._preparation_rejection == "ROUTE_LOCALIZATION_PAUSED":
            self._preparation_rejection = ""

    def _route_start_ready(self):
        return self._route_start_guard.ready(
            self.get_clock().now().nanoseconds * 1e-9, self._steady_now())

    def _pose_sample_is_fresh(self) -> bool:
        """Require a finite position with current ROS and receipt times."""
        sample = self._pose_sample
        if sample is None:
            return False
        now_ros_s = self.get_clock().now().nanoseconds * 1.0e-9
        now_steady_s = self._steady_now()
        values = (
            sample.x, sample.y, sample.source_stamp_s,
            sample.received_steady_s, now_ros_s, now_steady_s,
        )
        if not all(isfinite(value) for value in values):
            return False
        ros_age_s = now_ros_s - sample.source_stamp_s
        steady_age_s = now_steady_s - sample.received_steady_s
        return bool(
            sample.source_stamp_s > 0.0
            and ros_age_s >= -0.1
            and steady_age_s >= 0.0
            and ros_age_s <= self._route_progress_pose_max_age_s
            and steady_age_s <= self._route_progress_pose_max_age_s
        )

    def _on_remote_link_pause(self, message: Bool) -> None:
        with self._lock:
            if not message.data or self._remote_link_paused:
                return
            self._remote_link_paused = True
            self._preparation_epoch += 1
            self._preparation = None
            self._preparation_rejection = "ROUTE_REMOTE_LINK_PAUSED"
            self._pause("ROUTE_REMOTE_LINK_PAUSED", cancel_goal=False)

    def _on_localization_pause(self, message: Bool) -> None:
        with self._lock:
            previous = self._localization_paused
            if self._localization_fault_active and not message.data:
                self._localization_cleared_ns = self.get_clock().now().nanoseconds
            self._localization_fault_active = bool(message.data)
            if message.data:
                self._localization_paused = True
            if message.data and not previous:
                self._preparation_epoch += 1
                self._preparation = None
                self._preparation_rejection = "ROUTE_LOCALIZATION_PAUSED"
                self._pause("ROUTE_LOCALIZATION_PAUSED", cancel_goal=False)

    def _release_localization_pause(self, _request, response):
        with self._lock:
            if self._localization_fault_active or self._mission.phase in (RoutePhase.ACTIVE, RoutePhase.PREPARING):
                response.message = "Localization fault or active mission"
                return response
            self._clear_localization_hold_locked()
            response.success = True
            response.message = "Localization hold released; no mission was resumed"
            return response

    def _release_idle_remote_link(self, _request, response):
        with self._lock:
            if self._mission.phase in (RoutePhase.ACTIVE, RoutePhase.PREPARING, RoutePhase.PAUSED):
                response.message = "Mission requires explicit link recovery"
                return response
            self._remote_link_paused = False
            if self._preparation_rejection == "ROUTE_REMOTE_LINK_PAUSED":
                self._preparation_rejection = ""
            response.success = True
            return response

    def _resume_remote_link(self, _request, response):
        with self._lock:
            self._remote_link_paused = False
            if not resume_after_link_loss(self._mission):
                response.message = "No route paused by the remote link"
                return response
            self._preparation_rejection = ""
            self._recovery.reset()
            self._recovery_clears = None
            self._checkpoint_tracker = None
            self._checkpoint_tracker_key = None
            self._dispatch()
            response.success = self._mission.phase != RoutePhase.PAUSED
            response.message = self._mission.pause_reason
            return response

    def _set(self, request, response):
        lats, lons, yaws = list(request.lats), list(request.lons), list(request.yaws_deg)
        actions, roles = list(request.waypoint_action_jsons), list(request.waypoint_roles)
        error = validate_inputs(lats, lons, yaws, actions, roles)
        try:
            use_curve_tangent_policy(request.auto_yaw_policy)
        except ValueError as exc:
            error = str(exc)
        response.input_waypoint_count = len(lats)
        if error:
            response.ok, response.error = False, error
            return response
        canonical_actions = [parse_actions(value, index)[1]
                             for index, value in enumerate(actions or [""] * len(lats))]
        role_values = roles or ["normal"] * len(lats)
        raw = tuple(
            RouteWaypoint(float(lat), float(lon), float(yaw), index, True,
                          canonical_actions[index],
                          role_values[index] or "normal",
                          yaw_explicit=isfinite(float(yaw)))
            for index, (lat, lon, yaw) in enumerate(zip(lats, lons, yaws))
        )
        with self._lock:
            if getattr(self, "_remote_link_paused", False):
                response.ok, response.error = False, "remote link pause is active"
                return response
            if getattr(self, "_localization_paused", False):
                response.ok, response.error = False, "localization pause is active"
                return response
            if getattr(self, "_route_start_guard", None) and not self._route_start_ready():
                response.ok, response.error = False, "localization_not_ready"
                return response
            self._preparation_epoch += 1
            self._preparation_rejection = ""
            response.preparation_id = self._preparation_epoch
            self._preparation = {
                "epoch": self._preparation_epoch, "raw": raw, "converted": [],
                "next": 0, "future": None, "request": request,
                "deadline": self._steady_now() + float(self.get_parameter("fromll_timeout_s").value),
            }
        # The old mission continues while conversion happens.  A later valid
        # preparation is the only thing allowed to replace it.
        response.ok, response.error = True, "preparing route conversion"
        response.expanded_waypoint_count = 0
        return response

    def _tick_preparation(self) -> None:
        with self._lock:
            job = self._preparation
            if job is None:
                return
            future = job["future"]
            if future is not None and future.done():
                try:
                    result = future.result()
                    if result is None:
                        raise RuntimeError("empty fromLL response")
                    point = result.map_point
                    raw = job["raw"][job["next"]]
                    job["converted"].append(RouteWaypoint(
                        **{**raw.__dict__, "map_x": point.x, "map_y": point.y}
                    ))
                    job["next"] += 1
                    job["future"] = None
                    job["deadline"] = self._steady_now() + float(self.get_parameter("fromll_timeout_s").value)
                except Exception as exc:
                    self.get_logger().warning(f"route preparation rejected: fromLL failed: {exc}")
                    self._reject_preparation(job, "coordinate_conversion_failed")
                    return
            elif future is not None and self._steady_now() > job["deadline"]:
                self.get_logger().warning("route preparation rejected: fromLL timed out")
                self._reject_preparation(job, "coordinate_conversion_timeout")
                return
            if job["future"] is not None:
                return
            if job["next"] == len(job["raw"]):
                self._activate_prepared(job)
                return
            client = next((item for item in self._fromll if item.service_is_ready()), None)
            if client is None:
                if self._steady_now() > job["deadline"]:
                    self.get_logger().warning("route preparation rejected: fromLL unavailable")
                    self._reject_preparation(job, "coordinate_conversion_unavailable")
                return
            point = job["raw"][job["next"]]
            request = FromLL.Request()
            request.ll_point.latitude, request.ll_point.longitude = point.lat, point.lon
            request.ll_point.altitude = 0.0
            job["future"] = client.call_async(request)

    def _reject_preparation(self, job, reason: str) -> None:
        self._preparation = None
        self._preparation_rejection = reason
        self._event(
            DiagnosticStatus.WARN, "ROUTE_PREPARATION_REJECTED",
            "route preparation failed",
            preparation_id=job["epoch"], reason=reason,
        )

    def _activate_prepared(self, job) -> None:
        if getattr(self, "_route_start_guard", None) and not self._route_start_ready():
            self._reject_preparation(job, "localization_not_ready")
            return
        if (self.get_parameter("require_fresh_route_start_pose").value
                and not self._pose_sample_is_fresh()):
            self._reject_preparation(job, "localization_pose_unavailable")
            return
        request = job["request"]
        prepared = prepare(
            job["converted"], loop=bool(request.loop), input_count=len(job["raw"]),
            spacing_m=float(request.leg_spacing_m), chunk_span_m=float(request.chunk_span_m),
            chunk_max_waypoints=int(request.chunk_max_waypoints),
            curve_tangent=use_curve_tangent_policy(request.auto_yaw_policy),
        )
        anchor = 0
        if prepared.loop:
            if self._pose is None:
                selection = AnchorSelection(None, "pose_unavailable")
            else:
                selection = select_anchor(
                    prepared, self._pose.x, self._pose.y,
                    float(self.get_parameter("waypoint_reached_tolerance_m").value),
                    segment_tolerance_m=float(
                        self.get_parameter("route_segment_start_tolerance_m").value
                    ),
                    heading_deg=self._pose_heading_deg,
                )
                if selection.accepted and not self._pose_sample_is_fresh():
                    selection = AnchorSelection(
                        None, "pose_stale", selection.candidates,
                    )
            if not selection.accepted:
                self._preparation = None
                self._preparation_rejection = selection.reason
                candidate_details = [
                    {
                        "segment_start_index": item.segment_start_index,
                        "segment_end_index": item.segment_end_index,
                        "segment_start_input_index": prepared.waypoints[
                            item.segment_start_index
                        ].input_index,
                        "segment_end_input_index": prepared.waypoints[
                            item.segment_end_index
                        ].input_index,
                        "anchor_index": item.anchor_index,
                        "distance_m": round(item.distance_m, 3),
                        "projection": round(item.projection, 4),
                        "heading_error_deg": (
                            None if item.heading_error_deg is None
                            else round(item.heading_error_deg, 2)
                        ),
                        "forward": item.is_forward,
                    }
                    for item in selection.candidates
                ]
                self.get_logger().warning(
                    f"loop route preparation rejected: anchor selection {selection.reason}"
                )
                self._event(
                    DiagnosticStatus.WARN, "ROUTE_ANCHOR_REJECTED",
                    "loop route not activated; no navigation goal was dispatched",
                    reason=selection.reason,
                    preparation_id=job["epoch"],
                    heading_deg=self._pose_heading_deg,
                    candidates=json.dumps(candidate_details, separators=(",", ":")),
                )
                return

            anchor = selection.anchor_index
            chosen = next(
                item for item in selection.candidates
                if item.anchor_index == anchor
            )
            candidate_details = [
                {
                    "segment_start_index": item.segment_start_index,
                    "segment_end_index": item.segment_end_index,
                    "segment_start_input_index": prepared.waypoints[
                        item.segment_start_index
                    ].input_index,
                    "segment_end_input_index": prepared.waypoints[
                        item.segment_end_index
                    ].input_index,
                    "anchor_index": item.anchor_index,
                    "distance_m": round(item.distance_m, 3),
                    "projection": round(item.projection, 4),
                    "heading_error_deg": (
                        None if item.heading_error_deg is None
                        else round(item.heading_error_deg, 2)
                    ),
                    "forward": item.is_forward,
                }
                for item in selection.candidates
            ]
            self._event(
                DiagnosticStatus.OK, "ROUTE_ANCHOR_SELECTED",
                "loop route entry selected from current pose and heading",
                reason=selection.reason,
                heading_deg=self._pose_heading_deg,
                segment_start_index=chosen.segment_start_index,
                segment_end_index=chosen.segment_end_index,
                segment_start_input_index=prepared.waypoints[
                    chosen.segment_start_index
                ].input_index,
                segment_end_input_index=prepared.waypoints[
                    chosen.segment_end_index
                ].input_index,
                anchor_index=anchor,
                anchor_input_index=prepared.waypoints[anchor].input_index,
                distance_m=round(chosen.distance_m, 3),
                projection=round(chosen.projection, 4),
                heading_error_deg=round(chosen.heading_error_deg, 2),
                candidates=json.dumps(candidate_details, separators=(",", ":")),
            )
        elif self._pose is not None:
            selection = select_anchor(
                prepared, self._pose.x, self._pose.y,
                float(self.get_parameter("waypoint_reached_tolerance_m").value),
                segment_tolerance_m=float(
                    self.get_parameter("route_segment_start_tolerance_m").value
                ),
            )
            anchor = selection.anchor_index
        prepared = type(prepared)(**{**prepared.__dict__, "anchor_input_index": anchor})
        mission = RouteMission(
            prepared=prepared, phase=RoutePhase.PREPARING,
            mission_id=str(uuid.uuid4()), target_index=anchor,
            parent_patrol_id=request.parent_patrol_id,
        )
        transition(mission, RoutePhase.ACTIVE)
        self._recovery.reset()
        self._recovery_clears = None
        self._checkpoint_tracker = None
        self._checkpoint_tracker_key = None
        self._reached_occurrences = set()
        self._transit_visit = None
        previous = self._mission
        if previous.standalone_loop and previous.phase in (RoutePhase.ACTIVE, RoutePhase.PAUSED):
            self._event(DiagnosticStatus.OK, "ROUTE_LOOP_REPLACED", "loop route replaced",
                        mission_id=previous.mission_id)
        RouteExecutorNode._revoke_bypass_permit(self)
        self._waypoint_bypass = None
        self._mission, self._preparation = mission, None
        self._event(
            DiagnosticStatus.OK, "ROUTE_PREPARATION_COMPLETED",
            "route prepared and activated", preparation_id=job["epoch"],
        )
        if mission.standalone_loop:
            self._event(DiagnosticStatus.OK, "ROUTE_LOOP_STARTED", "standalone loop route activated",
                        mission_id=mission.mission_id, phase="PATROL")
        self._dispatch()

    def _pending_waypoint_for_occupancy(self, *, require_leading=False):
        bypass = self._waypoint_bypass
        if (bypass is not None and bypass.get("early")
                and not bypass.get("reverted")
                and bypass.get("original_point") is not None):
            # Keep observing the checkpoint that justified the provisional
            # bypass while its successor is being validated under collision hold.
            return bypass["key"], bypass["original_point"]
        route = self._mission.prepared
        if route is None or not route.loop or self._chunk is None:
            return None
        pending_start = 0
        for offset, index, iteration in self._chunk.checkpoint_occurrences:
            key = (self._mission.mission_id, iteration, index)
            if key not in self._reached_occurrences:
                # A credited prefix is still in Nav2's active request. Transit
                # may look past that prefix, but not past a pending guide.
                if require_leading and offset != pending_start:
                    return None
                return key, self._chunk.waypoints[offset]
            pending_start = offset + 1
        return None

    def _on_waypoint_costmap(self, message):
        if message.header.frame_id != "map":
            return
        with self._lock:
            self._guide_map = (costmap_view_from_message(message), self._steady_now())
            pending = self._pending_waypoint_for_occupancy()
            if pending is not None:
                key, point = pending
                grid, now = self._guide_map
                source_age = self.get_clock().now().nanoseconds / 1e9 - grid.stamp_s
                if not 0 <= source_age < 1.0:
                    self._waypoint_occupancy = WaypointOccupancy()
                    self._approach_occupancy = WaypointOccupancy()
                    return
                self._waypoint_occupancy.observe(key, point, grid, received_at=now)
                # Before abort this is only a retry hint. The abort handler
                # discards it and requires new maps for any actual bypass.
                dispatched = self._arrival_dispatch_ns
                aborted = self._nav_failure_code == "NO_VALID_PATH"
                if (dispatched is not None and grid.stamp_s > dispatched * 1e-9
                        and self._pose_sample_is_fresh() and eligible_checkpoint(point)
                        and point.map_x is not None and point.map_y is not None
                        and ((aborted and grid.stamp_s > getattr(self, "_plan_aborted_at", 0.))
                             or (not aborted and self._early_occupied_bypass and self._pose_stopped))):
                    start = (self._pose_sample.x, self._pose_sample.y)
                    self._approach_occupancy.observe(
                        (key, dispatched), approach_point(point, start), grid, received_at=now)
                else:
                    self._approach_occupancy = WaypointOccupancy()
                if (key != self._reported_occupied_waypoint
                        and self._waypoint_occupancy.confirmed(key, now=now)):
                    self._reported_occupied_waypoint = key
                    self._event(
                        DiagnosticStatus.WARN, "ROUTE_CHECKPOINT_OCCUPIED",
                        "lethal occupancy intersects the pending checkpoint footprint",
                        mission_id=key[0], loop_iteration=key[1], input_index=key[2],
                        reason_code="WAYPOINT_OCCUPIED",
                    )
                self._observe_lookahead_checkpoint(key)
                # Avoid another BT planning cycle while the 5 Hz recovery
                # timer sleeps. Reuse all recovery gates under the same RLock.
                if (getattr(self, "_early_occupied_bypass", False)
                        and self._waypoint_bypass is None
                        and self._waypoint_occupancy.confirmed(key, now=now)):
                    self._tick_recovery()
            else:
                self._lookahead_occupancy = WaypointOccupancy()
                self._lookahead_occupancy_key = None
                self._reported_lookahead_occupied_waypoint = None

    def _observe_lookahead_checkpoint(self, active_key):
        """Record occupancy of the next real loop checkpoint without acting on it."""
        if (not self._waypoint_occupancy_enabled or self._mission.prepared is None
                or self._chunk is None or self._pose is None):
            return
        occurrence = next((item for item in self._chunk.checkpoint_occurrences
                           if item[1] == active_key[2] and item[2] == active_key[1]), None)
        if occurrence is None:
            return
        lookahead = next_checkpoint_occurrence(
            self._mission.prepared, self._chunk, occurrence, self._mission.mission_id,
        )
        if lookahead is None:
            return
        key, point, successor_occurrence = lookahead
        if key == active_key:
            return
        if key != self._lookahead_occupancy_key:
            self._lookahead_occupancy = WaypointOccupancy()
            self._lookahead_occupancy_key = key
            self._reported_lookahead_occupied_waypoint = None
        grid, now = self._guide_map
        self._lookahead_occupancy.observe(key, point, grid, received_at=now)
        if (key == self._reported_lookahead_occupied_waypoint
                or not self._lookahead_occupancy.confirmed(key, now=now)):
            return
        self._reported_lookahead_occupied_waypoint = key
        lookahead_chunk = RouteChunk(
            (point,), successor_occurrence[0], successor_occurrence[0],
            successor_occurrence[2], (successor_occurrence[2],),
        )
        candidate = bypass_checkpoint(
            self._mission.prepared, lookahead_chunk,
            (0, point.input_index, successor_occurrence[2]),
            robot_xy=(self._pose.x, self._pose.y),
            horizon_m=self._nav_goal_horizon_m,
        )
        self._event(
            DiagnosticStatus.WARN, "ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED",
            "future checkpoint occupancy confirmed for observation only",
            mission_id=key[0], loop_iteration=key[1], input_index=key[2],
            active_input_index=active_key[2],
            candidate_successor_index=(
                None if candidate is None else candidate.waypoints[0].input_index
            ),
            reason_code="LOOKAHEAD_OCCUPIED",
        )

    def _on_path_health(self, message: PathHealth) -> None:
        self._path_health = message
        if candidate_rejected(message.reason):
            self._candidate_rejection = message.reason
        elif message.state == PathHealth.KEEP_PATH:
            self._candidate_rejection = ""

        if (message.reason == "far_obstacle_persistent" and message.state == PathHealth.REPLAN
                and getattr(self, "_successor_probe", None) is not None):
            self._preview_persistent_obstacle(message)

    def _preview_persistent_obstacle(self, message):
        # PROBE does not preempt the planner or change the active path.
        with self._lock:
            now = self._steady_now()
            stamp = self.get_clock().now()
            health_ns = message.stamp.sec * 10**9 + message.stamp.nanosec
            if (self._mission.phase != RoutePhase.ACTIVE or not self._mission.parent_patrol_id
                    or self._waypoint_bypass or self._action or self._transit_visit
                    or self._goal_request_pending or self._collision_stop
                    or self._arrival_dispatch_ns is None or health_ns <= self._arrival_dispatch_ns
                    or not 0 <= stamp.nanoseconds - health_ns < 10**9
                    or not self._pose_sample_is_fresh() or self._pose_heading_deg is None
                    or self._retry_data_block(now) or not self._successor_probe.service_is_ready()):
                return
            pending = self._pending_waypoint_for_occupancy()
            if not pending or pending[0] == self._probed_occurrence:
                return
            key, point = pending
            start = (self._pose_sample.x, self._pose_sample.y)
            goal = preview_target(self._mission.prepared, self._chunk, key, start,
                                  self._nav_goal_horizon_m)
            if goal is None:
                return
            distance = hypot(start[0]-point.map_x, start[1]-point.map_y)
            if distance > 18.:
                return
            epoch = self._goal_epoch
            heading = radians(self._pose_heading_deg)
            self._probed_occurrence = key
        label = (f"SUCCESSOR_PROBE at={stamp.nanoseconds/1e9:.3f} index={key[2]} "
                 f"next={goal.input_index} distance={distance:.2f} yaw={goal.yaw_deg:.2f}")
        self.get_logger().info(label + " started")
        candidates = list(detours(start, heading, point, goal))
        if not candidates:
            self.get_logger().info(label + " no_geometric_candidate")
        # Submit the gentler turn first. Only the first eligible reply can
        # change this epoch. The other reply becomes stale on cancellation.
        for side, radius, points in sorted(candidates, key=lambda item: -item[1]):
            request = probe_request(points, goal, stamp.to_msg())
            tag = f"{label} side={side} radius={radius:.2f}"
            future = self._successor_probe.call_async(request)
            future.add_done_callback(
                lambda done, tag=tag, points=points, side=side: self._report_successor_probe(
                    done, tag, epoch, key, now, goal, points, heading, side))

    def _report_successor_probe(self, future, tag, epoch, key, started, goal, points, heading, side):
        # A probe is never authority to move. Nav2 must plan under a new hold.
        try:
            health = future.result().health
        except Exception as exc:
            self.get_logger().warn(f"{tag} error={type(exc).__name__}")
            return
        with self._lock:
            elapsed = self._steady_now() - started
            pending = self._pending_waypoint_for_occupancy()
            current = (epoch == self._goal_epoch and self._mission.phase == RoutePhase.ACTIVE
                       and pending is not None and pending[0] == key
                       and self._path_health is not None
                       and self._path_health.reason == "far_obstacle_persistent"
                       and self._pose_sample_is_fresh() and 0 <= elapsed < 1.)
            if current and getattr(self, "_adopt_successor", False):
                self._adopt_probed_successor(key, goal, health, points, heading, side)
        self.get_logger().info(
            f"{tag} current={current} elapsed={elapsed:.3f} state={health.state} "
            f"reason={health.reason} checked={health.checked_samples} max_cost={health.max_cost}")

    def _adopt_probed_successor(self, key, goal, health, points, heading, side):
        """Under the mission lock, request a guarded replan along the verified reference."""
        now = self._steady_now()
        ros = self.get_clock().now().nanoseconds * 1e-9
        stamp = health.stamp.sec + health.stamp.nanosec * 1e-9
        active = self._path_health
        active_stamp = active.stamp.sec + active.stamp.nanosec * 1e-9
        if (not self._early_occupied_bypass or not self._require_preference_ack
                or getattr(self, "_localization_paused", False)
                or not self._mission.parent_patrol_id or self._mission.mission_id != key[0]
                or self._goal_request_pending or self._waypoint_bypass or self._collision_stop
                or self._transit_visit or self._retry_data_block(now) or not self._guide_map
                or active.state != PathHealth.REPLAN or not 0 <= ros-active_stamp < 1.
                or health.state != PathHealth.KEEP_PATH or health.reason != "path_healthy"
                or health.checked_samples <= 0 or not 0 <= ros-stamp < .5
                or not 0 <= health.costmap_age_s < 1. - (ros-stamp)):
            return
        grid, received = self._guide_map
        start = (self._pose_sample.x, self._pose_sample.y)
        if (not 0 <= ros-grid.stamp_s < 1. or not 0 <= now-received < 1.
                or self._pose_heading_deg is None
                or not abs((self._pose_heading_deg-degrees(heading)+180) % 360-180) <= 5.
                or not hypot(start[0]-points[0][0], start[1]-points[0][1]) <= .5
                or preview_target(self._mission.prepared, self._chunk, key, start,
                                  self._nav_goal_horizon_m) is not goal):
            return
        pending = self._pending_waypoint_for_occupancy()
        if not pending or pending[0] != key:
            return
        # A distant blockage elsewhere on the route cannot justify skipping
        # a visit. Require a lethal cell on the last metre of its approach.
        approach = approach_point(pending[1], start)
        cells = footprint_cells(grid, approach.map_x, approach.map_y, radians(approach.yaw_deg), .35)
        if not cells or 255 in cells or 254 not in cells:
            return
        if self._begin_waypoint_bypass(
                active.reason, transit="PERSISTENT_APPROACH_BLOCKED", reference=tuple(points)):
            self.get_logger().info(
                f"SUCCESSOR_ADOPTION side={side} next={goal.input_index} points={len(points)}")

    def _on_path_inputs(self, message: PathHealth) -> None:
        self._path_inputs = (message.reason, self._steady_now())

    def _path_inputs_reason(self, now: float) -> str:
        inputs = self._path_inputs
        if inputs is None or now - inputs[1] > 1.0:
            return "PATH_INPUTS_UNAVAILABLE"
        return inputs[0]

    def _retry_data_block(self, now: float) -> str:
        return {
            "inputs_fresh": "",
            "tf_unavailable": "TF_STALE",
            "PATH_INPUTS_UNAVAILABLE": "PATH_INPUTS_UNAVAILABLE",
        }.get(self._path_inputs_reason(now), "COSTMAP_STALE")

    def _retry_path_validated(self, now: float) -> bool:
        health = self._path_health
        if health is None or health.state != PathHealth.KEEP_PATH or health.checked_samples <= 0:
            return False
        stamp = health.stamp.sec * 1_000_000_000 + health.stamp.nanosec
        if self._require_retry_adoption:
            # A costmap clear can make the previous path look healthy again.
            plan = self._arrival_plan_ns
            dispatch = self._arrival_dispatch_ns
            if (plan is None or dispatch is None
                    or not self._candidate_retry_at_ns <= dispatch < plan <= stamp):
                return False
        return stamp > self._candidate_retry_at_ns and self._path_inputs_reason(now) == "inputs_fresh"

    def _on_arrival_evidence(self, message: WaypointArrival) -> None:
        if message.header.frame_id != "map":
            return
        plan_ns = message.plan_stamp.sec * 1_000_000_000 + message.plan_stamp.nanosec
        with self._lock:
            if self._arrival_dispatch_ns is None or plan_ns < self._arrival_dispatch_ns:
                return
            if message.kind == WaypointArrival.PLAN_ADOPTED:
                if self._arrival_plan_ns is None or plan_ns >= self._arrival_plan_ns:
                    self._arrival_plan_ns = plan_ns
                    self._arrival_measurement = None
            elif message.kind == WaypointArrival.ARRIVAL_CONFIRMED and plan_ns == self._arrival_plan_ns:
                self._arrival_measurement = message

    def _shared_arrival_pose(self):
        evidence, self._arrival_measurement = self._arrival_measurement, None
        if evidence is None or self._collision_stop or self._chunk is None:
            return None
        stamp = evidence.header.stamp
        age_ns = self.get_clock().now().nanoseconds - (stamp.sec * 1_000_000_000 + stamp.nanosec)
        terminal = self._chunk.waypoints[-1]
        goal_x, goal_y = evidence.waypoint.x, evidence.waypoint.y
        robot_x, robot_y = evidence.position.x, evidence.position.y
        if not (
            0 <= age_ns <= 500_000_000
            and hypot(goal_x - terminal.map_x, goal_y - terminal.map_y) <= 0.001
            and hypot(robot_x - terminal.map_x, robot_y - terminal.map_y)
            <= TERMINAL_CHECKPOINT_RADIUS_M
        ):
            return None
        self._event(
            DiagnosticStatus.OK, "ROUTE_SHARED_ARRIVAL_CONFIRMED", "controller pose confirmed terminal",
            mission_id=self._mission.mission_id, chunk_id=self._mission.chunk_id,
            plan_stamp_ns=self._arrival_plan_ns, input_index=terminal.input_index,
            distance_m=round(hypot(robot_x - terminal.map_x, robot_y - terminal.map_y), 4),
        )
        return robot_x, robot_y

    def _on_telemetry(self, message: NavTelemetry) -> None:
        with self._lock:
            if self._mission.phase != RoutePhase.ACTIVE:
                return
            if message.manual_enabled:
                self._pause("manual takeover")
                return
            self._collision_stop = bool(message.collision_stop_active)
            if self._collision_stop and self._action is not None:
                self._pause("collision stop during waypoint action")
                return
            if message.goal_active:
                self._nav_failure_code = ""
            if self._chunk is not None and self._pose is not None:
                self._mission.progress = project(self._chunk, self._pose.x, self._pose.y)
            if not terminal_nav_result_is_current(
                request_pending=self._goal_request_pending,
                goal_active=bool(message.goal_active),
                result_text=str(message.nav_result_text),
                result_event_id=int(message.nav_result_event_id),
                request_event_floor=self._goal_result_event_floor,
                last_result_event_id=self._last_result_event_id,
            ):
                return
            self._last_result_event_id = int(message.nav_result_event_id)
            bypass = getattr(self, "_waypoint_bypass", None)
            if bypass is not None:
                if bypass["stage"] == "validating":
                    self._fail_waypoint_bypass("WAYPOINT_BYPASS_GOAL_TERMINAL")
                return
            if (message.nav_result_text == "succeeded"
                    and self._path_health is not None
                    and self._path_health.reason.startswith("maneuver:")):
                return  # A terminal controller result cannot escape admission.
            result = str(message.nav_result_text)
            shared_pose = self._shared_arrival_pose() if result == "succeeded" else None
            if shared_pose is not None:
                self._apply_terminal_result(result, shared_pose=shared_pose)
                return
            if result == "succeeded" and not self._pose_sample_is_fresh():
                self._terminal_pose_wait = (self._goal_epoch, self._steady_now() + 2.0)
                return
            self._apply_terminal_result(result, str(message.failure_code or ""))

    def _apply_terminal_result(self, result: str, failure_code: str = "", *, shared_pose=None) -> None:
        if result == "succeeded":
            terminal = self._chunk.waypoints[-1]
            robot_x, robot_y = shared_pose if shared_pose is not None else (self._pose.x, self._pose.y)
            if not checkpoint_within_tolerance(
                checkpoint_x=terminal.map_x, checkpoint_y=terminal.map_y,
                robot_x=robot_x, robot_y=robot_y, tolerance_m=TERMINAL_CHECKPOINT_RADIUS_M,
            ):
                reason = TERMINAL_POSE_NOT_REACHED
                sample = self._pose_sample
                self._terminal_pose_rejection = (
                    None if sample is None else (self._chunk, sample.source_stamp_s)
                )
                self.get_logger().warning(
                    f"Route target ({terminal.map_x:.2f}, {terminal.map_y:.2f}) "
                    "was not reached despite Nav2 success"
                )
                self._candidate_rejection = reason
                if self._candidate_retry_at_ns is not None:
                    self._finish_recovery(False, reason)
                else:
                    self._nav_failure_code = "NAV_ABORTED"
                return
        if self._candidate_retry_at_ns is not None:
            if (self._path_health is not None
                    and self._path_health.reason.startswith("maneuver:")):
                return  # The maneuver deadline remains authoritative.
            now = self._steady_now()
            if (result == "succeeded"
                    and self._retry_path_validated(now)):
                self._finish_recovery(True)
            else:
                data_block = self._retry_data_block(now)
                if data_block and not self._candidate_rejection:
                    self._candidate_retry_at_ns = None
                    decision = self._recovery.defer_retry_for_data(now_s=now, reason=data_block)
                    self._log_recovery_data_wait(decision)
                else:
                    if (result == "aborted" and not data_block
                            and getattr(self, "_early_occupied_bypass", False)
                            and self._try_transit_bypass(now, self._candidate_rejection or failure_code)):
                        self._candidate_retry_at_ns = None
                        self._candidate_goal_deadline_s = None
                        return
                    reason = self._candidate_rejection or self._recovery.snapshot(now).reason
                    self._finish_recovery(False, reason)
                return
        if result == "succeeded":
            self._recovery.reset()
            self._recovery_checkpoint_reached = False
            # Coordinators (patrol/HOME) consume this typed-by-convention
            # event instead of inferring a checkpoint from a later state
            # poll.  Publish it before actions or dispatching the next
            # goal so the reached original index is never ambiguous.
            self._complete_current_chunk("nav2_succeeded")
        elif result == "goal rejected":
            self._pause("NAV_GOAL_REJECTED: Nav2 route chunk rejected")
        else:
            if (result == "cancelled"
                    and self._recovery.state != RecoveryState.CLEAR):
                return
            failure = str(failure_code or "")
            if result == "aborted":
                self._nav_failure_code = failure or "NAV_ABORTED"
                if failure == "NO_VALID_PATH":
                    self._plan_aborted_at = self.get_clock().now().nanoseconds * 1e-9
                    self._approach_occupancy = WaypointOccupancy()
                return
            self._pause(f"navigation {result}")

    def _forward_bypass_allowed(self, key):
        if not self._pose_sample_is_fresh() or self._chunk is None:
            return False
        occurrence = next((item for item in self._chunk.checkpoint_occurrences
                           if item[1:] == (key[2], key[1])), None)
        if occurrence is None:
            return False
        offset = occurrence[0]
        if offset + 1 >= len(self._chunk.waypoints):
            return False
        point = self._chunk.waypoints[offset]
        next_point = self._chunk.waypoints[offset + 1]
        if point.yaw_explicit:
            return False
        dx = next_point.map_x - point.map_x
        dy = next_point.map_y - point.map_y
        length = hypot(dx, dy)
        if length <= 1.0:
            return False
        x = self._pose_sample.x - point.map_x
        y = self._pose_sample.y - point.map_y
        along = (x * dx + y * dy) / length
        lateral = abs(x * dy - y * dx) / length
        # Restrict the alternate plan to the current leg and leave its acceptance
        # to the existing held bypass, costmap and maneuver admission checks.
        return -8.0 <= along < length - 1.0 and lateral <= 2.5

    def _try_transit_bypass(self, now, reason, *, blocked_approach=False):
        retry = self._recovery.snapshot(now)
        cause = ("PERSISTENT_APPROACH_BLOCKED" if blocked_approach
                 else transit_failure(reason, retry.reason, retry.attempt))
        if (not cause or self._collision_stop or self._waypoint_bypass is not None
                or getattr(self, "_transit_visit", None) is not None
                or self._mission.phase != RoutePhase.ACTIVE or not self._mission.parent_patrol_id
                or self._path_health is None or not self._pose_sample_is_fresh()
                or self._pose_heading_deg is None):
            return False
        health = self._path_health
        if blocked_approach and (reason != "NO_VALID_PATH" or self._nav_failure_code != reason):
            return False
        if reason == "NO_VALID_PATH":
            # An aborted action can leave the last active-path diagnosis in
            # place. Only new lethal evidence on this approach can use it.
            if (health.reason not in ("new_goal_pending_path", "path_empty", "no_path")
                    and not (blocked_approach and health.reason in (
                        "far_obstacle_persistent", "clearance_degraded"))):
                return False
        elif health.reason != reason:
            return False
        stamp = health.stamp.sec * 1_000_000_000 + health.stamp.nanosec
        dispatched = self._candidate_retry_at_ns or self._arrival_dispatch_ns
        if dispatched is None or stamp <= dispatched:
            return False
        pending = self._pending_waypoint_for_occupancy(require_leading=True)
        if pending is None:
            return False
        key, point = pending
        if (not eligible_checkpoint(point)
                or point.map_x is None or point.map_y is None
                or self._waypoint_occupancy.confirmed(key, now=now)
                or not 0.0 < hypot(self._pose_sample.x - point.map_x,
                                   self._pose_sample.y - point.map_y) <= TRANSIT_RANGE_M):
            return False
        if blocked_approach and not self._approach_occupancy.ready_for_preview(
                (key, dispatched), now=now):
            return False
        return self._begin_waypoint_bypass(reason, transit=cause)

    def _begin_waypoint_bypass(self, reason, *, transit=None, reference=None):
        if (getattr(self, "_transit_visit", None) is not None
                or not self._waypoint_occupancy_enabled or self._pose is None
                or not self._pose_sample_is_fresh() or self._action is not None
                or self._goal_request_pending or self._recovery_clears is not None):
            return False
        pending = self._pending_waypoint_for_occupancy()
        now = self._steady_now()
        if pending is None:
            return False
        key, _ = pending
        early = self._early_occupied_bypass
        occupied = self._waypoint_occupancy.confirmed(key, now=now)
        if early and occupied and not self._waypoint_occupancy.ready_for_preview(key, now=now):
            return False
        if not early and self._nav_failure_code != "NO_VALID_PATH" and reason not in (
                "path_collision", "clearance_degraded",
                "candidate_invalid:path_collision", "candidate_invalid:clearance_degraded",
                "maneuver:NEEDS_OPERATOR:PLANNER_LOOP",
                "maneuver:NEEDS_OPERATOR:PLANNER_U_TURN"):
            return False
        # A guarded patrol must never fall back to the unguarded forward
        # rejoin if its transit eligibility or freshness check failed.
        forward = not early and reason in (
            "maneuver:NEEDS_OPERATOR:PLANNER_LOOP",
            "maneuver:NEEDS_OPERATOR:PLANNER_U_TURN",
        )
        if forward:
            if not self._forward_bypass_allowed(key):
                return False
        elif not occupied and not transit:
            return False
        occurrence = next(
            item for item in self._chunk.checkpoint_occurrences if item[1:] == (key[2], key[1]))
        replacement = bypass_checkpoint(
            self._mission.prepared, self._chunk, occurrence,
            robot_xy=(self._pose.x, self._pose.y), horizon_m=self._nav_goal_horizon_m,
            retain_suffix=early and occupied and not transit)
        hold = self._early_hold if early and not forward else self._bypass_hold
        if replacement is None or not hold.service_is_ready():
            return False
        occupancy_map = getattr(self, "_guide_map", None)
        costmap_age_s = None
        if occupancy_map is not None:
            grid, _received_at = occupancy_map
            costmap_age_s = (
                self.get_clock().now().nanoseconds / 1e9 - grid.stamp_s
            )
        early = early and not forward
        if early and (self._retry_data_block(now) or costmap_age_s is None
                      or not 0 <= costmap_age_s < 1.0):
            return False
        successor_yaw_deg = replacement.waypoints[0].yaw_deg
        self._goal_epoch += 1
        self._goal_request_pending = False
        self._waypoint_bypass = {
            "key": key, "replacement": replacement, "stage": "cancel", "forward": forward,
            "early": early, "transit": transit,
            "original_point": pending[1], "reference": reference,
            "passage": occupied or transit in (
                "PERSISTENT_APPROACH_BLOCKED", "WAYPOINT_INSUFFICIENT_CLEARANCE", "PLANNER_LOOP"),
            "original": (self._chunk, self._mission.target_index, self._mission.loop_iteration),
            "started_at": now, "costmap_age_s": costmap_age_s,
            "original_successor_yaw_deg": successor_yaw_deg,
            "future": self._cancel_goal.call_async(CancelNavGoal.Request()),
            "deadline": now + float(self.get_parameter("nav_cancel_timeout_s").value),
        }
        # Arm before the hold handshake. The callback still requires a hold ID.
        if early:
            self._permit_timer.reset()
        self._event(
            DiagnosticStatus.WARN, "WAYPOINT_BYPASS_PREVIEW_STARTED",
            "checking a route to the next checkpoint",
            mission_id=key[0], loop_iteration=key[1], input_index=key[2],
            next_input_index=replacement.waypoints[0].input_index,
            original_yaw_deg=successor_yaw_deg,
            selected_yaw_deg=successor_yaw_deg,
            costmap_age_s=costmap_age_s,
            reason_code="WAYPOINT_OCCUPIED" if occupied else reason,
        )
        return True

    def _fail_waypoint_bypass(self, reason):
        job = self._waypoint_bypass
        RouteExecutorNode._revoke_bypass_permit(self)
        self._waypoint_bypass = None
        self._chunk, self._mission.target_index, self._mission.loop_iteration = job["original"]
        self._target_offset = len(self._chunk.waypoints) - 1
        self._prepare_checkpoint_tracker()
        self._publish_paths()
        self._pause("ROUTE_WAYPOINT_BYPASS_FAILED")
        self._event(DiagnosticStatus.ERROR, "ROUTE_BLOCKED_NEEDS_OPERATOR",
                    "waypoint bypass requires operator intervention", reason=reason)
        self._event(
            DiagnosticStatus.WARN, "WAYPOINT_BYPASS_PREVIEW_REJECTED",
            "bypass transition failed validation or navigation handoff",
            mission_id=job["key"][0], loop_iteration=job["key"][1],
            input_index=job["key"][2], reason_code=reason,
            transition_duration_s=max(0.0, self._steady_now() - job["started_at"]),
            costmap_age_s=job.get("costmap_age_s"),
        )

    def _on_bypass_terminal(self, message):
        """Correlate candidate admission with the controller's adopted plan."""
        if message.header.frame_id != "map":
            return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        with self._lock:
            job = self._waypoint_bypass
            if (not job or job.get("dispatch_epoch") != self._goal_epoch
                    or job["stage"] != "validating" or job.get("reverted")
                    or self._arrival_dispatch_ns is None or stamp <= self._arrival_dispatch_ns):
                return
            point = message.pose.position
            job["admitted_terminal"] = (stamp, point.x, point.y)

    def _can_keep_successor(self, job, ros_ns):
        terminal = job.get("admitted_terminal")
        if (not terminal or job.get("dispatch_epoch") != self._goal_epoch
                or not self._mission.parent_patrol_id or not eligible_checkpoint(job["original_point"])
                or self._chunk is not job["replacement"] or self._goal_request_pending
                or self._preference_dispatch is not None or self._arrival_dispatch_ns is None):
            return False
        plan, x, y = terminal
        goal = self._chunk.waypoints[-1]
        health = self._path_health
        if (not job["dispatched_ns"] <= self._arrival_dispatch_ns < plan
                or plan != self._arrival_plan_ns
                or not hypot(x - goal.map_x, y - goal.map_y) <= .001
                or health is None or health.state != PathHealth.KEEP_PATH
                or health.reason != "path_healthy" or health.checked_samples <= 0):
            return False
        stamp = health.stamp.sec * 1_000_000_000 + health.stamp.nanosec
        return plan <= stamp and 0 <= ros_ns - stamp < 500_000_000

    def _bypass_release_block(self, job, now, ros_ns):
        if (self._mission.phase != RoutePhase.ACTIVE or self._mission.mission_id != job["key"][0]
                or job["stage"] != "validating" or now >= job["deadline"]
                or self._chunk is not (job["original"][0] if job.get("reverted")
                                       else job["replacement"])):
            return "target_changed"
        if not self._pose_sample_is_fresh() or self._pose_heading_deg is None:
            return "stale_pose"
        if self._goal_request_pending or self._preference_dispatch is not None:
            return "dispatch_pending"
        if self._retry_data_block(now) or self._guide_map is None:
            return "stale_path_inputs"
        grid, received = self._guide_map
        if not (0 <= ros_ns / 1e9 - grid.stamp_s < 1. and 0 <= now - received < 1.):
            return "stale_map"
        if job.get("transit"):
            return ""
        if job.get("reverted"):
            return "" if self._waypoint_occupancy.cleared(job["key"], now=now) else "not_clear"
        if self._waypoint_occupancy.confirmed(job["key"], now=now):
            return ""
        if (self._can_keep_successor(job, ros_ns)
                and self._waypoint_occupancy.cleared(job["key"], now=now)):
            return ""
        return "unconfirmed"

    def _stop_permit_timer(self):
        timer = getattr(self, "_permit_timer", None)
        if timer is not None and not timer.is_canceled():
            timer.cancel()

    def _revoke_bypass_permit(self):
        RouteExecutorNode._stop_permit_timer(self)
        job = getattr(self, "_waypoint_bypass", None)
        if job and job.get("early") and job.get("hold_id"):
            stamp = self.get_clock().now().to_msg()
            self._permit_pub.publish(WaypointBypassPermit(
                hold_id=job["hold_id"], stamp=stamp, valid_until=stamp, reason="revoked"))

    def _publish_bypass_permit(self):
        with self._lock:
            job = self._waypoint_bypass
            if not job or not job.get("early") or not job.get("hold_id"):
                return
            stamp = self.get_clock().now()
            now = self._steady_now()
            reason = self._bypass_release_block(job, now, stamp.nanoseconds)
            permit = WaypointBypassPermit(
                hold_id=job["hold_id"], stamp=stamp.to_msg(), reason=reason)
            expiry = stamp.nanoseconds
            if not reason:
                pose = self._pose_sample
                limit = self._route_progress_pose_max_age_s
                budget = min(.1, job["deadline"] - now,
                             pose.received_steady_s + limit - now,
                             self._guide_map[1] + 1. - now, self._path_inputs[1] + 1. - now)
                expiry = min(expiry + int(budget * 1e9),
                             int((pose.source_stamp_s + limit) * 1e9),
                             int((self._guide_map[0].stamp_s + 1.) * 1e9))
                if (job.get("admitted_terminal") and not job.get("reverted")
                        and not job.get("transit")
                        and self._waypoint_occupancy.cleared(job["key"], now=now)):
                    health_stamp = self._path_health.stamp
                    expiry = min(expiry, health_stamp.sec * 1_000_000_000
                                 + health_stamp.nanosec + 500_000_000)
            permit.valid_until.sec, permit.valid_until.nanosec = divmod(expiry, 1_000_000_000)
            self._permit_pub.publish(permit)

    def _bypass_occupancy_cleared(self, job, now):
        pending = self._pending_waypoint_for_occupancy()
        age = (self.get_clock().now().nanoseconds / 1e9 - self._guide_map[0].stamp_s
               if self._guide_map is not None else float("inf"))
        return (pending is not None and pending[0] == job["key"]
                and 0 <= age < 1.0
                and self._waypoint_occupancy.cleared(job["key"], now=now))

    def _restore_bypass_chunk(self, job):
        original, start, _ = job["original"]
        chunk = original
        # A provisional successor may have interrupted a multi-goal request
        # after its first checkpoint was credited, including across a loop.
        if len(original.waypoints) > 1:
            credited = {
                (iteration, index)
                for mission_id, iteration, index in self._reached_occurrences
                if mission_id == self._mission.mission_id
            }
            chunk = pending_checkpoint_suffix(original, credited)
        if not chunk.waypoints[0].key and self._pose_sample_is_fresh():
            passed = passed_guide_count(
                chunk.waypoints, (self._pose_sample.x, self._pose_sample.y),
                float(self.get_parameter("route_segment_start_tolerance_m").value))
            if passed:
                chunk = replace(chunk, waypoints=chunk.waypoints[passed:])
        cut = len(original.waypoints) - len(chunk.waypoints)
        if cut:
            start += cut
            if self._mission.prepared.loop:
                start %= len(self._mission.prepared.waypoints)
            job["original"] = (replace(chunk, start=start), start, chunk.iteration)
            self._checkpoint_tracker_key = None
        self._chunk, self._mission.target_index, self._mission.loop_iteration = job["original"]

    def _tick_waypoint_bypass(self):
        job = self._waypoint_bypass
        now = self._steady_now()
        if now >= job["deadline"]:
            self._fail_waypoint_bypass("WAYPOINT_BYPASS_TIMEOUT")
            return
        if job["stage"] == "validating":
            if job.get("early") and not job.get("reverted"):
                if not self._pose_sample_is_fresh() or self._retry_data_block(now):
                    self._fail_waypoint_bypass("WAYPOINT_BYPASS_STALE_INPUTS")
                    return
                pending = self._pending_waypoint_for_occupancy()
                if pending is None or pending[0] != job["key"]:
                    self._fail_waypoint_bypass("WAYPOINT_BYPASS_TARGET_CHANGED")
                    return
                if not job.get("transit") and self._bypass_occupancy_cleared(job, now):
                    if RouteExecutorNode._can_keep_successor(
                            self, job, self.get_clock().now().nanoseconds):
                        if not job.get("retention_reported"):
                            job["retention_reported"] = True
                            self._event(
                                DiagnosticStatus.OK, "WAYPOINT_SUCCESSOR_RETAINED",
                                "checkpoint cleared with a validated successor already adopted",
                                mission_id=job["key"][0], input_index=job["key"][2],
                                loop_iteration=job["key"][1], plan_stamp_ns=self._arrival_plan_ns)
                        return
                    # The successor is still behind the waypoint collision hold.
                    # Cancel that provisional goal and re-arm the hold before
                    # dispatching the original checkpoint through normal validation.
                    job.update(
                        stage="revert_cancel",
                        future=self._cancel_goal.call_async(CancelNavGoal.Request()),
                        deadline=now + float(self.get_parameter("nav_cancel_timeout_s").value),
                    )
            return
        if job["stage"] in ("revert_cancel", "revert_hold"):
            if not job["future"].done():
                return
            try:
                reply = job["future"].result()
                accepted = reply.ok if job["stage"] == "revert_cancel" else reply.success
            except Exception:
                accepted = False
                reply = None
            if not accepted:
                self._fail_waypoint_bypass("WAYPOINT_BYPASS_RESTORE_REQUEST_REJECTED")
                return
            if job["stage"] == "revert_cancel":
                job.update(
                    stage="revert_hold",
                    future=self._early_hold.call_async(Trigger.Request()),
                    deadline=now + 3.0,
                )
                return
            if not self._pose_sample_is_fresh() or self._retry_data_block(now):
                self._fail_waypoint_bypass("WAYPOINT_BYPASS_STALE_INPUTS")
                return
            RouteExecutorNode._restore_bypass_chunk(self, job)
            job.update(
                stage="validating", reverted=True, hold_id=reply.message,
                deadline=now + 20.0,
                dispatched_ns=self.get_clock().now().nanoseconds,
            )
            self._recovery.reset()
            self._checkpoint_tracker_key = None
            self._prepare_checkpoint_tracker()
            self._publish_paths()
            self._send_chunk()
            return
        if not job["future"].done():
            return
        try:
            reply = job["future"].result()
            accepted = reply.ok if job["stage"] == "cancel" else reply.success
        except Exception:
            accepted = False
        if not accepted:
            self._fail_waypoint_bypass("WAYPOINT_BYPASS_REQUEST_REJECTED")
            return
        if job.get("early"):
            if not self._pose_sample_is_fresh() or self._retry_data_block(now):
                self._fail_waypoint_bypass("WAYPOINT_BYPASS_STALE_INPUTS")
                return
            pending = self._pending_waypoint_for_occupancy()
            if pending is None or pending[0] != job["key"]:
                self._fail_waypoint_bypass("WAYPOINT_BYPASS_TARGET_CHANGED")
                return
            age = (self.get_clock().now().nanoseconds / 1e9 - self._guide_map[0].stamp_s
                   if self._guide_map is not None else float("inf"))
            if (job.get("reference") and job["stage"] in ("cancel", "hold")
                    and (not 0 <= age < 1. or not 0 <= now - self._guide_map[1] < 1.)):
                # Wait for a fresh map without extending the handshake deadline.
                # No reference, goal or release permit is issued while waiting.
                return
            if not 0 <= age < 1.0 or not (
                    job.get("transit") or self._waypoint_occupancy.confirmed(job["key"], now=now)
                    or self._waypoint_occupancy.cleared(job["key"], now=now)):
                self._fail_waypoint_bypass("WAYPOINT_OCCUPANCY_UNCONFIRMED")
                return
            # A single boundary cell can disappear behind the truck.
            # Keep the handshake deadline and require fresh, independent
            # evidence before converting this single successor into transit.
            if (not job.get("transit") and job.get("original_point") is not None
                    and self._waypoint_occupancy.cleared(job["key"], now=now)
                    and len(job["replacement"].waypoints) == 1
                    and not self._collision_stop and self._mission.parent_patrol_id
                    and self._pose_heading_deg is not None
                    and 0 < hypot(pending[1].map_x - self._pose_sample.x,
                                  pending[1].map_y - self._pose_sample.y) <= 18.):
                state = held_approach(
                    job.setdefault("access", WaypointOccupancy()), job["key"],
                    job["original_point"], (self._pose_sample.x, self._pose_sample.y),
                    self._guide_map[0], now)
                if state == "wait":
                    return
                if state == "blocked":
                    job["transit"] = "PERSISTENT_APPROACH_BLOCKED"
        if job["stage"] == "cancel":
            still_eligible = (
                self._forward_bypass_allowed(job["key"]) if job.get("forward")
                else job.get("transit") or self._waypoint_occupancy.confirmed(job["key"], now=now)
            )
            if not still_eligible:
                if not job.get("early"):
                    self._fail_waypoint_bypass(
                        "WAYPOINT_OCCUPANCY_UNCONFIRMED")
                    return
                # The active goal was cancelled, but no hold was requested.
                # Re-evaluate that same goal when the obstacle clears during
                # the cancellation handshake.
                RouteExecutorNode._restore_bypass_chunk(self, job)
                RouteExecutorNode._stop_permit_timer(self)
                self._waypoint_bypass = None
                self._prepare_checkpoint_tracker()
                self._publish_paths()
                self._recovery.reset()
                self._event(
                    DiagnosticStatus.OK, "WAYPOINT_BYPASS_PREVIEW_INVALIDATED",
                    "checkpoint occupancy cleared before the bypass hold",
                    mission_id=job["key"][0], loop_iteration=job["key"][1],
                    input_index=job["key"][2], reason_code="OCCUPANCY_CLEARED",
                )
                self._send_chunk()
                return
            hold = self._early_hold if job.get("early") else self._bypass_hold
            job.update(stage="hold", future=hold.call_async(Trigger.Request()),
                       deadline=now + 3.0)
            return
        if (
            job["stage"] == "hold" and job.get("early") and not job.get("transit")
            and not self._waypoint_occupancy.confirmed(job["key"], now=now)
        ):
            # A hold is now active. Dispatch the original target through the
            # same validator so the collision hold is released only if that
            # route is currently safe.
            RouteExecutorNode._restore_bypass_chunk(self, job)
            job.update(
                stage="validating", reverted=True, deadline=now + 20.0,
                hold_id=reply.message,
                dispatched_ns=self.get_clock().now().nanoseconds,
            )
            self._recovery.reset()
            self._checkpoint_tracker_key = None
            self._publish_paths()
            self._send_chunk()
            return
        self._chunk = job["replacement"]
        if job.get("reference"):
            # The existing ACK binds this reference to the new costmap before
            # dispatch. The successor remains the only mission checkpoint.
            self._forward_entry_reference = (self._chunk, job["reference"])
            self._preference_publication = None
        self._mission.target_index = self._chunk.start
        self._mission.loop_iteration = self._chunk.iteration
        self._mission.chunk_id += 1
        job.update(stage="validating", deadline=now + 20.0, hold_id=reply.message,
                   dispatched_ns=self.get_clock().now().nanoseconds)
        self._recovery.reset()
        self._checkpoint_tracker_key = None
        self._publish_paths()
        self._send_chunk()

    def _on_bypass_event(self, event):
        if event.component != "nav_command_server" or event.code != "COLLISION_HOLD_RELEASED":
            return
        with self._lock:
            job = self._waypoint_bypass
            details = {item.key: item.value for item in event.details}
            stamp = event.stamp.sec * 1_000_000_000 + event.stamp.nanosec
            if (job is None or job["stage"] != "validating"
                    or details.get("waypoint_hold_id") != job["hold_id"]
                    or job["key"][0] != self._mission.mission_id
                    or self._mission.phase != RoutePhase.ACTIVE or stamp < job["dispatched_ns"]):
                return
            if job.get("early") and self._bypass_release_block(
                    job, self._steady_now(), self.get_clock().now().nanoseconds):
                # Last-chance guard for a clearance arriving between timer ticks.
                # The hold just released, so stop and retain the original checkpoint.
                self._fail_waypoint_bypass("WAYPOINT_BYPASS_INVALID_AT_HANDOFF")
                return
            RouteExecutorNode._stop_permit_timer(self)
            self._waypoint_bypass = None
            if job.get("reverted"):
                self._event(
                    DiagnosticStatus.OK, "WAYPOINT_BYPASS_PREVIEW_INVALIDATED",
                    "original checkpoint retained after occupancy cleared",
                    mission_id=job["key"][0], loop_iteration=job["key"][1],
                    input_index=job["key"][2], reason_code="OCCUPANCY_CLEARED",
                )
                return
            reason = "PLANNER_FORWARD_REJOIN" if job.get("forward") else "WAYPOINT_OCCUPIED"
            route_id, iteration, index = job["key"]
            retained = (job.get("early") and not job.get("transit")
                        and job.get("admitted_terminal") is not None
                        and self._waypoint_occupancy.cleared(job["key"], now=self._steady_now()))
            if job.get("transit") or retained:
                reason = job.get("transit") or "VALIDATED_SUCCESSOR_RETAINED"
                _, following, lap = self._chunk.checkpoint_occurrences[0]
                if (reason in ("NO_VALID_PATH", "PERSISTENT_APPROACH_BLOCKED")
                        and not job.get("reference") and eligible_checkpoint(self._chunk.waypoints[0])):
                    # The window terminal can be close to the start of a loop.
                    # Keep the single successor and only carry the next tangent.
                    start = next_start(self._mission.prepared, self._chunk)
                    self._mission.rejoin_tangent = (lap + int(start == 0), start)
                self._transit_visit = TransitVisit(
                    job["key"], job["original_point"], (route_id, lap, following),
                    reason, stamp * 1e-9, self._route_progress_pose_max_age_s,
                    guided=job.get("passage") and not job.get("reference"))
            else:
                self._record_skip(job["key"], self._chunk.waypoints[0].input_index, reason)
            self._event(
                DiagnosticStatus.OK, "WAYPOINT_BYPASS_PREVIEW_ACCEPTED",
                "bypass passed path validation and collision hold was released",
                mission_id=route_id, loop_iteration=iteration,
                input_index=index,
                next_input_index=self._chunk.waypoints[0].input_index,
                original_yaw_deg=job.get("original_successor_yaw_deg"),
                selected_yaw_deg=self._chunk.waypoints[0].yaw_deg,
                costmap_age_s=job.get("costmap_age_s"),
                transition_duration_s=max(
                    0.0, self._steady_now() - job["started_at"]),
                path_health_state=(
                    None if self._path_health is None else self._path_health.state
                ),
                path_health_reason=(
                    "unavailable" if self._path_health is None
                    else str(self._path_health.reason)
                ),
                reason_code=reason,
            )

    def _tick_recovery(self) -> None:
        with self._lock:
            if self._mission.phase != RoutePhase.ACTIVE:
                return
            if getattr(self, "_preference_dispatch", None) is not None:
                return
            if getattr(self, "_checkpoint_wait", None) is not None:
                self._tick_checkpoint_wait()
                return
            health = self._path_health
            reason = "" if health is None else str(health.reason)
            now = self._steady_now()
            terminal_wait = getattr(self, "_terminal_pose_wait", None)
            if terminal_wait is not None:
                epoch, deadline = terminal_wait
                if epoch != self._goal_epoch:
                    self._terminal_pose_wait = None
                elif self._pose_sample_is_fresh():
                    self._terminal_pose_wait = None
                    if not reason.startswith("maneuver:"):
                        self._apply_terminal_result("succeeded")
                    return
                elif now >= deadline:
                    self._terminal_pose_wait = None
                    self._pause("ROUTE_TERMINAL_POSE_STALE")
                    return
                else:
                    return
            if (reason.startswith("maneuver:NEEDS_OPERATOR:")
                    and getattr(self, "_early_occupied_bypass", False)
                    and self._recovery.state != RecoveryState.NEEDS_OPERATOR
                    and self._try_transit_bypass(now, reason)):
                self._candidate_retry_at_ns = None
                self._candidate_goal_deadline_s = None
                return
            if self._candidate_retry_at_ns is not None:
                if self._check_candidate_goal_timeout(now):
                    return
                if reason.startswith("maneuver:NEEDS_OPERATOR:"):
                    self._candidate_retry_at_ns = None
                else:
                    if not self._goal_request_pending and self._retry_path_validated(now):
                        self._finish_recovery(True)
                    return
            stopped = health is not None and health.state == PathHealth.STOP_AND_WAIT
            tf_fresh = not (stopped and reason.startswith("tf_unavailable"))
            costmap_fresh = not (stopped and is_costmap_data_issue(reason))
            data_reason = ""
            terminal_candidate = bool(self._nav_failure_code and self._candidate_rejection)
            if terminal_candidate and not reason.startswith("maneuver:"):
                reason = self._candidate_rejection
            if terminal_candidate or self._recovery.state in (
                    RecoveryState.WAITING_DATA, RecoveryState.WAITING_RETRY):
                data_reason = self._retry_data_block(now)
                tf_fresh = costmap_fresh = not data_reason
            if (
                terminal_candidate
                # A newer pose may confirm arrival during the persistence window.
                # Keep the same freshness, collision and distance checks.
                and self._recovery.state in (
                    RecoveryState.CLEAR, RecoveryState.PENDING, RecoveryState.WAITING_RETRY)
                and not self._collision_stop
                and (health is None or health.state == PathHealth.KEEP_PATH)
                and tf_fresh and costmap_fresh
                and self._confirm_terminal_pose_after_success(reason)
            ):
                self._nav_failure_code = ""
                self._recovery.reset()
                self._event(
                    DiagnosticStatus.OK, "ROUTE_TERMINAL_CONFIRMED_BEFORE_RETRY",
                    "fresh pose confirmed arrival before retry",
                    mission_id=self._mission.mission_id, chunk_id=self._mission.chunk_id,
                )
                self._complete_current_chunk("recovery_geometry")
                return
            if getattr(self, "_waypoint_occupancy_enabled", False):
                if self._waypoint_bypass is not None:
                    self._tick_waypoint_bypass()
                    return
                pending = self._pending_waypoint_for_occupancy()
                occupancy_confirmed = bool(
                    pending is not None
                    and self._waypoint_occupancy.confirmed(pending[0], now=now)
                )
                planner_forward = (
                    not terminal_candidate
                    and not candidate_rejected(
                        self._recovery.snapshot(now).reason)
                )
                if (
                    tf_fresh and costmap_fresh
                    and ((self._early_occupied_bypass and occupancy_confirmed) or planner_forward)
                    and self._begin_waypoint_bypass(reason)
                ):
                    return
                # A complete Nav2 failure plus persistent local obstruction can
                # justify a guarded preview before another full planning cycle.
                if (self._early_occupied_bypass and planner_forward and tf_fresh and costmap_fresh
                        and self._nav_failure_code == "NO_VALID_PATH"
                        and self._recovery.state in (
                            RecoveryState.CLEAR, RecoveryState.PENDING, RecoveryState.WAITING_RETRY)
                        and self._try_transit_bypass(now, "NO_VALID_PATH", blocked_approach=True)):
                    return
            observation = RecoveryObservation(
                now_s=now,
                path_state=PathHealth.KEEP_PATH if health is None else int(health.state),
                path_reason=reason,
                path_wait_remaining_s=0.0 if health is None else health.wait_remaining_s,
                nav_failure_code=self._nav_failure_code,
                optional_prefix=bool(
                    self._chunk and self._chunk.waypoints
                    and not self._chunk.waypoints[0].key
                    and any(p.key for p in self._chunk.waypoints)
                    and self._pose_sample_is_fresh()
                ),
                collision_stop=self._collision_stop,
                tf_fresh=tf_fresh,
                costmap_fresh=costmap_fresh,
                data_reason=data_reason,
                progress_m=(None if self._mission.progress.distance_to_target_m == float("inf")
                            else self._mission.progress.distance_to_target_m),
            )
            previous = self._recovery.snapshot(now)
            decision = self._recovery.observe(observation)
            if (decision.state == RecoveryState.WAITING_DATA
                    and not reason.startswith("maneuver:")
                    and (decision.state != previous.state or decision.reason != previous.reason)):
                self._log_recovery_data_wait(decision)
            if (
                not reason.startswith("maneuver:")
                and decision.state != RecoveryState.CLEAR
                and self._chunk is not None
                and self._pose is not None
                and checkpoint_within_tolerance(
                    checkpoint_x=self._chunk.waypoints[self._target_offset].map_x,
                    checkpoint_y=self._chunk.waypoints[self._target_offset].map_y,
                    robot_x=self._pose.x,
                    robot_y=self._pose.y,
                    tolerance_m=float(
                        self.get_parameter("waypoint_reached_tolerance_m").value
                    ),
                )
            ):
                self._recovery_checkpoint_reached = True
            if self._recovery_clears is not None:
                self._check_recovery_clears()
            if decision.action == RecoveryAction.CANCEL_AND_BRAKE:
                self._stop_for_recovery(decision)
            elif decision.action == RecoveryAction.BEGIN_RETRY:
                self._begin_recovery_retry(decision)

    def _check_candidate_goal_timeout(self, now: float) -> bool:
        deadline = self._candidate_goal_deadline_s
        if not self._goal_request_pending or deadline is None or now < deadline:
            return False
        self._candidate_retry_at_ns = None
        self._candidate_goal_deadline_s = None
        decision = self._recovery.finish_retry(
            now_s=now, accepted=False, reason="NAV_GOAL_REQUEST_TIMEOUT", require_operator=True,
        )
        # The server may already have forwarded the request before its reply
        # was lost. Stop and cancel without issuing a competing replacement.
        self._stop_for_recovery(decision)
        future, self._candidate_goal_future = self._candidate_goal_future, None
        if future is not None:
            getattr(self, "_candidate_client", self._set_goal).remove_pending_request(future)
        return True

    def _log_recovery_data_wait(self, decision) -> None:
        self._event(DiagnosticStatus.WARN, "ROUTE_BLOCKED_WAITING_DATA",
                    "route waiting for fresh planning data",
                    reason=decision.reason, attempt=decision.attempt)

    def _stop_for_recovery(self, decision) -> None:
        with self._lock:
            # Invalidating the request epoch must also invalidate any pending
            # service correlation state; a stale callback will then be ignored.
            self._goal_request_pending = False
            self._goal_epoch += 1
            if not candidate_rejected(decision.reason):
                self._cancel_goal.call_async(
                    CancelNavGoal.Request()
                ).add_done_callback(self._log_failed_cancel)
            self._brake.call_async(
                BrakeNav.Request(duration_s=0.25, brake_pct=100)
            ).add_done_callback(self._log_failed_brake)
        if decision.state == RecoveryState.NEEDS_OPERATOR:
            self._event(DiagnosticStatus.ERROR, "ROUTE_BLOCKED_NEEDS_OPERATOR",
                        "route requires operator intervention",
                        reason=decision.reason, attempts=decision.attempt)
            return
        self._event(DiagnosticStatus.WARN, "ROUTE_BLOCKED_WAITING",
                    "route blocked; waiting before retry",
                    reason=decision.reason, attempt=decision.attempt,
                    max_attempts=self._recovery.max_attempts)

    def _confirm_terminal_pose_after_success(self, reason: str) -> bool:
        original = self._chunk
        rejected_pose = getattr(self, "_terminal_pose_rejection", None)
        if (
            reason == TERMINAL_POSE_NOT_REACHED
            and rejected_pose is not None
            and rejected_pose[0] is original
            and self._pose_sample_is_fresh()
            and self._pose_sample.source_stamp_s > rejected_pose[1]
        ):
            terminal = original.waypoints[-1]
            distance = hypot(
                self._pose_sample.x - terminal.map_x,
                self._pose_sample.y - terminal.map_y,
            )
            within_normal_radius = distance <= TERMINAL_CHECKPOINT_RADIUS_M
            within_patrol_margin = (
                distance <= PATROL_TERMINAL_RECOVERY_RADIUS_M
                and self._mission.parent_patrol_id
                and self._mission.prepared.loop
                and eligible_checkpoint(terminal)
            )
            if within_normal_radius or within_patrol_margin:
                if not within_normal_radius:
                    self._event(
                        DiagnosticStatus.OK, "ROUTE_TERMINAL_RECOVERY_MARGIN_USED",
                        "patrol checkpoint confirmed within terminal recovery margin",
                        mission_id=self._mission.mission_id,
                        chunk_id=self._mission.chunk_id,
                        input_index=terminal.input_index, distance_m=round(distance, 3),
                    )
                self._terminal_pose_rejection = None
                self._candidate_rejection = ""
                self._recovery_checkpoint_reached = False
                return True
        return False

    def _begin_recovery_retry(self, decision) -> None:
        with self._lock:
            replan_only = candidate_rejected(decision.reason)
            if self._recovery_checkpoint_reached and not replan_only:
                self._recovery_checkpoint_reached = False
                self._nav_failure_code = ""
                self._collision_stop = False
                self._finish_recovery(True)
                self._complete_current_chunk("recovery_geometry")
                return
            original = self._chunk
            if (decision.reason == TERMINAL_POSE_NOT_REACHED
                    and self._confirm_terminal_pose_after_success(decision.reason)):
                self._finish_recovery(True)
                self._complete_current_chunk("recovery_geometry")
                return
            credited = {
                (iteration, index)
                for mission_id, iteration, index in self._reached_occurrences
                if mission_id == self._mission.mission_id
            }
            pending = pending_checkpoint_suffix(original, credited)
            credited_cut = len(original.waypoints) - len(pending.waypoints)
            if (decision.reason in ("candidate_invalid:clearance_degraded", "NO_VALID_PATH")
                    and not self._collision_stop
                    and len(pending.waypoints) > 1
                    and not pending.waypoints[0].key and any(p.key for p in pending.waypoints)
                    and self._pose_sample_is_fresh()):
                # A generated subgoal guides planning but carries no checkpoint
                # credit. Keep the next real checkpoint and the rest of the goals.
                first_key = next(i for i, p in enumerate(pending.waypoints) if p.key)
                pending = replace(pending, waypoints=pending.waypoints[first_key:])
                replan_only = True
            clearance_cut = len(original.waypoints) - len(pending.waypoints) > credited_cut
            # A later bottleneck must not cost us a nearby clear visit.
            # Shorten only the retry, keeping the original route and lap.
            prefix = len(original.waypoints) - len(pending.waypoints)
            short_reason = ""
            if (decision.reason == "candidate_invalid:clearance_degraded"
                    and getattr(self, "_early_occupied_bypass", False)
                    and self._mission.parent_patrol_id and not self._collision_stop
                    and not pending.rolling and len(pending.waypoints) > 1
                    and eligible_checkpoint(pending.waypoints[0])
                    and self._pose_sample_is_fresh() and self._guide_map):
                grid, received = self._guide_map
                now = self._steady_now()
                key = (self._mission.mission_id, pending.iteration, pending.waypoints[0].input_index)
                if (0 <= now - received < 1.
                        and 0 <= self.get_clock().now().nanoseconds * 1e-9 - grid.stamp_s < 1.
                        and self._waypoint_occupancy.cleared(key, now=now)):
                    route = self._mission.prepared
                    start = (original.start + prefix) % len(route.waypoints)
                    xy = (self._pose_sample.x, self._pose_sample.y)
                    short = limit_chunk_to_horizon(
                        route, replace(pending, start=start), robot_xy=xy,
                        max_goal_distance_m=RETRY_RANGE_M)
                    if short and len(short.waypoints) == 1:
                        pending = short
                        short_reason = "nearby_clear_checkpoint"
                    elif (short is None and decision.attempt == 1 and prefix == credited_cut > 0
                          and original.iteration == pending.iteration
                          and route.waypoints[start] == pending.waypoints[0]):
                        approach = approach_retry(
                            route, start, pending.iteration, xy, grid,
                            refresh_range=self._checkpoint_refresh_range,
                            tolerance=TERMINAL_CHECKPOINT_RADIUS_M)
                        if approach:
                            pending = approach
                            prefix -= 1  # The temporary terminal consumes no pending visit.
                            short_reason = "approach_pending_checkpoint"
            if (decision.reason == "NO_VALID_PATH" and getattr(self, "_early_occupied_bypass", False)
                    and self._mission.parent_patrol_id and pending.waypoints
                    and eligible_checkpoint(pending.waypoints[0])):
                replan_only = True
            if not replan_only:
                if not all(client.service_is_ready() for client in self._clear_costmaps):
                    self._finish_recovery(False, "COSTMAP_CLEAR_TIMEOUT")
                    return
                futures = [client.call_async(ClearEntireCostmap.Request())
                           for client in self._clear_costmaps]
                self._recovery_clears = {
                    "futures": futures,
                    "deadline": self._steady_now()
                    + float(self.get_parameter("costmap_clear_timeout_s").value),
                    "pending": pending,
                    "original_size": len(original.waypoints),
                }
        self._event(DiagnosticStatus.WARN, "ROUTE_BLOCKED_RETRYING",
                    "retrying blocked route", reason=decision.reason,
                    attempt=decision.attempt,
                    original_input_indices=json.dumps(
                        [point.input_index for point in original.waypoints]),
                    original_checkpoint_occurrences=json.dumps(
                        [[iteration, index] for _, index, iteration
                         in original.checkpoint_occurrences]),
                    credited_checkpoints=json.dumps(
                        [{"loop_iteration": iteration, "input_index": index}
                         for _, index, iteration in original.checkpoint_occurrences
                         if (iteration, index) in credited]),
                    retry_input_indices=json.dumps(
                        [point.input_index for point in pending.waypoints]),
                    retry_checkpoint_occurrences=json.dumps(
                        [[iteration, index] for _, index, iteration
                         in pending.checkpoint_occurrences]),
                    trim_reason=short_reason or (
                                 "synthetic_prefix_no_path" if clearance_cut and decision.reason == "NO_VALID_PATH" else
                                 "synthetic_prefix_clearance" if clearance_cut else
                                 "consecutive_credited_checkpoints" if credited_cut else
                                 "no_consecutive_credit"))

        if replan_only:
            # Preserve obstacle observations and the pending checkpoint.
            self._dispatch_retry(pending, prefix + len(pending.waypoints), require_validated_path=True)

    def _check_recovery_clears(self) -> None:
        job = self._recovery_clears
        if job is None:
            return
        if all(future.done() for future in job["futures"]):
            try:
                if any(future.result() is None for future in job["futures"]):
                    raise RuntimeError("empty costmap clear response")
            except Exception as exc:
                self._finish_recovery(False, f"COSTMAP_CLEAR_FAILED: {exc}")
                return
            self._recovery_clears = None
            self._dispatch_retry(job["pending"], job["original_size"])
        elif self._steady_now() >= job["deadline"]:
            self._finish_recovery(False, "COSTMAP_CLEAR_TIMEOUT")

    def _dispatch_retry(self, pending, original_size, *, require_validated_path=False):
        route = self._mission.prepared
        if len(pending.waypoints) > 1 and not pending.waypoints[0].key and self._pose_sample_is_fresh():
            # Resolve within this finite retry, never across its terminal.
            retry_route = replace(route, waypoints=pending.waypoints, loop=False)
            start = resolve_dispatch_start(
                retry_route, 0,
                robot_xy=(self._pose_sample.x, self._pose_sample.y),
                reached_tolerance_m=float(
                    self.get_parameter("waypoint_reached_tolerance_m").value
                ),
                synthetic_segment_tolerance_m=float(
                    self.get_parameter("route_segment_start_tolerance_m").value
                ),
            )
            self._last_dispatch_start = start
            passed = passed_guide_count(
                pending.waypoints, (self._pose_sample.x, self._pose_sample.y),
                float(self.get_parameter("route_segment_start_tolerance_m").value))
            trim = max(start.index or 0, passed)
            if trim:
                pending = replace(pending, waypoints=pending.waypoints[trim:])
        cut = original_size - len(pending.waypoints)
        start = self._mission.target_index + cut
        self._mission.target_index = start % len(route.waypoints) if route.loop else start
        self._chunk = replace(pending, start=self._mission.target_index)
        self._mission.loop_iteration = pending.iteration
        self._checkpoint_tracker_key = None
        self._publish_paths()
        self._send_chunk(require_validated_path=require_validated_path)

    def _finish_recovery(self, accepted: bool, reason: str = "") -> None:
        self._recovery_clears = None
        self._candidate_retry_at_ns = None
        self._candidate_goal_deadline_s = None
        decision = self._recovery.finish_retry(
            now_s=self._steady_now(), accepted=accepted, reason=reason)
        if accepted:
            self._nav_failure_code = ""
            self._collision_stop = False
            self._event(DiagnosticStatus.OK, "ROUTE_BLOCKED_CLEARED",
                        "blocked route retry accepted", attempt=decision.attempt)
        elif decision.state == RecoveryState.NEEDS_OPERATOR:
            self._event(DiagnosticStatus.ERROR, "ROUTE_BLOCKED_NEEDS_OPERATOR",
                        "route requires operator intervention",
                        reason=decision.reason, attempts=decision.attempt)
        else:
            self._event(DiagnosticStatus.WARN, "ROUTE_BLOCKED_RETRY_FAILED",
                        "blocked route retry failed",
                        reason=decision.reason, attempt=decision.attempt,
                        wait_s=decision.wait_remaining_s)

    def _dispatch(self) -> None:
        route = self._mission.prepared
        start = resolve_dispatch_start(
            route,
            self._mission.target_index,
            robot_xy=(None if self._pose is None else (self._pose.x, self._pose.y)),
            reached_tolerance_m=float(
                self.get_parameter("waypoint_reached_tolerance_m").value
            ),
            synthetic_segment_tolerance_m=float(
                self.get_parameter("route_segment_start_tolerance_m").value
            ),
        )
        if start.index is None:
            self._complete()
            self._chunk = None
            return
        self._mission.target_index = start.index
        self._last_dispatch_start = start
        self._chunk = build_chunk(
            route,
            self._mission.target_index,
            self._mission.loop_iteration,
            mode=self._route_execution_mode,
            adaptive_dense_leg_max_m=self._adaptive_dense_leg_max_m,
            adaptive_dense_horizon_m=self._adaptive_dense_horizon_m,
            dispatch_xy=None if self._pose is None else (self._pose.x, self._pose.y),
            nav_horizon_m=self._nav_goal_horizon_m,
        )
        if self._chunk is None:
            self._complete()
            return
        if self._pose is None:
            self._pause("ROUTE_POSE_UNAVAILABLE")
            return
        bounded = limit_chunk_to_horizon(
            route, self._chunk,
            robot_xy=(self._pose.x, self._pose.y),
            max_goal_distance_m=self._nav_goal_horizon_m,
        )
        if bounded is None:
            self._pause("ROUTE_GOAL_HORIZON_UNREACHABLE")
            self._event(
                DiagnosticStatus.ERROR, "ROUTE_GOAL_HORIZON_UNREACHABLE",
                "next route pose is outside the navigation horizon",
                start_index=self._mission.target_index,
                nav_goal_horizon_m=self._nav_goal_horizon_m,
            )
            return
        if getattr(self, "_rolling", False) and self._pose_sample_is_fresh():
            bounded = rolling_itinerary(
                route, bounded, robot_xy=(self._pose.x, self._pose.y),
                horizon_m=self._nav_goal_horizon_m,
                dense_leg_max_m=self._adaptive_dense_leg_max_m,
                dense_horizon_m=self._adaptive_dense_horizon_m,
                patrol_connector=bool(self._mission.parent_patrol_id))
        self._chunk = self._credit_occupied_chunk_entry(bounded)
        self._trim_blocked_guides()
        self._target_offset = 0
        self._publish_paths()
        self._checkpoint_wait = None
        if (getattr(self, "_early_occupied_bypass", False)
                and self._waypoint_occupancy_enabled and self._waypoint_bypass is None):
            pending = self._pending_waypoint_for_occupancy()
            if pending and eligible_checkpoint(pending[1]):
                key, point = pending
                now = self._steady_now()
                arrival = self.get_clock().now().nanoseconds / 1e9
                age = None
                if self._guide_map is not None:
                    grid, received = self._guide_map
                    age = arrival - grid.stamp_s
                    if 0 <= age < 1.0 and 0 <= now - received < 1.0:
                        self._waypoint_occupancy.observe(key, point, grid, received_at=received)
                suspected = self._waypoint_occupancy.suspected(key, now=now)
                nearby = (
                    self._pose is not None and point.map_x is not None and point.map_y is not None
                    and hypot(self._pose.x - point.map_x, self._pose.y - point.map_y)
                    <= self._checkpoint_refresh_range
                )
                if suspected or nearby:
                    # A clear map sampled on approach may predate sensor visibility.
                    self._checkpoint_wait = (self._goal_epoch, self._chunk, key, now + 4., arrival)
                    self.get_logger().info(
                        f"CHECKPOINT_PRECHECK index={key[2]} suspected={suspected} age={age}")
                    self._tick_checkpoint_wait()
                    return
        self._send_chunk()

    def _tick_checkpoint_wait(self):
        epoch, chunk, key, deadline, arrival = self._checkpoint_wait
        pending = self._pending_waypoint_for_occupancy()
        if (epoch != self._goal_epoch or chunk is not self._chunk
                or not pending or pending[0] != key):
            self._checkpoint_wait = None
            return
        now = self._steady_now()
        if (not self._collision_stop and self._waypoint_occupancy.confirmed(key, now=now)
                and self._begin_waypoint_bypass("checkpoint_precheck")):
            self._checkpoint_wait = None
        elif self._waypoint_occupancy.cleared(key, now=now, after_stamp=arrival):
            self._checkpoint_wait = None
            self._send_chunk()
        elif now >= deadline:
            self.get_logger().warn(f"CHECKPOINT_PRECHECK timeout index={key[2]}")
            self._checkpoint_wait = None
            self._send_chunk()

    def _check_remaining_guides(self, request, response):
        # Nav2 prunes passed poses while driving. Match its complete remaining
        # suffix, including the terminal, before using mission checkpoint roles.
        with self._lock:
            goals = request.goals
            if (self._chunk is None or self._guide_map is None or self._collision_stop
                    or len(goals) < 2 or not self._pose_sample_is_fresh()):
                return response
            points = self._chunk.waypoints[-len(goals):]
            if len(points) != len(goals) or any(
                    g.header.frame_id != "map" or not hypot(
                        g.pose.position.x - p.map_x, g.pose.position.y - p.map_y) < .02
                    for g, p in zip(goals, points)):
                return response
            grid, received = self._guide_map
            steady = self._steady_now()
            if not 0 <= steady - received < 1.:
                return response
            now = self.get_clock().now().nanoseconds / 1e9
            if (eligible_checkpoint(points[0]) and self._early_occupied_bypass
                    and self._mission.phase == RoutePhase.ACTIVE and self._mission.parent_patrol_id
                    and self._pose_stopped and not self._nav_failure_code
                    and self._candidate_retry_at_ns is None
                    and not self._waypoint_bypass and not self._transit_visit and not self._action
                    and not self._goal_request_pending and not self._candidate_rejection
                    and 0 <= now - grid.stamp_s < 1. and not self._retry_data_block(steady)):
                pending = self._pending_waypoint_for_occupancy(require_leading=True)
                if pending and pending[1] == points[0]:
                    key, point = pending
                    distance = hypot(self._pose_sample.x - point.map_x, self._pose_sample.y - point.map_y)
                    response.approach_blocked = (
                        0 < distance <= TRANSIT_RANGE_M
                        and not self._waypoint_occupancy.suspected(key, now=steady)
                        and self._approach_occupancy.ready_for_preview(
                            (key, self._arrival_dispatch_ns), now=steady))
            response.skip_count = blocked_guide_count(points, grid, now_s=now)
            if response.skip_count:
                self.get_logger().info(
                    f"GUIDE_REPLAN skipped={response.skip_count} "
                    f"next={points[response.skip_count].input_index} age={now-grid.stamp_s:.3f}")
            return response

    def _trim_blocked_guides(self):
        snapshot = getattr(self, "_guide_map", None)
        chunk = self._chunk
        if (snapshot is None or chunk.waypoints[0].key or self._collision_stop
                or not self._pose_sample_is_fresh()):
            return
        grid, received = snapshot
        if not 0 <= self._steady_now() - received < 1.:
            return
        started = time.time()
        now = self.get_clock().now().nanoseconds / 1e9
        cut = blocked_guide_count(chunk.waypoints, grid, now_s=now)
        if not cut:
            return
        route = self._mission.prepared
        start = chunk.start + cut
        if route.loop:
            start %= len(route.waypoints)
        iteration = chunk.iteration + int(route.loop and start < chunk.start)
        self._chunk = replace(chunk, waypoints=chunk.waypoints[cut:], start=start,
                              iteration=iteration)
        self._mission.target_index = start
        self._mission.loop_iteration = iteration
        self.get_logger().info(
            f"GUIDE_PRECHECK started={started:.6f} skipped={cut} "
            f"map_age={now-grid.stamp_s:.3f} next={self._chunk.waypoints[0].input_index}")
        self._event(DiagnosticStatus.OK, "ROUTE_GUIDE_OCCUPIED",
                    "lethal cell intersects generated guide before dispatch", count=cut)

    def _credit_occupied_chunk_entry(self, chunk):
        """Credit a soft entry already reached before handing poses to Smac."""
        first = chunk.waypoints[0]
        if (len(chunk.waypoints) < 2 or not eligible_checkpoint(first)
                or not self._pose_sample_is_fresh()):
            return chunk
        distance = hypot(self._pose_sample.x - first.map_x, self._pose_sample.y - first.map_y)
        if distance > min(2.5, float(self.get_parameter("waypoint_reached_tolerance_m").value)):
            return chunk
        _, input_index, iteration = chunk.checkpoint_occurrences[0]
        pending = pending_checkpoint_suffix(chunk, {(iteration, input_index)})
        if pending is chunk:
            return chunk
        route = self._mission.prepared
        start = chunk.start + 1
        if route.loop:
            start %= len(route.waypoints)
        self._record_checkpoint_reached(
            CheckpointOccurrence(input_index, iteration, first.map_x, first.map_y),
            "dispatch_pose", distance_m=distance,
        )
        self._mission.target_index = start
        self._mission.loop_iteration = pending.iteration
        return replace(pending, start=start)

    def _start_actions(self, waypoint_index: int, actions) -> None:
        self._action = ActionExecution(waypoint_index, actions)
        action = self._action.start(self._steady_now())
        self._event(DiagnosticStatus.OK, "ROUTE_WAYPOINT_ACTION_STARTED",
                    "route waypoint action started", waypoint_index=waypoint_index,
                    action_type=action.kind)
        self._start_current_action(action)

    def _start_current_action(self, action) -> None:
        if action.kind == "brake_hold":
            self._action_future = self._brake.call_async(
                BrakeNav.Request(duration_s=action.duration_s, brake_pct=action.brake_pct))
        else:
            self._action_future = self._apply_profile.call_async(
                SetNavigationProfile.Request(profile=action.profile))

    def _tick_action(self) -> None:
        with self._lock:
            execution = self._action
            if execution is None or execution.state != ActionState.RUNNING:
                return
            future = self._action_future
            if future is not None and future.done():
                try:
                    result = future.result()
                    if result is None or not result.ok:
                        raise RuntimeError("empty response" if result is None else result.error)
                    if execution.current.kind == "set_navigation_profile":
                        self._active_profile = str(result.active_profile)
                    self._action_future = None
                except Exception as exc:
                    execution.fail(str(exc)); self._fail_action(str(exc)); return
            if future is not None:
                return
            action = execution.current
            if action.kind == "brake_hold" and execution.remaining_s(self._steady_now()) > 0.0:
                return
            completed_kind = action.kind
            following = execution.complete_current(self._steady_now())
            self._event(DiagnosticStatus.OK, "ROUTE_WAYPOINT_ACTION_FINISHED",
                        "route waypoint action finished",
                        waypoint_index=execution.waypoint_index, action_type=completed_kind)
            if following is not None:
                self._start_current_action(following)
            else:
                self._action = None
                self._advance()

    def _fail_action(self, error: str) -> None:
        execution = self._action
        self._pause(f"ROUTE_ACTION_FAILED: {error}")
        self._event(DiagnosticStatus.ERROR, "ROUTE_WAYPOINT_ACTION_FAILED",
                    "route waypoint action failed", error=error,
                    waypoint_index=0 if execution is None else execution.waypoint_index)

    def _send_chunk(self, *, require_validated_path=False) -> None:
        self._terminal_pose_wait = None
        self._terminal_pose_rejection = None
        self._candidate_retry_at_ns = (
            self.get_clock().now().nanoseconds if require_validated_path else None
        )
        self._nav_failure_code = ""
        self._candidate_rejection = ""
        self._target_offset = len(self._chunk.waypoints) - 1
        self._recovery_checkpoint_reached = False
        approach_xy = None
        if self._pose is not None:
            try:
                pose_xy = (float(self._pose.x), float(self._pose.y))
            except (AttributeError, TypeError, ValueError):
                pose_xy = None
            if pose_xy is not None and all(isfinite(value) for value in pose_xy):
                approach_xy = pose_xy
        request = chunk_goal_request(
            self._chunk,
            self._mission.prepared,
            approach_xy=approach_xy,
            approach_heading_deg=self._pose_heading_deg,
            preserve_first_route_yaw=(
                self._mission.rejoin_tangent == (self._chunk.iteration, self._chunk.start)
                and self._mission.prepared.auto_yaw_policy == "route_tangent"
                and eligible_checkpoint(self._chunk.waypoints[0])
            ) or bool(
                self._waypoint_bypass is not None
                and self._waypoint_bypass.get("early")
                and self._waypoint_bypass.get("stage") == "validating"
                and self._waypoint_bypass.get("replacement") is self._chunk
            ),
        )
        points = self._chunk.waypoints
        if (self._preview_entry and self._mission.prepared.loop and approach_xy is not None
                and self._pose_heading_deg is not None and self._pose_sample_is_fresh()):
            goals = list(zip(request.map_xs, request.map_ys))
            if (not require_validated_path and self._recovery.state != RecoveryState.RECOVERING
                    and self._mission.parent_patrol_id and self._mission.chunk_id == 0
                    and len(points) >= 2 and points[0].key and not points[0].yaw_explicit
                    and 2.5 < hypot(goals[0][0] - approach_xy[0], goals[0][1] - approach_xy[1]) <= 8.0):
                headings = entry_heading_candidates(
                    request.yaws_deg[0], approach_xy, self._pose_heading_deg, *goals[:2])
                self._start_entry_preview(request, approach_xy, goals, headings)
                return
            if (eligible_checkpoint(points[0]) and not self._collision_stop
                    and self._mission.prepared.auto_yaw_policy == "route_tangent"
                    and not self._waypoint_bypass and not self._transit_visit):
                alternate = self._alternate_heading(request, approach_xy, require_validated_path)
                if (alternate is not None and self._entry_health.service_is_ready()
                        and self._entry_planner.server_is_ready()):
                    self._start_entry_preview(
                        request, approach_xy, goals, [alternate],
                        optional=True, require_validated_path=require_validated_path)
                    return
        self._dispatch_chunk(request, require_validated_path=require_validated_path)

    def _alternate_heading(self, request, start, retry):
        points = self._chunk.waypoints
        if len(points) > 1:
            # dispatch_yaws already applies the sharp-join threshold. Only test
            # the route tangent when it was replaced by the robot's heading.
            tangent = points[0].yaw_deg
            if (not retry and self._recovery.state == RecoveryState.CLEAR
                    and request.yaw_deg == self._pose_heading_deg and request.yaw_deg != tangent
                    and all(eligible_checkpoint(point) for point in points if point.key)):
                return tangent
            return None
        if not retry or self._recovery.reason != "candidate_invalid:clearance_degraded":
            return None
        successor = next_checkpoint_occurrence(
            self._mission.prepared, self._chunk, self._chunk.checkpoint_occurrences[0],
            self._mission.mission_id)
        if not successor or not eligible_checkpoint(successor[1]):
            return None
        following = successor[1]
        headings = entry_heading_candidates(
            request.yaw_deg, start, self._pose_heading_deg,
            (request.map_xs[0], request.map_ys[0]), (following.map_x, following.map_y))
        # Prefer the forward arc over another blend with the rejected tangent.
        return headings[-1] if len(headings) > 1 else None

    def _start_entry_preview(self, request, start, goals, headings, *,
                             optional=False, require_validated_path=False):
        self._cancel_entry_preview()
        self._goal_epoch += 1
        self._goal_request_pending = True
        now = self._steady_now()
        self._entry_preview = {
            "epoch": self._goal_epoch, "start": start, "heading": self._pose_heading_deg,
            "goals": goals, "request": request, "headings": iter(headings),
            "deadline": now + 8.0, "future": None, "handle": None,
            "rejections": [], "forward_chunk": None, "reference_wait_started": now,
            # Only mandatory patrol entry may search or try a forward rejoin.
            "optional": optional, "require_validated_path": require_validated_path,
        }

    def _entry_pose(self, xy, heading):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = xy
        half = radians(heading) / 2.0
        pose.pose.orientation.z, pose.pose.orientation.w = sin(half), cos(half)
        return pose

    def _preview_forward_entry(self, preview):
        if (preview["forward_chunk"] is not None or not preview["rejections"]
                or any(reason not in ("PLANNER_LOOP", "PLANNER_U_TURN")
                       for reason in preview["rejections"])):
            return None
        first = self._chunk.waypoints[0]
        if not eligible_checkpoint(first):
            return None
        _, index, iteration = self._chunk.checkpoint_occurrences[0]
        if not self._forward_bypass_allowed((self._mission.mission_id, iteration, index)):
            return None
        suffix = pending_checkpoint_suffix(self._chunk, {(iteration, index)})
        route = self._mission.prepared
        suffix = replace(suffix, start=(self._chunk.start + 1) % len(route.waypoints))
        request = chunk_goal_request(
            suffix, route, approach_xy=preview["start"],
            approach_heading_deg=preview["heading"],
        )
        goals = [(p.map_x, p.map_y) for p in suffix.waypoints]
        reference = forward_entry_preference(preview["start"], ((first.map_x, first.map_y), *goals))
        preview.update(
            forward_chunk=suffix, skipped=(iteration, index), request=request,
            goals=goals, forward_reference=reference,
        )
        if getattr(self, "_require_preference_ack", False):
            preview["reference_wait_started"] = self._steady_now()
            self._publish_preference_path()
        return request.yaws_deg[0]

    def _tick_entry_preview(self):
        with self._lock:
            preview = self._entry_preview
            if preview is None:
                return
            stale = (preview["epoch"] != self._goal_epoch
                     or self._mission.phase != RoutePhase.ACTIVE)
            expired = self._steady_now() >= preview["deadline"]
            optional = preview["optional"]
            if stale or expired or (optional and preview["rejections"]):
                self._cancel_entry_preview()
                if stale:
                    return
                if optional:
                    self._dispatch_chunk(
                        preview["request"], require_validated_path=preview["require_validated_path"])
                else:
                    self._pause("ROUTE_ENTRY_PREVIEW_TIMEOUT")
                return
            future = preview["future"]
            if future is None:
                if not self._entry_planner.server_is_ready():
                    return
                if "waiting_heading" not in preview:
                    heading = next(preview["headings"], None)
                    if heading is None:
                        heading = self._preview_forward_entry(preview)
                    preview["waiting_heading"] = heading
                heading = preview["waiting_heading"]
                if heading is None:
                    self._entry_preview = None
                    self._pause("ROUTE_ENTRY_NO_ADMISSIBLE_PLAN")
                    return
                if self._require_preference_ack and not self._preference_is_applied():
                    if self._steady_now() - preview["reference_wait_started"] >= 1.5:
                        self._cancel_entry_preview()
                        self._pause("ROUTE_PREFERENCE_ACK_TIMEOUT")
                    return
                del preview["waiting_heading"]
                preview["candidate"] = heading
                request = preview["request"]
                goal = ComputePathThroughPoses.Goal()
                goal.use_start = True
                goal.planner_id = "GridBased"
                goal.start = self._entry_pose(preview["start"], preview["heading"])
                goal.goals = [self._entry_pose(xy, yaw) for xy, yaw in zip(
                    preview["goals"], [heading, *request.yaws_deg[1:]])]
                stamp = self.get_clock().now().to_msg()
                trace = PlannerTrace(
                    stamp=stamp, request_stamp=stamp, phase=PlannerTrace.REQUESTED,
                    goals=goal.goals, use_start=True, start=goal.start)
                preview["trace"] = trace
                self._planner_trace.publish(trace)
                try:
                    preview["future"] = self._entry_planner.send_goal_async(goal)
                except Exception as exc:
                    self._finish_entry_trace(preview)
                    self._log_entry_rejection(preview, f"PLANNER_UNAVAILABLE: {exc}")
                return
            if not future.done():
                return
            if preview.get("probing"):
                try:
                    health = future.result().health
                    age = (self.get_clock().now().nanoseconds
                           - health.stamp.sec * 1_000_000_000 - health.stamp.nanosec) * 1e-9
                    blocked = self._retry_data_block(self._steady_now())
                    if health.state != PathHealth.KEEP_PATH or not health.checked_samples:
                        self._log_entry_rejection(preview, health.reason, max_cost=health.max_cost)
                        return
                    if self._collision_stop or blocked or not 0 <= age < .5:
                        self._log_entry_rejection(preview, blocked or "PROBE_INVALIDATED")
                        return
                except Exception as exc:
                    self._log_entry_rejection(preview, f"PROBE_FAILED: {exc}")
                    return
                self._select_entry_heading(preview)
                return
            try:
                response = future.result()
                if preview["handle"] is None:
                    if response.accepted:
                        preview["handle"] = response
                        preview["future"] = response.get_result_async()
                    else:
                        self._finish_entry_trace(preview)
                        self._log_entry_rejection(preview, "PLANNER_REJECTED_REQUEST")
                        preview["future"] = None
                    return
                preview["handle"] = preview["future"] = None
                if response.status != GoalStatus.STATUS_SUCCEEDED:
                    self._finish_entry_trace(preview)
                    self._log_entry_rejection(
                        preview, "PLANNER_ACTION_FAILED", action_status=response.status,
                    )
                    return
                path = response.result.path
                goals = preview["trace"].goals
                self._finish_entry_trace(preview, path.header)
                points = tuple((pose.pose.position.x, pose.pose.position.y) for pose in path.poses)
                if len(points) < 2 or path.header.frame_id != "map":
                    self._log_entry_rejection(
                        preview, "INVALID_PLANNER_PATH",
                        pose_count=len(points), frame_id=path.header.frame_id,
                    )
                    return
                if ((optional or preview["forward_chunk"] is not None)
                        and hypot(points[-1][0] - preview["goals"][-1][0],
                                  points[-1][1] - preview["goals"][-1][1]) > 0.75):
                    self._log_entry_rejection(preview, "PREVIEW_TERMINAL_MISMATCH")
                    return
                if optional:
                    # PROBE checks maneuver geometry and clearance along the full path.
                    probe = EvaluatePathHealth.Request(path=path, goals=goals)
                    probe.context = EvaluatePathHealth.Request.PROBE
                    preview["probing"] = True
                    preview["future"] = self._entry_health.call_async(probe)
                    return
                maneuver = inspect_maneuver(
                    points, robot_yaw=radians(preview["heading"]), goals=preview["goals"])
                if maneuver.reason:
                    self._log_entry_rejection(
                        preview, maneuver.reason, return_m=maneuver.return_m,
                        turn_rad=maneuver.turn_rad,
                    )
                    return
            except Exception as exc:
                self._finish_entry_trace(preview)
                if optional:
                    self._log_entry_rejection(preview, f"ROUTE_ENTRY_PREVIEW_FAILED: {exc}")
                    return
                self._entry_preview = None
                self._pause(f"ROUTE_ENTRY_PREVIEW_FAILED: {exc}")
                return
            self._select_entry_heading(preview)

    def _select_entry_heading(self, preview):
        self._entry_preview = None
        # Only the optional exit tangent is independent of the starting pose.
        fixed_tangent = preview["optional"] and not preview["require_validated_path"]
        valid_pose = self._pose_sample_is_fresh() and self._pose_heading_deg is not None
        if valid_pose and not fixed_tangent:
            moved = hypot(self._pose.x - preview["start"][0], self._pose.y - preview["start"][1])
            turn = abs((self._pose_heading_deg - preview["heading"] + 180) % 360 - 180)
            valid_pose = moved <= 0.25 and turn <= 5
        if not valid_pose:
            self._pause("ROUTE_ENTRY_POSE_CHANGED")
            return
        request = preview["request"]
        self._event(
            DiagnosticStatus.OK, "ROUTE_ENTRY_PLAN_SELECTED",
            "preflight plan passed maneuver geometry",
            mission_id=self._mission.mission_id,
            original_yaw_deg=request.yaws_deg[0], selected_yaw_deg=preview["candidate"],
        )
        request.yaw_deg = request.yaws_deg[0] = preview["candidate"]
        if preview["forward_chunk"] is not None:
            self._chunk = preview["forward_chunk"]
            # Keep the preflight reference anchored to this dispatched chunk.
            self._forward_entry_reference = (self._chunk, preview["forward_reference"])
            self._target_offset = len(self._chunk.waypoints) - 1
            self._mission.target_index = self._chunk.start
            self._mission.loop_iteration = self._chunk.iteration
            self._publish_paths()
            self._event(
                DiagnosticStatus.WARN, "ROUTE_CHECKPOINT_SKIPPED",
                "entry plan bypassed an optional checkpoint",
                mission_id=self._mission.mission_id,
                parent_patrol_id=self._mission.parent_patrol_id,
                loop_iteration=preview["skipped"][0], input_index=preview["skipped"][1],
                reason_code="PLANNER_FORWARD_REJOIN",
            )
        self._dispatch_chunk(request, require_validated_path=preview["require_validated_path"])

    def _log_entry_rejection(self, preview, reason, **details):
        preview.setdefault("rejections", []).append(reason)
        self._event(
            DiagnosticStatus.WARN, "ROUTE_ENTRY_PLAN_REJECTED",
            "entry preview rejected a candidate",
            mission_id=self._mission.mission_id, chunk_id=self._mission.chunk_id,
            reason_code=reason, candidate_yaw_deg=preview["candidate"], **details,
        )

    def _finish_entry_trace(self, preview, path_header=None):
        trace = preview.pop("trace", None)
        if trace is not None:
            trace.stamp = self.get_clock().now().to_msg()
            trace.phase = PlannerTrace.FINISHED
            trace.succeeded = path_header is not None
            if path_header is not None:
                trace.path_header = path_header
            self._planner_trace.publish(trace)

    def _cancel_entry_preview(self):
        preview, self._entry_preview = self._entry_preview, None
        if preview is None:
            return
        self._finish_entry_trace(preview)
        if preview["handle"] is not None:
            preview["handle"].cancel_goal_async()
        elif preview.get("probing"):
            if preview["future"] is not None and not preview["future"].done():
                preview["future"].cancel()
        elif preview["future"] is not None:
            # Acceptance may arrive after invalidation.
            preview["future"].add_done_callback(self._cancel_late_entry_plan)

    @staticmethod
    def _cancel_late_entry_plan(future):
        if future.exception() is None:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()

    def _dispatch_chunk(self, request, *, require_validated_path=False):
        if self._require_preference_ack and not self._preference_is_applied():
            self._goal_epoch += 1
            self._goal_request_pending = True
            self._preference_dispatch = (
                self._goal_epoch, self._chunk, self._steady_now(),
                request, require_validated_path,
            )
            self._publish_preference_path()
            return
        self._send_confirmed_chunk(request, require_validated_path=require_validated_path)

    def _on_preference_applied(self, message):
        with self._lock:
            if message.header.frame_id != "map":
                return
            stamp = message.header.stamp
            self._preference_ack = (
                stamp.sec * 1_000_000_000 + stamp.nanosec,
                tuple((pose.pose.position.x, pose.pose.position.y) for pose in message.poses),
            )
            self._tick_preference_dispatch()

    def _preference_is_applied(self):
        points = self._preference_points()
        if len(points) < 2:
            return True
        if self._preference_ack is None or self._preference_publication is None:
            return False
        stamp, applied = self._preference_ack
        first_sent, published = self._preference_publication
        return (applied == points == published and stamp >= first_sent
                and 0 <= self.get_clock().now().nanoseconds - stamp <= 750_000_000)

    def _tick_preference_dispatch(self):
        with self._lock:
            pending = self._preference_dispatch
            if pending is None:
                return
            epoch, chunk, started, request, require_validated_path = pending
            if (epoch != self._goal_epoch or chunk is not self._chunk
                    or self._mission.phase != RoutePhase.ACTIVE):
                self._preference_dispatch = None
                return
            now = self._steady_now()
            job = getattr(self, "_waypoint_bypass", None)
            if job and job.get("early"):
                if (not self._pose_sample_is_fresh() or now >= job["deadline"]
                        or self._retry_data_block(now) in ("TF_STALE", "PATH_INPUTS_UNAVAILABLE")):
                    self._preference_dispatch = None
                    self._fail_waypoint_bypass("WAYPOINT_BYPASS_STALE_INPUTS")
                    return
                # Smac can finish the cancelled search several seconds after
                # the action terminates. Keep braking if the map stopped
                # cycling. Retry the ACK once, only on fresh evidence.
                if job.get("await_map"):
                    if self._retry_data_block(now) or self._guide_map is None:
                        return
                    grid, received = self._guide_map
                    if (received <= started
                            or not 0 <= self.get_clock().now().nanoseconds / 1e9 - grid.stamp_s < 1.
                            or not (self._waypoint_occupancy.confirmed(job["key"], now=now)
                                    or self._waypoint_occupancy.cleared(job["key"], now=now))):
                        return
                    job["await_map"] = False
                    if not job.get("reverted") and self._waypoint_occupancy.cleared(job["key"], now=now):
                        self._preference_dispatch = None
                        self._goal_request_pending = False
                        self._tick_waypoint_bypass()
                        return
                    self._preference_publication = None
                    self._preference_dispatch = (epoch, chunk, now, request, require_validated_path)
                    self._publish_preference_path()
                    return
                if (now - started >= 1.5 and "await_map" not in job and self._guide_map
                        and self._guide_map[1] <= started):
                    job["await_map"] = True
                    self._event(DiagnosticStatus.WARN, "WAYPOINT_BYPASS_WAITING_MAP",
                                "ACK expired without a new costmap; retaining brake")
                    return
                if self._retry_data_block(now):
                    if now - started < 1.5:
                        return
                    self._preference_dispatch = None
                    self._fail_waypoint_bypass("WAYPOINT_BYPASS_STALE_INPUTS")
                    return
            waited = now - started
            if waited >= 1.5:
                self._preference_dispatch = None
                self._pause("ROUTE_PREFERENCE_ACK_TIMEOUT")
            elif self._preference_is_applied():
                self._preference_dispatch = None
                self._event(DiagnosticStatus.OK, "ROUTE_PREFERENCE_APPLIED",
                            "route preference applied before dispatch", waited_s=round(waited, 3),
                            mission_id=self._mission.mission_id, chunk_id=self._mission.chunk_id)
                self._send_confirmed_chunk(request, require_validated_path=require_validated_path)

    def _publish_transit_hint(self, job):
        # One advisory segment for this held request. Neither pose is a new goal.
        original = job["original_point"]
        if (job.get("transit") != "WAYPOINT_INSUFFICIENT_CLEARANCE"
                or len(self._chunk.waypoints) != 1 or not eligible_checkpoint(original)
                or self._waypoint_occupancy.confirmed(job["key"], now=self._steady_now())):
            return
        hint = Path()
        hint.header.frame_id = "map"
        hint.header.stamp = self.get_clock().now().to_msg()
        for point in (original, self._chunk.waypoints[0]):
            pose = PoseStamped()
            pose.header = hint.header
            pose.pose.position.x = float(point.map_x)
            pose.pose.position.y = float(point.map_y)
            pose.pose.orientation.w = 1.0
            hint.poses.append(pose)
        self._transit_hint.publish(hint)

    def _add_passage_guide(self, point, request):
        """Planning-only poses. Keep the mission, its tracker and the terminal intact."""
        goal = self._chunk.waypoints[0]
        grid, received = self._guide_map
        now = self.get_clock().now().nanoseconds / 1e9
        if (not eligible_checkpoint(goal) or not self._pose_sample_is_fresh()
                or not 0 <= now - grid.stamp_s < 1.
                or not 0 <= self._steady_now() - received < 1.):
            return
        guides = passage_guides(grid, point)
        if not guides:
            return
        yaw = point.yaw_deg
        dx, dy = goal.map_x - point.map_x, goal.map_y - point.map_y
        length = hypot(dx, dy)
        if (length < 8. or dx*cos(radians(yaw)) + dy*sin(radians(yaw)) < .9*length
                or any(not 1.2 < hypot(x-self._pose_sample.x, y-self._pose_sample.y)
                       <= self._nav_goal_horizon_m for x, y in guides)
                or (point.map_x-self._pose_sample.x)*cos(radians(yaw))
                + (point.map_y-self._pose_sample.y)*sin(radians(yaw)) <= 4.):
            return
        # Map positions are authoritative. Interpolate the parallel LL arrays
        # in the local east/north frame of the same two converted checkpoints.
        scale = cos(radians(point.lat))
        if abs(scale) < 1e-6:
            return
        for x, y in reversed(guides):
            offset = complex(x-point.map_x, y-point.map_y) / complex(dx, dy)
            delta = offset * complex((goal.lon-point.lon)*scale, goal.lat-point.lat)
            request.lat, request.lon = point.lat + delta.imag, point.lon + delta.real/scale
            request.yaw_deg = yaw
            for values, value in ((request.lats, request.lat), (request.lons, request.lon),
                                  (request.yaws_deg, yaw), (request.map_xs, x), (request.map_ys, y)):
                values.insert(0, value)
        request.optional_prefix = True
        self._event(DiagnosticStatus.OK, "WAYPOINT_PASSAGE_GUIDE",
                    "temporary passage guide for successor", input_index=point.input_index,
                    poses_xy=json.dumps(guides), yaw_deg=yaw)

    def _send_confirmed_chunk(self, request, *, require_validated_path=False):
        rolling = getattr(self._chunk, "rolling", False)
        if rolling and len(self._chunk.waypoints) == 1:
            # The rolling service requires multiple poses. Enforce its horizon
            # here before handing the last pose to the single-goal service.
            point = self._chunk.waypoints[0]
            if (not self._pose_sample_is_fresh()
                    or not hypot(point.map_x - self._pose_sample.x,
                                 point.map_y - self._pose_sample.y) <= self._nav_goal_horizon_m):
                self._pause("ROUTE_GOAL_HORIZON_UNREACHABLE")
                return
            rolling = False
        client = self._rolling_client if rolling else self._set_goal
        if client is None or (client is not self._set_goal and not client.service_is_ready()):
            self._pause("ROLLING_GOAL_SERVICE_UNAVAILABLE")
            return
        self._prepare_checkpoint_tracker()
        self._event(
            DiagnosticStatus.OK,
            "ROUTE_CHUNK_DISPATCHED",
            "finite route chunk dispatched",
            **({"rolling": "True"} if rolling else {}),
            mission_id=self._mission.mission_id,
            chunk_id=self._mission.chunk_id,
            loop_iteration=self._mission.loop_iteration,
            input_indices=json.dumps(
                [point.input_index for point in self._chunk.waypoints],
                separators=(",", ":"),
            ),
            synthetic_offsets=json.dumps(
                [index for index, point in enumerate(self._chunk.waypoints) if not point.key],
                separators=(",", ":"),
            ),
            yaws_deg=json.dumps([float(value) for value in request.yaws_deg], separators=(",", ":")),
            poses_xy=json.dumps(
                [
                    [float(point.map_x), float(point.map_y)]
                    for point in self._chunk.waypoints
                ],
                separators=(",", ":"),
            ),
            robot_xy=json.dumps(
                None
                if self._pose is None
                else [float(self._pose.x), float(self._pose.y)],
                separators=(",", ":"),
            ),
            checkpoint_occurrences=json.dumps(
                [
                    {
                        "offset": offset,
                        "input_index": input_index,
                        "loop_iteration": loop_iteration,
                    }
                    for offset, input_index, loop_iteration
                    in self._chunk.checkpoint_occurrences
                ],
                separators=(",", ":"),
            ),
            skipped_reached=(
                0
                if self._last_dispatch_start is None
                else self._last_dispatch_start.skipped_reached
            ),
            skipped_synthetic=(
                0
                if self._last_dispatch_start is None
                else self._last_dispatch_start.skipped_synthetic
            ),
        )
        self._goal_epoch += 1
        epoch = self._goal_epoch
        self._goal_request_pending = True
        self._candidate_goal_deadline_s = None
        if require_validated_path:
            self._candidate_goal_deadline_s = self._steady_now() + self._retry_goal_timeout_s
            request.dispatch_deadline_steady_ns = int(self._candidate_goal_deadline_s * 1e9)
        job = getattr(self, "_waypoint_bypass", None)
        visit = getattr(self, "_transit_visit", None)
        if (job and job.get("early") and not job.get("reverted")
                and self._chunk is job.get("replacement")):
            job["dispatch_epoch"] = epoch
            job.pop("admitted_terminal", None)
            if (job.get("passage") and len(self._chunk.waypoints) == 1
                    and not job.get("reference") and self._guide_map is not None):
                self._add_passage_guide(job["original_point"], request)
            if job.get("transit"):
                self._publish_transit_hint(job)
        elif (require_validated_path and not job and visit and visit.guide_point
              and len(self._chunk.waypoints) == 1 and self._guide_map is not None
              and visit.successor == (self._mission.mission_id, self._chunk.iteration,
                                      self._chunk.waypoints[0].input_index)):
            # Recompute on fresh geometry. Never carry old guide coordinates across retries.
            self._add_passage_guide(visit.guide_point, request)
        self._arrival_dispatch_ns = self.get_clock().now().nanoseconds
        self._arrival_plan_ns = None
        self._arrival_measurement = None
        future = client.call_async(request)
        self._candidate_client = client
        self._candidate_goal_future = future if require_validated_path else None
        future.add_done_callback(lambda done: self._on_goal_request(done, epoch))

    def _on_goal_request(self, future, epoch: int) -> None:
        with self._lock:
            if epoch != self._goal_epoch or self._mission.phase != RoutePhase.ACTIVE:
                return
            if self._check_candidate_goal_timeout(self._steady_now()):
                return
            self._candidate_goal_deadline_s = None
            self._candidate_goal_future = None
            try:
                result = future.result()
                if result is None or not result.ok:
                    raise RuntimeError(
                        "empty response" if result is None else result.error
                    )
                self._goal_request_pending = False
                self._goal_result_event_floor = int(result.goal_event_id)
                if (self._recovery.state == RecoveryState.RECOVERING
                        and self._candidate_retry_at_ns is None):
                    self._finish_recovery(True)
            except Exception as exc:
                self._goal_request_pending = False
                if self._recovery.state == RecoveryState.RECOVERING:
                    reason = f"NAV_GOAL_REJECTED: {exc}"
                    if self._candidate_retry_at_ns is not None:
                        self.get_logger().warning(reason)
                        reason = self._recovery.snapshot(self._steady_now()).reason
                    self._finish_recovery(False, reason)
                else:
                    self._pause(f"NAV_GOAL_REJECTED: {exc}")

    def _prepare_checkpoint_tracker(self) -> None:
        occurrences = self._chunk.checkpoint_occurrences
        soft_occurrences = (
            occurrences[:-1] if self._chunk.waypoints[-1].key else occurrences
        )
        soft = tuple(
            CheckpointOccurrence(
                input_index=input_index,
                loop_iteration=loop_iteration,
                x=float(self._chunk.waypoints[offset].map_x),
                y=float(self._chunk.waypoints[offset].map_y),
            )
            for offset, input_index, loop_iteration in soft_occurrences
        )
        key = (
            self._mission.mission_id,
            self._mission.chunk_id,
            tuple(
                (
                    input_index,
                    loop_iteration,
                    float(self._chunk.waypoints[offset].map_x),
                    float(self._chunk.waypoints[offset].map_y),
                )
                for offset, input_index, loop_iteration in occurrences
            ),
        )
        if key == self._checkpoint_tracker_key:
            return
        self._checkpoint_tracker_key = key
        self._checkpoint_tracker = IntermediateCheckpointTracker(
            soft,
            radius_m=2.5,
            max_age_s=self._route_progress_pose_max_age_s,
        )

    def _record_skip(self, key, following, reason):
        self._event(
            DiagnosticStatus.WARN, "ROUTE_CHECKPOINT_SKIPPED", "route checkpoint bypassed",
            mission_id=key[0], parent_patrol_id=self._mission.parent_patrol_id,
            loop_iteration=key[1], input_index=key[2],
            next_input_index=following, reason_code=reason)

    def _record_checkpoint_reached(
        self,
        occurrence: CheckpointOccurrence,
        completion_source: str,
        *,
        distance_m=None,
    ) -> bool:
        identity = (
            self._mission.mission_id,
            occurrence.loop_iteration,
            occurrence.input_index,
        )
        if identity in self._reached_occurrences:
            return False
        visit = getattr(self, "_transit_visit", None)
        if visit and identity == visit.successor:
            if visit.key not in self._reached_occurrences:
                self._record_skip(visit.key, identity[2], visit.reason)
            self._transit_visit = None
        self._reached_occurrences.add(identity)
        self._mission.reached += 1
        details = {
            "mission_id": self._mission.mission_id,
            "parent_patrol_id": self._mission.parent_patrol_id,
            "input_index": occurrence.input_index,
            "chunk_id": self._mission.chunk_id,
            "loop_iteration": occurrence.loop_iteration,
            "completion_source": completion_source,
        }
        if distance_m is not None:
            details["distance_m"] = f"{float(distance_m):.6f}"
        self._event(
            DiagnosticStatus.OK,
            "ROUTE_CHECKPOINT_REACHED",
            "route checkpoint reached",
            **details,
        )
        return True

    def _complete_current_chunk(self, completion_source: str) -> None:
        tracker = self._checkpoint_tracker
        if tracker is not None and not tracker.complete:
            pending = [
                {
                    "input_index": item.input_index,
                    "loop_iteration": item.loop_iteration,
                }
                for item in tracker.pending
            ]
            reason = "ROUTE_CHECKPOINT_SEQUENCE_INCOMPLETE"
            self._pause(reason)
            self._brake.call_async(
                BrakeNav.Request(duration_s=0.25, brake_pct=100)
            ).add_done_callback(self._log_failed_brake)
            self._event(
                DiagnosticStatus.ERROR,
                reason,
                "terminal Nav2 success arrived before an intermediate checkpoint",
                mission_id=self._mission.mission_id,
                chunk_id=self._mission.chunk_id,
                pending=json.dumps(pending, separators=(",", ":")),
            )
            return
        if not self._chunk.waypoints[-1].key:
            # A synthetic terminal only advances the navigation window. It
            # never credits a mission checkpoint or starts its actions.
            route = self._mission.prepared
            if route.loop and self._mission.target_index + self._target_offset >= len(route.waypoints):
                self._mission.loop_iteration += 1
            self._advance()
            return
        terminal = self._chunk.checkpoint_occurrences[-1]
        terminal_occurrence = CheckpointOccurrence(
            input_index=terminal[1],
            loop_iteration=terminal[2],
            x=float(self._chunk.waypoints[terminal[0]].map_x),
            y=float(self._chunk.waypoints[terminal[0]].map_y),
        )
        newly_reached = RouteExecutorNode._record_checkpoint_reached(
            self,
            terminal_occurrence,
            completion_source,
        )
        self._mission.loop_iteration = terminal_occurrence.loop_iteration
        endpoint = self._chunk.waypoints[self._target_offset]
        actions = parse_actions(endpoint.action_json, endpoint.input_index)[0]
        if newly_reached and endpoint.key and actions:
            self._start_actions(endpoint.input_index, actions)
        else:
            self._advance()

    def _advance(self) -> None:
        self._mission.target_index = next_start(self._mission.prepared, self._chunk)
        self._mission.chunk_id += 1
        if (
            self._mission.prepared.loop
            and self._mission.target_index == 0
            and self._chunk.end != 0
        ):
            self._mission.loop_iteration += 1
        self._dispatch()

    def _complete(self) -> None:
        transition(self._mission, RoutePhase.COMPLETED)
        if self._mission.standalone_loop:
            self._event(DiagnosticStatus.OK, "ROUTE_LOOP_COMPLETED", "loop route completed",
                        mission_id=self._mission.mission_id)

    def _pause(self, reason: str, *, cancel_goal: bool = True) -> None:
        bypass = getattr(self, "_waypoint_bypass", None)
        if bypass is not None:
            RouteExecutorNode._revoke_bypass_permit(self)
            self._chunk, self._mission.target_index, self._mission.loop_iteration = bypass["original"]
            self._waypoint_bypass = None
        self._goal_request_pending = False
        self._recovery_checkpoint_reached = False
        if self._mission.phase == RoutePhase.ACTIVE:
            transition(self._mission, RoutePhase.PAUSED, reason)
            if reason.startswith(("ROUTE_ENTRY_", "ROUTE_PREFERENCE_")):
                self._event(
                    DiagnosticStatus.WARN, "ROUTE_ENTRY_PAUSED", "route paused before Nav2 dispatch",
                    mission_id=self._mission.mission_id,
                    parent_patrol_id=self._mission.parent_patrol_id,
                    chunk_id=self._mission.chunk_id, reason_code=reason.split(":", 1)[0],
                    reason=reason,
                )
            if self._mission.standalone_loop:
                reason_code = {"manual takeover": "MANUAL_TAKEOVER",
                               "collision stop during waypoint action": "COLLISION_STOP"}.get(
                                   reason, reason.split(":", 1)[0] if reason.startswith("ROUTE_") else "")
                self._event(DiagnosticStatus.WARN, "ROUTE_LOOP_PAUSED", "loop route paused",
                            mission_id=self._mission.mission_id, reason_code=reason_code)
        self._goal_epoch += 1
        if self._action is not None:
            self._action.cancel(reason)
            self._action = self._action_future = None
        if cancel_goal:
            future = self._cancel_goal.call_async(CancelNavGoal.Request())
            future.add_done_callback(self._log_failed_cancel)

    def _cancel(self, _request, response):
        with self._lock:
            self._preparation_epoch += 1
            self._preparation_rejection = ""
            self._preparation = None
            RouteExecutorNode._revoke_bypass_permit(self)
            self._waypoint_bypass = None
            self._goal_request_pending = False
            self._recovery.reset()
            self._recovery_clears = None
            self._recovery_checkpoint_reached = False
            self._checkpoint_tracker = None
            self._checkpoint_tracker_key = None
            self._reached_occurrences = set()
            if self._action is not None:
                self._action.cancel("mission cancelled")
            self._action = self._action_future = None
            if self._mission.phase in (RoutePhase.ACTIVE, RoutePhase.PAUSED):
                transition(self._mission, RoutePhase.CANCELLED, "cancelled")
                if self._mission.standalone_loop:
                    self._event(DiagnosticStatus.WARN, "ROUTE_LOOP_CANCELLED", "loop route cancelled",
                                mission_id=self._mission.mission_id)
            self._goal_epoch += 1
            cancel_future = self._cancel_goal.call_async(CancelNavGoal.Request())
            self._brake.call_async(
                BrakeNav.Request(duration_s=0.25, brake_pct=100)
            ).add_done_callback(self._log_failed_brake)

        terminal = threading.Event()
        cancel_future.add_done_callback(lambda _done: terminal.set())
        if not terminal.wait(self._nav_cancel_timeout_s):
            response.ok = False
            response.error = (
                "route cancellation did not reach terminal Nav2 state within "
                f"{self._nav_cancel_timeout_s:.1f}s"
            )
            self._event(
                DiagnosticStatus.ERROR,
                "ROUTE_CANCEL_TIMEOUT",
                response.error,
            )
            return response
        try:
            result = cancel_future.result()
            if result is None or not result.ok:
                raise RuntimeError(
                    "empty cancellation response"
                    if result is None
                    else result.error
                )
        except Exception as exc:
            response.ok = False
            response.error = f"route Nav2 cancellation failed: {exc}"
            self._event(
                DiagnosticStatus.ERROR,
                "ROUTE_CANCEL_FAILED",
                response.error,
            )
            return response

        response.ok, response.error = True, ""
        return response

    def _set_profile(self, request, response):
        target = str(request.profile).strip().lower()
        response.active_profile = self._active_profile
        if target not in ("urban", "rural"):
            response.ok, response.error = False, "profile must be 'urban' or 'rural'"
            return response
        with self._lock:
            # A terminal blocked route has no running Nav2 goal. Let the
            # operator select the profile before submitting its replacement.
            if not profile_change_allowed(self._mission.phase, self._recovery.state):
                response.ok = False
                response.error = "navigation profile cannot be changed while a mission is active"
                return response
        discovery_timeout = max(
            0.1,
            float(
                self.get_parameter(
                    "profile_coordinator_discovery_timeout_s"
                ).value
            ),
        )
        transaction_timeout = max(
            discovery_timeout,
            float(self.get_parameter("profile_transaction_timeout_s").value),
        )
        if not self._apply_profile.wait_for_service(
            timeout_sec=discovery_timeout
        ):
            response.ok, response.error = (
                False,
                "navigation profile coordinator unavailable",
            )
            return response
        try:
            future = self._apply_profile.call_async(
                SetNavigationProfile.Request(profile=target)
            )
            ready = threading.Event()
            future.add_done_callback(lambda _done: ready.set())
            if not ready.wait(transaction_timeout):
                raise TimeoutError(
                    "coordinator exceeded profile transaction contract "
                    f"({transaction_timeout:.1f}s)"
                )
            result = future.result()
            response.ok, response.error = result.ok, result.error
            response.active_profile = result.active_profile
            if result.ok:
                self._active_profile = result.active_profile
        except Exception as exc:
            response.ok, response.error = False, f"navigation profile transaction failed: {exc}"
        return response

    def _log_failed_cancel(self, future) -> None:
        try:
            result = future.result()
            if result is None or not result.ok:
                self.get_logger().error("route cancellation was rejected")
        except Exception as exc:
            self.get_logger().error(f"route cancellation failed: {exc}")

    def _log_failed_brake(self, future) -> None:
        try:
            result = future.result()
            if result is None or not result.ok:
                self.get_logger().error("route brake was rejected")
        except Exception as exc:
            self.get_logger().error(f"route brake failed: {exc}")

    def _event(self, severity: int, code: str, message: str, **details) -> None:
        self._event_id += 1
        event = NavEvent()
        event.stamp = self.get_clock().now().to_msg()
        event.severity, event.component = diagnostic_level(severity), "route_executor"
        event.code, event.message, event.event_id = code, message, self._event_id
        if code.startswith("ROUTE_BLOCKED_"):
            details.update(mission_id=self._mission.mission_id,
                           parent_patrol_id=self._mission.parent_patrol_id)
        event.details = [KeyValue(key=str(key), value=str(value))
                         for key, value in details.items()]
        self._events.publish(event)

    def _preference_points(self):
        route = self._mission.prepared
        if self._mission.phase != RoutePhase.ACTIVE or route is None or self._chunk is None:
            return ()
        preview = self._entry_preview
        accepted = self._forward_entry_reference
        if preview is not None and preview["forward_chunk"] is not None:
            return preview["forward_reference"]
        if accepted is not None and accepted[0] is self._chunk:
            return accepted[1]
        return tuple((point.map_x, point.map_y) for point in
                     preference_waypoints(route, self._chunk, self._mission.target_index))

    def _publish_preference_path(self) -> None:
        with self._lock:
            message = Path()
            message.header.frame_id = "map"
            now = self.get_clock().now()
            message.header.stamp = now.to_msg()
            points = self._preference_points()
            if (self._preference_publication is None or self._preference_publication[1] != points
                    or now.nanoseconds < self._preference_publication[0]):
                self._preference_publication = (now.nanoseconds, points)
                self._preference_ack = None
            for x, y in points:
                pose = PoseStamped()
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.orientation.w = 1.0
                message.poses.append(pose)
            self._preference_path.publish(message)

    def _publish_paths(self) -> None:
        for publisher, points in ((self._mission_path, self._mission.prepared.waypoints), (self._chunk_path, self._chunk.waypoints)):
            message = Path()
            message.header.frame_id = "map"
            message.header.stamp = self.get_clock().now().to_msg()
            for point in points:
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position.x, pose.pose.position.y = point.map_x, point.map_y
                pose.pose.orientation.w = 1.0
                message.poses.append(pose)
            publisher.publish(message)

    def _state(self, _request, response):
        with self._lock:
            mission, prepared = self._mission, self._mission.prepared
            response.ok, response.error = True, ""
            response.active = mission.phase == RoutePhase.ACTIVE
            response.paused = mission.phase == RoutePhase.PAUSED
            response.loop = bool(prepared and prepared.loop)
            response.status, response.mission_id = mission.phase.value, mission.mission_id
            response.parent_patrol_id = mission.parent_patrol_id
            response.preparation_id = self._preparation_epoch
            response.preparation_rejection = self._preparation_rejection
            response.chunk_id, response.loop_iteration = mission.chunk_id, mission.loop_iteration
            response.reached_checkpoint_count = mission.reached
            response.input_waypoint_count = 0 if prepared is None else prepared.input_count
            response.expanded_waypoint_count = 0 if prepared is None else len(prepared.waypoints)
            response.current_start_index = mission.target_index
            target_index = mission.target_index + self._target_offset
            if prepared is not None and prepared.loop and prepared.waypoints:
                target_index %= len(prepared.waypoints)
            response.current_target_index = target_index
            response.active_chunk_size = 0 if self._chunk is None else len(self._chunk.waypoints)
            response.leg_spacing_m = 0.0 if prepared is None else prepared.leg_spacing_m
            response.chunk_span_m = 0.0 if prepared is None else prepared.chunk_span_m
            response.chunk_max_waypoints = 0 if prepared is None else prepared.chunk_max_waypoints
            recovery = self._recovery.snapshot(self._steady_now())
            response.blocked_state = recovery.state.value
            response.blocked_reason_code = recovery.reason
            response.blocked_reason_text = operator_block_reason(recovery.reason) if recovery.reason else mission.pause_reason
            if (recovery.state == RecoveryState.WAITING_DATA
                    and recovery.reason in ("PLANNER_U_TURN", "PLANNER_LOOP", "MANEUVER_GEOMETRY_INVALID")):
                response.blocked_reason_text = (
                    "Robot detenido: esperando un replan sin giro en U o rulo. "
                    "La misión y sus puntos pendientes se conservan.")
            response.blocked_retry_attempt = recovery.attempt
            response.blocked_retry_max_attempts = self._recovery.max_attempts
            response.blocked_wait_remaining_s = recovery.wait_remaining_s
            action = self._action
            response.action_active = bool(action and action.state == ActionState.RUNNING)
            response.action_waypoint_index = 0 if action is None else action.waypoint_index
            response.action_type = "" if action is None or action.current is None else action.current.kind
            response.action_remaining_s = 0.0 if action is None else action.remaining_s(self._steady_now())
            response.current_checkpoint_index = mission.progress.checkpoint_index
            response.current_progress_expanded_index = mission.progress.expanded_index
            response.current_progress_ratio = mission.progress.ratio
            response.cross_track_error_m = mission.progress.cross_track_error_m
            response.distance_to_target_m = mission.progress.distance_to_target_m
            if prepared is not None:
                response.mission_lats = [point.lat for point in prepared.waypoints]
                response.mission_lons = [point.lon for point in prepared.waypoints]
                response.mission_yaws_deg = [point.yaw_deg for point in prepared.waypoints]
                response.mission_action_jsons = [point.action_json for point in prepared.waypoints]
                response.mission_waypoint_roles = [point.role for point in prepared.waypoints]
                response.mission_key_flags = [point.key for point in prepared.waypoints]
                response.mission_input_indices = [point.input_index for point in prepared.waypoints]
            if self._chunk is not None:
                response.active_lats = [point.lat for point in self._chunk.waypoints]
                response.active_lons = [point.lon for point in self._chunk.waypoints]
                response.active_yaws_deg = [point.yaw_deg for point in self._chunk.waypoints]
        return response

    @staticmethod
    def _steady_now() -> float:
        from time import monotonic
        return monotonic()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RouteExecutorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
