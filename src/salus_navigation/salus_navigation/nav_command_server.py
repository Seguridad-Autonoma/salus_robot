"""Safety arbitration and finite Nav2 goal/chunk orchestration for SALUS."""

from __future__ import annotations

import math
import signal
import threading
import time
import uuid

import rclpy
from .localization_recovery import guard_values, recovered
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from rcl_interfaces.msg import Log
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from robot_localization.srv import FromLL
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from salus_interfaces.msg import WaypointBypassPermit
from salus_interfaces.msg import CmdVelFinal, ControllerPathEvent, NavEvent, NavTelemetry, PathHealth, ProjectedKeepoutState
from salus_interfaces.srv import (
    EvaluatePathHealth, ValidateCollisionRestart,
    BrakeNav,
    CancelNavGoal,
    GetNavState,
    SetManualMode,
    SetNavGoalLL,
)
from salus_navigation.planner_failure import PlannerFailureEvidence


class SourceTimeMixin:
    """Humble normally discards the DDS publication timestamp before dispatch."""

    def _take_subscription(self, sub):
        if not getattr(sub, "include_source_time", False):
            return super()._take_subscription(sub)
        with sub.handle:
            sample = sub.handle.take_message(sub.msg_type, sub.raw)
        if sample is not None:
            message, info = sample
            source_ns = info.get("source_timestamp", 0)
            if sub.msg_type is Odometry:
                return message, source_ns, time.time_ns()
            return message, source_ns


class MotionExecutor(SourceTimeMixin, MultiThreadedExecutor):
    pass


class OdometryExecutor(SourceTimeMixin, SingleThreadedExecutor):
    pass


def clamp_brake_pct(value: int) -> int:
    return max(0, min(100, int(value)))


def diagnostic_level(value: int | bytes) -> int:
    return int.from_bytes(value, byteorder="little", signed=False) if isinstance(value, bytes) else int(value)


def _ring_contains(points, x_m: float, y_m: float) -> bool:
    inside = False
    for index, point in enumerate(points):
        previous = points[index - 1]
        if ((point.y > y_m) != (previous.y > y_m)) and (
            x_m < (previous.x - point.x) * (y_m - point.y) / (previous.y - point.y) + point.x
        ):
            inside = not inside
    return inside


def projected_keepouts_contain(message: ProjectedKeepoutState | None, x_m: float, y_m: float) -> bool:
    """Pure map-frame goal rejection policy shared with the vector layer."""
    if message is None or message.header.frame_id != "map":
        return False
    for polygon in message.polygons:
        if len(polygon.outer.points) >= 3 and _ring_contains(polygon.outer.points, x_m, y_m):
            if not any(
                len(hole.points) >= 3 and _ring_contains(hole.points, x_m, y_m)
                for hole in polygon.holes
            ):
                return True
    return False


OBSTACLE_REPLAN_REASONS = frozenset({
    "far_obstacle_observed", "far_obstacle_persistent", "path_collision", "clearance_degraded",
})


def polo_motion_limit(command, *, speed, reason):
    """Constrain only automatic commands already admitted by the arbiter."""
    if command is None or command.source != CmdVelFinal.SOURCE_AUTO or command.brake_pct:
        return command, ""
    linear = command.twist.linear.x
    if not linear:
        return command, ""
    if speed is None or not math.isfinite(speed):
        return CommandArbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100), "stale_odometry"
    moving = abs(speed) > .05
    pending = reason in OBSTACLE_REPLAN_REASONS
    if not moving and (pending or abs(linear) < 1.2):
        return CommandArbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100), "waiting_for_safe_start"
    if moving and pending and linear > .65:
        command.twist.angular.z *= .65 / linear
        command.twist.linear.x = .65
        return command, "obstacle_slowdown"
    return command, ""


class CommandArbiter:
    """Pure command policy, isolated from ROS publishers and clocks."""

    def __init__(
        self, *, manual_timeout_s: float, monitor_timeout_s: float,
        obstacle_detection_required: bool = True,
    ) -> None:
        self.manual_timeout_s = max(0.1, float(manual_timeout_s))
        self.monitor_timeout_s = max(0.1, float(monitor_timeout_s))
        self.obstacle_detection_required = bool(obstacle_detection_required)
        self.manual_enabled = False
        self.predicted_collision_latched = False
        self.manual_command: CmdVelFinal | None = None
        self.manual_stamp_s: float | None = None
        self.manual_timeout_stop_sent = False
        self.scan_stamp_s: float | None = None
        self.monitor_action = CollisionMonitorState.DO_NOTHING
        self.monitor_polygon = ""
        self.path_health_state = PathHealth.KEEP_PATH
        self.path_health_reason = "path_health_unavailable"

    def scan_is_fresh(self, now_s: float) -> bool:
        return (
            self.scan_stamp_s is not None
            and 0.0 <= now_s - self.scan_stamp_s <= self.monitor_timeout_s
        )

    def set_scan_received(self, now_s: float, *, source_age_s: float) -> None:
        # Project ROS source age onto the steady watchdog clock. Never compare
        # an epoch/sim stamp directly with time.monotonic(). Receipt alone
        # cannot renew an observation that the monitor rejects.
        self.scan_stamp_s = (
            now_s - source_age_s
            if math.isfinite(source_age_s) and source_age_s >= 0.0
            else None
        )

    def set_monitor_state(self, message: CollisionMonitorState, _now_s: float | None = None) -> None:
        self.monitor_action = int(message.action_type)
        self.monitor_polygon = str(message.polygon_name)

    def set_path_health(self, message: PathHealth) -> None:
        self.path_health_state = int(message.state)
        self.path_health_reason = str(message.reason)

    def set_manual_mode(self, enabled: bool) -> None:
        self.manual_enabled = bool(enabled)
        self.manual_timeout_stop_sent = False
        if not self.manual_enabled:
            self.manual_command = None
            self.manual_stamp_s = None

    def accept_manual(self, message: CmdVelFinal, now_s: float) -> CmdVelFinal | None:
        if not self.manual_enabled:
            return None
        self.manual_command = self.command(message.twist.linear.x, message.twist.angular.z, message.brake_pct, CmdVelFinal.SOURCE_MANUAL)
        self.manual_stamp_s = now_s
        self.manual_timeout_stop_sent = False
        return self.manual_command

    def latch_predicted_collision(self) -> bool:
        if self.manual_enabled or self.predicted_collision_latched:
            return False
        self.predicted_collision_latched = True
        return True

    def collision_hold_output(self) -> CmdVelFinal | None:
        if self.predicted_collision_latched and not self.manual_enabled:
            return self.stop(CmdVelFinal.SOURCE_SAFETY, 100)
        return None

    def automatic_output(self, message: Twist, now_s: float) -> tuple[CmdVelFinal | None, str]:
        if self.manual_enabled:
            return None, "manual_enabled"
        hold = self.collision_hold_output()
        if hold is not None:
            return hold, "predicted_collision_latched"
        if self.obstacle_detection_required and not self.scan_is_fresh(now_s):
            return self.stop(CmdVelFinal.SOURCE_SAFETY), "scan_stale"
        if self.path_health_state == PathHealth.STOP_AND_WAIT:
            return self.stop(CmdVelFinal.SOURCE_SAFETY,
                             100 if self.path_health_reason.startswith("maneuver:") else 0), "path_health_stop"
        if self.monitor_action == CollisionMonitorState.STOP:
            return self.stop(CmdVelFinal.SOURCE_SAFETY), "collision_stop"
        return self.command(message.linear.x, message.angular.z, 0, CmdVelFinal.SOURCE_AUTO), "auto"

    def manual_watchdog_output(self, now_s: float) -> CmdVelFinal | None:
        if not self.manual_enabled or self.manual_stamp_s is None:
            return None
        if now_s - self.manual_stamp_s <= self.manual_timeout_s or self.manual_timeout_stop_sent:
            return None
        self.manual_timeout_stop_sent = True
        # A watchdog zero must never look like the operator released the brake.
        braking = self.manual_command is not None and self.manual_command.brake_pct > 0
        return self.stop(CmdVelFinal.SOURCE_SAFETY, 100 if braking else 0)

    @staticmethod
    def command(linear_x: float, angular_z: float, brake_pct: int, source: int) -> CmdVelFinal:
        message = CmdVelFinal()
        message.twist.linear.x = float(linear_x)
        message.twist.angular.z = float(angular_z)
        message.brake_pct = clamp_brake_pct(brake_pct)
        message.source = int(source)
        return message

    @classmethod
    def stop(cls, source: int, brake_pct: int = 0) -> CmdVelFinal:
        return cls.command(0.0, 0.0, brake_pct, source)


class NavCommandServer(Node):
    """ROS boundary for safety arbitration and the migrated Nav2 goal API."""

    def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
        # Humble's TimeSource creates /clock in the default group during Node
        # initialization. Let it progress alongside command callbacks, just
        # like the independent odometry receiver and the steady watchdog.
        if msg_type is ClockMessage and topic == "/clock" and kwargs.get("callback_group") is None:
            kwargs["callback_group"] = MutuallyExclusiveCallbackGroup()
        return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)

    def __init__(self) -> None:
        super().__init__("nav_command_server")
        for name, value in {
            "cmd_vel_safe_topic": "/cmd_vel_safe", "teleop_cmd_topic": "/cmd_vel_teleop",
            "cmd_vel_final_topic": "/cmd_vel_final", "collision_monitor_state_topic": "/collision_monitor_state",
            "safety_scan_topic": "/scan_clean", "gps_topic": "/gps/fix",
            "path_health_topic": "/path_health",
            "obstacle_detection_required": True,
            "optional_prefix_bt": "",
            "sim_rolling_bt": "",
            "real_rolling_horizon": False,
            "sim_motion_guard": False,
            "experimental_collision_hold": False,
            "experimental_path_brake": False,
            "experimental_collision_restart": True,
            "manual_cmd_timeout_s": 0.4, "collision_monitor_timeout_s": 1.0,
            "manual_watchdog_hz": 10.0, "nav_telemetry_hz": 5.0, "brake_hold_publish_hz": 10.0,
            "telemetry_topic": "/nav_command_server/telemetry", "event_topic": "/nav_command_server/events",
            "set_goal_service": "/nav_command_server/set_goal_ll", "cancel_goal_service": "/nav_command_server/cancel_goal",
            "brake_service": "/nav_command_server/brake", "set_manual_mode_service": "/nav_command_server/set_manual_mode",
            "get_state_service": "/nav_command_server/get_state", "fromll_service": "/fromLL",
            "fromll_service_fallback": "/navsat_transform/fromLL", "fromll_timeout_s": 2.0,
            "cancel_result_timeout_s": 12.0,
            "navigate_action": "/navigate_to_pose",
            "navigate_through_poses_action": "/navigate_through_poses",
            "rviz_goal_topic": "/goal_pose",
        }.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self._lock = threading.Lock()
        self._remote_link_paused = False
        self._localization_paused = False
        self._localization_fault_active = False
        self._localization_cleared_ns = -1
        self._arbiter = CommandArbiter(
            manual_timeout_s=float(p("manual_cmd_timeout_s")),
            monitor_timeout_s=float(p("collision_monitor_timeout_s")),
            obstacle_detection_required=bool(p("obstacle_detection_required")),
        )
        self._experimental_collision_hold = bool(p("experimental_collision_hold"))
        simulated = bool(p("use_sim_time"))
        self._odom_stop_event = "SIM_ODOM_STOP" if simulated else "ROLLING_ODOM_STOP"
        real_rolling = not simulated and p("real_rolling_horizon")
        if real_rolling and not (
                self._experimental_collision_hold and p("obstacle_detection_required")):
            raise ValueError("real rolling horizon requires collision hold and obstacle detection")
        self._motion_guard = bool(real_rolling or (simulated and (
            p("sim_motion_guard") or p("sim_rolling_bt"))))
        self._path_brake_enabled = bool(real_rolling and p("experimental_path_brake"))
        self._real_rolling = real_rolling
        self._safe_after_ns = 0
        self._safe_source_ns = 0
        self._path_brake_ns = 0
        self._motion_armed = False
        self._near_obstacle = False
        self._polo_motion = bool(self._experimental_collision_hold and (
            p("optional_prefix_bt") or self._motion_guard))
        self._slow_replan_pub = None
        if self._polo_motion and self.declare_parameter("polo_replan", False).value:
            from builtin_interfaces.msg import Time
            self._slow_replan_pub = self.create_publisher(Time, "/polo/slow_replan", 1)
        self._motion_state = ""
        self._experimental_collision_restart = bool(p("experimental_collision_restart"))
        self._collision_event = None
        self._waypoint_hold_id = ""
        self._waypoint_permit = None
        self._hold_goal_epoch = None
        self._restart_wait_reason = ""
        self._restart_permission = None
        self._restart_pending = None
        self._odom_lock = threading.Lock()
        self._restart_odometry = None
        self._odom_received_ns = None
        self._odom_source_ns = self._odom_entry_ns = 0
        self._odom_waiting = self._odom_followup = None
        self._odom_receiver = None
        self._odom_executor = None
        self._odom_worker = None
        self._restart_scan_stamp_ns = 0
        self._restart_plan_sequence = 0
        self._last_safe: Twist | None = None
        self._last_safe_stamp_s: float | None = None
        self._last_fix: NavSatFix | None = None
        self._projected_keepouts: ProjectedKeepoutState | None = None
        self._last_fix_stamp_s: float | None = None
        self._event_id = 0
        self._failure_code = ""
        self._failure_component = ""
        self._navigation_failure_code = ""
        self._navigation_failure_component = ""
        self._planner_failure = PlannerFailureEvidence()
        self._brake_cancel: threading.Event | None = None
        self._brake_until = 0.0
        self._cancelled_epoch: int | None = None
        self._goal_epoch = 0
        self._goal_pending = False
        self._goal_handle = None
        self._goal_cancel_requested = False
        self._goal_cancel_reason = ""
        self._goal_terminal_event = threading.Event()
        self._goal_terminal_event.set()
        self._goal_result_status = GoalStatus.STATUS_UNKNOWN
        self._goal_result_text = "idle"
        # Stable id of the NavEvent that established the current terminal
        # result. Unrelated events must never advance this value.
        self._goal_result_event_id = 0
        self._suppress_success_brake = False
        self._active_action = "none"

        self._final_pub = self.create_publisher(CmdVelFinal, str(p("cmd_vel_final_topic")), 10)
        self._telemetry_pub = self.create_publisher(NavTelemetry, str(p("telemetry_topic")), 10)
        self._event_pub = self.create_publisher(NavEvent, str(p("event_topic")), 10)
        if real_rolling:
            self._subscribe_safe_velocity(str(p("cmd_vel_safe_topic")))
        else:
            self._motion_input(Twist, str(p("cmd_vel_safe_topic")), self._on_safe, 10)
        self.create_subscription(CmdVelFinal, str(p("teleop_cmd_topic")), self._on_teleop, 10)
        self.create_subscription(CollisionMonitorState, str(p("collision_monitor_state_topic")), self._on_monitor_state, 10)
        self._motion_input(LaserScan, str(p("safety_scan_topic")), self._on_scan, qos_profile_sensor_data)
        self._motion_input(NavSatFix, str(p("gps_topic")), self._on_gps, qos_profile_sensor_data)
        self.create_subscription(PathHealth, str(p("path_health_topic")), self._on_path_health, 10)
        self.create_subscription(Log, "/rosout", self._on_rosout, 10)
        if self._experimental_collision_hold:
            self.create_subscription(ControllerPathEvent, "/controller_server/path_events",
                                     self._on_controller_path_event, 10)
        self.create_subscription(PoseStamped, str(p("rviz_goal_topic")), self._on_rviz_goal, 10)
        self._service_group = MutuallyExclusiveCallbackGroup()
        self._client_group = ReentrantCallbackGroup()
        self._path_guard_client = self.create_client(
            EvaluatePathHealth, "/path_health/evaluate", callback_group=self._client_group)
        if self._experimental_collision_hold:
            self.create_service(
                Trigger, "/nav_command_server/hold_for_waypoint_bypass",
                self._on_hold_for_waypoint_bypass, callback_group=self._service_group,
            )
            self.create_service(
                Trigger, "/nav_command_server/hold_for_early_bypass",
                self._on_early_hold, callback_group=self._service_group)
            self.create_subscription(
                WaypointBypassPermit, "/route_executor/bypass_permit",
                self._on_waypoint_permit, 1)
            self._restart_client = self.create_client(
                ValidateCollisionRestart, "/path_health/validate_collision_restart",
                callback_group=self._client_group,
            )
        if self._experimental_collision_hold or self._motion_guard:
            self._subscribe_odometry()
        keepout_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            ProjectedKeepoutState,
            "/zones_manager/projected_keepouts",
            self._on_projected_keepouts,
            keepout_qos,
        )
        self.create_subscription(
            Bool, "/salus/remote_link_pause_due", self._on_remote_link_pause, keepout_qos,
        )
        self.create_subscription(
            Bool, "/localization/gnss_guard/pause_due", self._on_localization_pause, keepout_qos,
        )
        self.create_subscription(DiagnosticArray, "/localization/gnss_guard/status",
                                 self._on_guard_status, 1)
        self.create_service(
            Trigger, "/nav_command_server/release_remote_link_pause",
            self._release_remote_link_pause, callback_group=self._service_group,
        )
        self.create_service(
            Trigger, "/nav_command_server/release_localization_pause",
            self._release_localization_pause, callback_group=self._service_group,
        )
        self.create_service(BrakeNav, str(p("brake_service")), self._on_brake, callback_group=self._service_group)
        self.create_service(SetManualMode, str(p("set_manual_mode_service")), self._on_set_manual_mode, callback_group=self._service_group)
        self.create_service(GetNavState, str(p("get_state_service")), self._on_get_state, callback_group=self._service_group)
        self.create_service(SetNavGoalLL, str(p("set_goal_service")), self._on_set_goal, callback_group=self._service_group)
        rolling_bt = p("sim_rolling_bt") if simulated else ""
        rolling_service = "/nav_command_server/sim_rolling_goal_ll"
        if real_rolling:
            from pathlib import Path
            from ament_index_python.packages import get_package_share_directory
            tree = Path(get_package_share_directory("salus_navigation")) / "config/navigation_rolling.xml"
            if not tree.is_file():
                raise RuntimeError("rolling navigation tree missing")
            rolling_bt = str(tree)
            rolling_service = "/nav_command_server/rolling_goal_ll"
        if rolling_bt:
            # Never send an extended itinerary to the stock tree.
            self.create_service(
                SetNavGoalLL, rolling_service,
                lambda req, res: self._on_set_goal(req, res, rolling_bt=rolling_bt),
                callback_group=self._service_group)
        self.create_service(CancelNavGoal, str(p("cancel_goal_service")), self._on_cancel_goal, callback_group=self._service_group)
        self._fromll_clients = [
            self.create_client(FromLL, str(p("fromll_service")), callback_group=self._client_group),
            self.create_client(FromLL, str(p("fromll_service_fallback")), callback_group=self._client_group),
        ]
        self._fromll_timeout_s = max(0.1, float(p("fromll_timeout_s")))
        self._cancel_result_timeout_s = max(0.1, float(p("cancel_result_timeout_s")))
        self._navigate_client = ActionClient(self, NavigateToPose, str(p("navigate_action")), callback_group=self._client_group)
        self._navigate_through_poses_client = ActionClient(
            self,
            NavigateThroughPoses,
            str(p("navigate_through_poses_action")),
            callback_group=self._client_group,
        )
        if self._motion_guard:
            self._start_motion_timer()
        self.create_timer(1.0 / max(1.0, float(p("manual_watchdog_hz"))), self._manual_watchdog)
        if self._experimental_collision_hold:
            self._early_restart_timer = self.create_timer(
                .01, self._check_early_restart, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self._early_restart_timer.cancel()
            self.create_timer(
                1.0 / max(1.0, float(p("brake_hold_publish_hz"))),
                self._publish_collision_hold, clock=Clock(clock_type=ClockType.STEADY_TIME),
            )
        self.create_timer(1.0 / max(1.0, float(p("nav_telemetry_hz"))), self._publish_telemetry)
        self._brake_hold_hz = max(1.0, float(p("brake_hold_publish_hz")))
        self.get_logger().info("nav command server ready: safe/manual commands and LL route chunks")

    def _subscribe_safe_velocity(self, topic):
        def receive(sample):
            # A stock Humble executor cannot supply evidence for a restart.
            if isinstance(sample, tuple):
                self._on_safe(*sample)
            else:
                self._on_safe(sample)

        sub = self.create_subscription(Twist, topic, receive, 10)
        sub.include_source_time = True

    def _motion_input(self, msg_type, topic, callback, qos):
        self.create_subscription(msg_type, topic, callback, qos)

    def _subscribe_odometry(self):
        # Keep the arbitration node's remaps, without inheriting its node name.
        owner = self
        topic = "/odometry/local"
        if self._polo_motion or self._motion_guard:
            topic = self.resolve_topic_name(topic)
            self._odom_receiver = Node(
                "polo_odometry_receiver", namespace=self.get_namespace(),
                context=self.context, use_global_arguments=False,
                start_parameter_services=False, enable_rosout=False)
            owner = self._odom_receiver
        self._odometry_group = MutuallyExclusiveCallbackGroup()
        def receive(sample):
            if isinstance(sample, tuple):
                self._on_restart_odometry(*sample)
            else:
                self._on_restart_odometry(sample)

        sub = owner.create_subscription(
            Odometry, topic, receive,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self._odometry_group,
        )
        sub.include_source_time = self._real_rolling

    def _start_motion_timer(self):
        self.create_timer(.02, self._watch_motion, callback_group=MutuallyExclusiveCallbackGroup(),
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _now_s(self) -> float:
        return time.monotonic()

    def _on_remote_link_pause(self, message: Bool) -> None:
        with self._lock:
            if not message.data or self._remote_link_paused:
                return
            self._remote_link_paused = True
        self._cancel_goal("remote link timeout", apply_brake=False)
        self._event(DiagnosticStatus.WARN, "REMOTE_LINK_PAUSED", "remote link timeout")

    def _release_remote_link_pause(self, _request, response):
        with self._lock:
            if self._goal_active_locked() or self._arbiter.manual_enabled:
                response.message = "Previous goal or manual control still active"
                return response
            self._remote_link_paused = False
            response.success = True
            return response

    def _on_localization_pause(self, message: Bool) -> None:
        with self._lock:
            previous = self._localization_paused
            if self._localization_fault_active and not message.data:
                self._localization_cleared_ns = self.get_clock().now().nanoseconds
            self._localization_fault_active = bool(message.data)
            if message.data:
                self._localization_paused = True
                self._restart_permission = self._waypoint_permit = None
            if message.data and not previous:
                self._publish(self._arbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100))
        if message.data and not previous:
            self._cancel_goal("GNSS localization discrepancy", apply_brake=False, block_idle=True)
            self._event(DiagnosticStatus.ERROR, "LOCALIZATION_PAUSED", "GNSS localization discrepancy")

    def _on_guard_status(self, message):
        with self._lock:
            if not self._localization_paused or self._localization_fault_active:
                return
            stamp = message.header.stamp
            if (recovered(guard_values(message), stamp.sec * 10**9 + stamp.nanosec,
                          self._localization_cleared_ns, self.get_clock().now().nanoseconds)
                    and not self._goal_active_locked() and not self._arbiter.manual_enabled):
                self._localization_paused = False

    def _release_localization_pause(self, _request, response):
        with self._lock:
            if self._localization_fault_active or self._goal_active_locked() or self._arbiter.manual_enabled:
                response.message = "Localization fault, previous goal or manual control is active"
                return response
            self._localization_paused = False
            response.success = True
            response.message = "Localization hold released; no mission was resumed"
            return response

    def _clearance_brake_source(self):
        # Only the path evaluation and already-admitted automatic Twist may
        # request service braking. Independent safety events always win.
        if (getattr(self, "_path_brake_enabled", False)
                and self._motion_armed and self._goal_active_locked()
                and not self._goal_cancel_requested
                and self._arbiter.path_health_state == PathHealth.REPLAN
                and self._arbiter.path_health_reason == "clearance_degraded"
                and not self._arbiter.predicted_collision_latched
                and self._arbiter.monitor_action != CollisionMonitorState.STOP
                and not self._remote_link_paused and not self._localization_paused
                and not self._auto_blocked_locked(self._now_s())
                and self._arbiter.scan_is_fresh(self._now_s())
                and self._motion_odom_fault() is None):
            return CmdVelFinal.SOURCE_PATH_BRAKE
        return CmdVelFinal.SOURCE_SAFETY

    def _publish(self, command: CmdVelFinal, *, watchdog_fault=None) -> None:
        fault = watchdog_fault
        if ((getattr(self, "_remote_link_paused", False) or getattr(self, "_localization_paused", False))
                and command.source == CmdVelFinal.SOURCE_AUTO):
            command = CommandArbiter.stop(CmdVelFinal.SOURCE_AUTO, command.brake_pct)
        if getattr(self, "_motion_guard", False):
            # Include restart commands. A stale sample cannot authorize motion
            # even when the controller has already cleared its collision latch.
            if command.source == CmdVelFinal.SOURCE_MANUAL or self._arbiter.manual_enabled:
                self._motion_armed = False
            elif self._near_obstacle:
                # FollowPath cancellation can leave positive Twist samples in flight.
                source = CmdVelFinal.SOURCE_SAFETY
                if (fault is None and command.source in (
                        CmdVelFinal.SOURCE_AUTO, CmdVelFinal.SOURCE_PATH_BRAKE)):
                    source = self._clearance_brake_source()
                command = CommandArbiter.stop(source, 100)
            else:
                moving = command.source == CmdVelFinal.SOURCE_AUTO and bool(command.twist.linear.x)
                if fault is None and (moving or self._motion_armed):
                    fault = self._motion_odom_fault()
                if fault is not None:
                    # Even a zero Twist must not momentarily release a stale brake.
                    self._motion_armed = True
                    command = CommandArbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100)
                else:
                    self._motion_armed = moving
        if command.source == CmdVelFinal.SOURCE_PATH_BRAKE:
            # A subsequent brake invalidates even a delayed, previously valid restart.
            self._path_brake_ns = command.path_brake_ns = time.time_ns()
        self._final_pub.publish(command)

        if fault is not None:
            # Report only after publication. Keep ROS stamp drift distinct
            # from missing data and the steady watchdog distinct from Twist.
            self.get_logger().warning(
                f"{self._odom_stop_event} goal={self._goal_epoch} watchdog={watchdog_fault is not None} "
                f"{fault}", throttle_duration_sec=0.5)

    def _motion_odom_fault(self):
        with self._odom_lock:
            odom = self._restart_odometry
            if self._real_rolling:
                source, entry, received = self._odom_source_ns, self._odom_entry_ns, self._odom_received_ns
        if odom is None:
            return "missing"
        if not math.isfinite(odom.twist.twist.linear.x):
            return "nonfinite"
        now = self.get_clock().now().nanoseconds
        age = now - self._stamp_ns(odom.header.stamp)
        if 0 <= age <= 250_000_000:
            return None
        fault = f"ros_ns={now} age_ns={age}"
        if self._real_rolling and age > 250_000_000:
            fault += (f" stamp_ns={now-age} dds_ns={source} entry_ns={entry}"
                      f" callback_ns={received}")
            with self._odom_lock:
                if self._odom_waiting is None and self._odom_followup is None:
                    if self._restart_odometry is odom:
                        self._odom_waiting = now
                    else:
                        # The reader advanced between snapshot and decision.
                        self._odom_followup = (now, self._restart_odometry, self._odom_source_ns,
                                               self._odom_entry_ns, self._odom_received_ns)
        return fault

    def _watch_motion(self):
        """Stop on loss of odometry even if safe Twist callbacks also cease."""
        with self._lock:
            if self._arbiter.manual_enabled:
                self._motion_armed = False
            if self._motion_armed:
                fault = self._motion_odom_fault()
                if fault is not None:
                    self._publish(CommandArbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100),
                                  watchdog_fault=fault)

    def _event(self, severity: int, code: str, message: str, **details: str) -> int:
        self._event_id += 1
        event = NavEvent()
        event.stamp = self.get_clock().now().to_msg()
        event.severity = diagnostic_level(severity)
        event.component = "nav_command_server"
        event.code, event.message, event.event_id = code, message, self._event_id
        event.details = [KeyValue(key=str(key), value=str(value)) for key, value in details.items()]
        self._event_pub.publish(event)
        return int(event.event_id)

    def _on_monitor_state(self, message: CollisionMonitorState) -> None:
        with self._lock:
            self._arbiter.set_monitor_state(message)

    def _on_scan(self, message: LaserScan) -> None:
        with self._lock:
            stamp = message.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            source_age_s = (
                (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
                if stamp_ns > 0 else math.inf
            )
            self._restart_scan_stamp_ns = stamp_ns
            self._arbiter.set_scan_received(
                self._now_s(), source_age_s=source_age_s
            )

    def _on_gps(self, message: NavSatFix) -> None:
        if math.isfinite(message.latitude) and math.isfinite(message.longitude):
            with self._lock:
                self._last_fix, self._last_fix_stamp_s = message, self._now_s()

    def _on_path_health(self, message: PathHealth) -> None:
        with self._lock:
            self._arbiter.set_path_health(message)
            if getattr(self, "_motion_guard", False):
                if message.state == PathHealth.KEEP_PATH:
                    if self._near_obstacle and self._real_rolling:
                        self._safe_after_ns = time.time_ns()
                    self._near_obstacle = False
                elif (message.state == PathHealth.REPLAN
                      and message.reason in ("clearance_degraded", "path_collision")):
                    self._near_obstacle = True
                if self._near_obstacle and not self._arbiter.manual_enabled:
                    # Classify in _publish under the same lock, after dispatch checks.
                    candidate = (CmdVelFinal.SOURCE_PATH_BRAKE
                                 if getattr(self, "_path_brake_enabled", False)
                                 else CmdVelFinal.SOURCE_SAFETY)
                    self._publish(self._arbiter.stop(candidate, 100))
                    return
            stop = (message.state == PathHealth.STOP_AND_WAIT
                    and not self._arbiter.manual_enabled)
            if stop:
                # Publish within the mode lock so a takeover cannot interleave
                # between deciding on an automatic stop and publishing it.
                self._publish(self._arbiter.collision_hold_output() or self._arbiter.stop(
                    CmdVelFinal.SOURCE_SAFETY, 100 if message.reason.startswith("maneuver:") else 0))

    def _early_restart_active_locked(self):
        return (self._waypoint_hold_id.startswith("early-")
                and self._hold_goal_epoch == self._goal_epoch
                and not self._goal_cancel_requested and self._goal_active_locked()
                and not self._arbiter.manual_enabled)

    def _check_early_restart(self):
        # A validated preview belongs to one curvature. The next controller
        # sample may already describe a different arc. Consume only the latest
        # matching safe sample from this request, for at most one control cycle.
        with self._lock:
            # A queued tick can outlive a cancellation or a release via _on_safe.
            if not self._early_restart_active_locked():
                self._early_restart_timer.cancel()
                return
            self._collect_restart_validation_locked()
            now = self._now_s()
            if (self._restart_permission is None or self._last_safe is None
                    or self._last_safe_stamp_s is None
                    or self._last_safe_stamp_s < self._restart_permission[1]
                    or not 0 <= now - self._last_safe_stamp_s < .05
                    or self._arbiter.path_health_reason in OBSTACLE_REPLAN_REASONS):
                return
            if self._try_restart_locked(self._last_safe, now):
                self._report_restart_locked()

    def _report_restart_locked(self):
        self._event(DiagnosticStatus.OK, "COLLISION_HOLD_RELEASED",
                    "restart authorized at 1.2 m/s", waypoint_hold_id=self._waypoint_hold_id)
        self._waypoint_hold_id = ""

    def _publish_collision_hold(self) -> None:
        with self._lock:
            self._collect_restart_validation_locked()
            command = self._arbiter.collision_hold_output()
            if command is not None:
                self._publish(command)

    def _on_rosout(self, message: Log) -> None:
        with self._lock:
            if self._goal_active_locked():
                self._planner_failure.observe_log(
                    name=message.name, message=message.msg, now_s=time.monotonic())

    @staticmethod
    def _stamp_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def _on_early_hold(self, request, response):
        return self._on_hold_for_waypoint_bypass(request, response, guarded=True)

    def _on_waypoint_permit(self, permit):
        with self._lock:
            if permit.hold_id == self._waypoint_hold_id and permit.hold_id.startswith("early-"):
                self._waypoint_permit = (permit, self._now_s())

    def _permit_block(self, now_ns, now_s):
        if not self._waypoint_hold_id.startswith("early-"):
            return ""
        if self._hold_goal_epoch != self._goal_epoch:
            return "goal_changed"
        if self._waypoint_permit is None:
            return "awaiting_route_permit"
        permit, received = self._waypoint_permit
        stamp = self._stamp_ns(permit.stamp)
        if (permit.hold_id != self._waypoint_hold_id or not 0 <= now_s - received < .1
                or not 0 <= now_ns - stamp < 100_000_000):
            return "stale_route_permit"
        if permit.reason or now_ns >= self._stamp_ns(permit.valid_until):
            return permit.reason or "expired_route_permit"
        return ""

    def _restart_wait(self, reason):
        if self._waypoint_hold_id and self._restart_wait_reason != reason:
            self._restart_wait_reason = reason
            self.get_logger().info(
                f"BYPASS_RESTART hold={self._waypoint_hold_id} reason={reason} "
                f"sequence={self._restart_plan_sequence} ros_ns={self.get_clock().now().nanoseconds}")
        return False

    def _on_hold_for_waypoint_bypass(self, _request, response, *, guarded=False):
        """Arm the existing restart gate after the obstructed goal is terminal."""
        with self._lock:
            if self._arbiter.manual_enabled or self._goal_active_locked():
                response.message = "waypoint bypass requires autonomous mode and a terminal goal"
                return response
            self._collision_event = ControllerPathEvent(
                stamp=self.get_clock().now().to_msg(), plan_sequence=self._restart_plan_sequence,
            )
            self._restart_permission = None
            self._arbiter.latch_predicted_collision()
            self._publish(self._arbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100))
            self._waypoint_hold_id = ("early-" + uuid.uuid4().hex if guarded
                                      else str(self._stamp_ns(self._collision_event.stamp)))
            self._hold_goal_epoch = self._goal_epoch + 1 if guarded else None
            self._waypoint_permit = None
            self._restart_wait_reason = ""
            response.success = True
            response.message = self._waypoint_hold_id
        return response

    def start_odometry_receiver(self):
        if self._odom_receiver is None or self._odom_worker is not None:
            return
        executor = OdometryExecutor(context=self.context)
        executor.add_node(self._odom_receiver)
        self._odom_executor = executor

        def receive():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass

        self._odom_worker = threading.Thread(target=receive, name="polo_odom")
        self._odom_worker.start()

    def destroy_node(self):
        if self._odom_executor is not None:
            self._odom_executor.shutdown()
            self._odom_worker.join()
        if self._odom_receiver is not None:
            self._odom_receiver.destroy_node()
        return super().destroy_node()

    def _on_restart_odometry(self, message, source_ns=0, entry_ns=0):
        # Only swap the reference. No logging, services or arbitration under this lock.
        received_ns = self.get_clock().now().nanoseconds
        with self._odom_lock:
            self._restart_odometry = message
            self._odom_received_ns = received_ns
            self._odom_source_ns, self._odom_entry_ns = source_ns, entry_ns
            if getattr(self, "_odom_waiting", None) is not None:
                self._odom_followup = (self._odom_waiting, message, source_ns, entry_ns, received_ns)
                self._odom_waiting = None

    def _latest_odometry(self):
        with self._odom_lock:
            return self._restart_odometry

    def _on_controller_path_event(self, message: ControllerPathEvent) -> None:
        with self._lock:
            if not self._goal_active_locked() or self._arbiter.manual_enabled:
                return
            if message.kind == ControllerPathEvent.PLAN_RECEIVED:
                self._restart_plan_sequence = message.plan_sequence
                self._restart_permission = None
                return
            if message.kind == ControllerPathEvent.COMMAND_PREVIEW:
                if self._experimental_collision_restart:
                    self._request_restart_validation_locked(message)
                return
            if message.kind != ControllerPathEvent.COLLISION_PREDICTED:
                return
            self._collision_event = message
            self._restart_permission = None
            first = self._arbiter.latch_predicted_collision()
            self._publish(self._arbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100))
        if first:
            self._event(DiagnosticStatus.ERROR, "PREDICTED_COLLISION_LATCHED",
                        "active brake held after controller predicted a collision",
                        plan_sequence=message.plan_sequence)

    def _request_restart_validation_locked(self, message):
        collision = self._collision_event
        now_ns = self.get_clock().now().nanoseconds
        if (not self._arbiter.predicted_collision_latched or collision is None
                or message.plan_sequence != self._restart_plan_sequence
                or message.plan_sequence <= collision.plan_sequence
                or self._stamp_ns(message.path_header.stamp) <= self._stamp_ns(collision.stamp)
                or not 0 <= now_ns - self._stamp_ns(message.stamp) <= 200_000_000
                or not math.isfinite(message.curvature)
                or not self._restart_client.service_is_ready()):
            return
        if self._restart_pending is not None:
            if self._now_s() - self._restart_pending[1] <= .25:
                return
            self._restart_client.remove_pending_request(self._restart_pending[0])
            self._restart_pending = None
        request = ValidateCollisionRestart.Request(
            path_header=message.path_header, pose_count=message.pose_count,
            blocked_at=collision.stamp, curvature=message.curvature,
        )
        started = self._now_s()
        future = self._restart_client.call_async(request)
        self._restart_pending = (future, started)
        # Consume the completed future from the existing steady timer. That
        # keeps callback and command publication ordering under the same lock.
        self._restart_request = (message, collision, self._goal_epoch)
        # Hold the 10 ms cadence across consecutive previews. Repeated resets
        # would postpone a tick while a matching command is still fresh.
        if self._early_restart_active_locked() and self._early_restart_timer.is_canceled():
            self._early_restart_timer.reset()

    def _collect_restart_validation_locked(self):
        if self._restart_pending is None:
            return
        future, started = self._restart_pending
        if not future.done():
            return
        self._restart_pending = None
        preview, collision, goal_epoch = self._restart_request
        if (self._now_s() - started > .25 or future.cancelled() or future.exception() is not None
                or collision is not self._collision_event or goal_epoch != self._goal_epoch
                or preview.plan_sequence != self._restart_plan_sequence
                or self._arbiter.manual_enabled or self._goal_cancel_requested
                or not self._goal_active_locked() or not future.result().clear):
            return
        if getattr(self, "_real_rolling", False):
            self._safe_after_ns = time.time_ns()
        self._restart_permission = (
            preview.curvature, started, goal_epoch, self._stamp_ns(future.result().valid_until),
        )

    def _auto_blocked_locked(self, now_s):
        return self._cancelled_epoch is not None or now_s < self._brake_until

    def _try_restart_locked(self, message, now_s):
        if self._auto_blocked_locked(now_s):
            return False
        if getattr(self, "_localization_paused", False):
            return self._restart_wait("localization_pause")
        permission = self._restart_permission
        odom = self._latest_odometry()
        if permission is None:
            return self._restart_wait("awaiting_arc_validation")
        if (getattr(self, "_real_rolling", False)
                and not self._fresh_after_release(self._safe_source_ns)):
            return self._restart_wait("awaiting_new_command")
        if (odom is None or self._collision_event is None
                or self._restart_scan_stamp_ns <= self._stamp_ns(self._collision_event.stamp)
                or not self._arbiter.predicted_collision_latched
                or self._arbiter.manual_enabled or self._goal_cancel_requested
                or not self._goal_active_locked() or not self._arbiter.scan_is_fresh(now_s)
                or self._arbiter.monitor_action == CollisionMonitorState.STOP
                or self._arbiter.path_health_state != PathHealth.KEEP_PATH
                or not math.isfinite(message.linear.x)
                or not math.isfinite(message.angular.z)):
            return self._restart_wait("motion_or_safety_gate")
        if message.linear.x < 1.2:
            return self._restart_wait("restart_below_minimum")
        curvature, started, goal_epoch, expiry_ns = permission
        now_ns = self.get_clock().now().nanoseconds
        age_ns = now_ns - self._stamp_ns(odom.header.stamp)
        if (goal_epoch != self._goal_epoch or not 0 <= now_s - started <= .25
                or now_ns >= expiry_ns):
            return self._restart_wait("expired_arc")
        if not 0 <= age_ns <= 250_000_000 or not abs(odom.twist.twist.linear.x) <= .05:
            return self._restart_wait("odometry_or_motion")
        if not abs(message.angular.z / message.linear.x - curvature) <= 1e-6:
            return self._restart_wait("changed_curvature")
        block = self._permit_block(now_ns, now_s)
        if block:
            return self._restart_wait(block)
        self._restart_permission = None
        self._waypoint_permit = None
        self._arbiter.predicted_collision_latched = False
        self._publish(self._arbiter.command(1.2, 1.2 * curvature, 0, CmdVelFinal.SOURCE_AUTO))
        return True

    def _on_projected_keepouts(self, message: ProjectedKeepoutState) -> None:
        with self._lock:
            self._projected_keepouts = message

    def _goal_in_keepout(self, x_m: float, y_m: float) -> bool:
        with self._lock:
            keepouts = self._projected_keepouts
        return projected_keepouts_contain(keepouts, x_m, y_m)

    def _fresh_after_release(self, source_ns):
        now_ns = time.time_ns()
        return (0 < self._safe_after_ns < source_ns <= now_ns
                and now_ns - source_ns <= 250_000_000)

    def _on_safe(self, message: Twist, source_ns: int = 0) -> None:
        with self._lock:
            now_s = self._now_s()
            # A Twist carries no goal identity. Never cache or replay samples
            # received during cancellation, including the gap after its result.
            if self._auto_blocked_locked(now_s):
                return
            if (getattr(self, "_safe_after_ns", 0) and message.linear.x
                    and not self._near_obstacle and not self._fresh_after_release(source_ns)):
                return
            self._safe_source_ns = source_ns
            self._last_safe, self._last_safe_stamp_s = message, now_s
            polo = getattr(self, "_polo_motion", False)
            pending = polo and self._arbiter.path_health_reason in OBSTACLE_REPLAN_REASONS
            if (self._experimental_collision_hold and not pending
                    and self._try_restart_locked(message, now_s)):
                self._report_restart_locked()
                return
            command, reason = self._arbiter.automatic_output(message, now_s)
            if polo:
                with self._odom_lock:
                    odom = self._restart_odometry
                    received_ns = self._odom_received_ns
                speed = None
                stamp_ns = callback_age_ns = held_ns = None
                age_ns = None
                if odom is not None:
                    stamp_ns = self._stamp_ns(odom.header.stamp)
                    decision_ns = self.get_clock().now().nanoseconds
                    age_ns = decision_ns - stamp_ns
                    if received_ns is not None:
                        callback_age_ns = received_ns - stamp_ns
                        held_ns = decision_ns - received_ns
                if age_ns is not None and 0 <= age_ns <= 250_000_000:
                    speed = odom.twist.twist.linear.x
                command, state = polo_motion_limit(
                    command, speed=speed, reason=self._arbiter.path_health_reason)
                if self._arbiter.predicted_collision_latched and message.linear.x < 1.2:
                    state = "restart_below_minimum"
                if state != self._motion_state:
                    # Never change the brake or manufacture a faster safe command.
                    if (state in ("waiting_for_safe_start", "restart_below_minimum")
                            and getattr(self, "_slow_replan_pub", None) is not None
                            and speed is not None and abs(speed) <= .05
                            and 0. < message.linear.x < 1.2
                            and self._arbiter.path_health_state == PathHealth.KEEP_PATH
                            and self._arbiter.monitor_action != CollisionMonitorState.STOP
                            and not pending and not self._arbiter.manual_enabled
                            and self._arbiter.scan_is_fresh(now_s)
                            and self._goal_active_locked() and not self._goal_cancel_requested):
                        self._slow_replan_pub.publish(self.get_clock().now().to_msg())
                    self._motion_state = state
                    self.get_logger().info(
                        f"POLO_MOTION state={state or 'normal'} safe={message.linear.x:.3f} "
                        f"reason={self._arbiter.path_health_reason} odom_age_ns={age_ns} "
                        f"odom_stamp_ns={stamp_ns} callback_age_ns={callback_age_ns} "
                        f"held_ns={held_ns}")
            self._failure_code, self._failure_component = (("SAFETY_SCAN_STALE", "perception") if reason == "scan_stale" else ("COLLISION_STOP", "collision_monitor") if reason == "collision_stop" else ("", ""))
            if command is not None:
                if (getattr(self, "_path_brake_ns", 0) and command.source == CmdVelFinal.SOURCE_AUTO
                        and command.twist.linear.x > 0. and not self._near_obstacle
                        and self._arbiter.path_health_state == PathHealth.KEEP_PATH
                        and self._goal_active_locked() and not self._goal_cancel_requested
                        and self._fresh_after_release(source_ns)):
                    command.path_brake_ns = self._path_brake_ns
                    command.safe_source_ns = source_ns
                self._publish(command)
        if reason == "scan_stale":
            self._event(DiagnosticStatus.ERROR, "SAFETY_SCAN_STALE", "automatic command stopped because /scan_clean is stale")
        elif reason == "path_health_stop":
            self._event(DiagnosticStatus.ERROR, "PATH_HEALTH_STOP", "automatic command stopped while global path data is unavailable")

    def _on_teleop(self, message: CmdVelFinal) -> None:
        with self._lock:
            command = self._arbiter.accept_manual(message, self._now_s())
        if command is not None:
            self._publish(command)

    def _manual_watchdog(self) -> None:
        with self._lock:
            command = self._arbiter.manual_watchdog_output(self._now_s())
        if command is not None:
            self._publish(command)
            self._event(DiagnosticStatus.WARN, "MANUAL_WATCHDOG_STOP", "manual command watchdog stopped the robot")

    def _start_brake_hold(self, duration_s: float, brake_pct: int) -> None:
        with self._lock:
            self._start_brake_hold_locked(duration_s, brake_pct)

    def _start_brake_hold_locked(self, duration_s: float, brake_pct: int) -> None:
        cancel = threading.Event()
        if self._brake_cancel is not None:
            self._brake_cancel.set()
        self._brake_cancel = cancel
        deadline = self._now_s() + max(0.0, duration_s)
        self._brake_until = deadline if brake_pct else 0.0

        if duration_s <= 0.0:
            return
        self._last_safe = self._last_safe_stamp_s = None

        def brake() -> None:
            self._publish(self._arbiter.collision_hold_output()
                          or CommandArbiter.stop(CmdVelFinal.SOURCE_SAFETY, brake_pct))

        def publish_hold() -> None:
            while not cancel.wait(1.0 / self._brake_hold_hz):
                with self._lock:
                    if cancel.is_set() or self._now_s() >= deadline:
                        break
                    brake()

        # Order the first brake against _on_safe before returning to the caller.
        brake()
        threading.Thread(target=publish_hold, daemon=True, name="nav_brake_hold").start()

    def _goal_active_locked(self) -> bool:
        return self._goal_pending or self._goal_handle is not None

    def _block_cancelled_goal_locked(self):
        self._cancelled_epoch = self._goal_epoch
        self._last_safe = self._last_safe_stamp_s = None
        self._restart_permission = None
        self._waypoint_permit = None

    def _cancel_goal(
        self, reason: str, *, apply_brake: bool, wait_terminal: bool = False,
        block_idle: bool = False,
    ) -> tuple[bool, bool]:
        """Request cancellation without declaring the goal terminal early."""
        with self._lock:
            was_active = self._goal_active_locked()
            if was_active or block_idle:
                self._block_cancelled_goal_locked()
            if not was_active:
                return False, True
            first_request = not self._goal_cancel_requested
            self._goal_cancel_requested = True
            self._goal_cancel_reason = reason
            self._goal_result_text = f"cancelling: {reason}"
            handle = self._goal_handle
            terminal_event = self._goal_terminal_event
            if apply_brake:
                self._start_brake_hold_locked(0.4, 100)
        if handle is not None and first_request:
            handle.cancel_goal_async()
        completed = (
            terminal_event.wait(self._cancel_result_timeout_s)
            if wait_terminal else terminal_event.is_set()
        )
        return True, completed

    def _on_brake(self, request: BrakeNav.Request, response: BrakeNav.Response) -> BrakeNav.Response:
        self._start_brake_hold(max(0.0, request.duration_s), clamp_brake_pct(request.brake_pct))
        response.ok, response.error = True, ""
        self._event(DiagnosticStatus.WARN, "BRAKE_REQUESTED", "brake hold requested", duration_s=request.duration_s, brake_pct=request.brake_pct)
        return response

    def _on_set_manual_mode(self, request: SetManualMode.Request, response: SetManualMode.Response) -> SetManualMode.Response:
        if request.enabled:
            cancelled, _ = self._cancel_goal(
                "manual takeover", apply_brake=True, wait_terminal=False
            )
            if cancelled:
                self._event(
                    DiagnosticStatus.WARN,
                    "GOAL_CANCEL_REQUESTED",
                    "goal cancellation requested by manual takeover",
                    reason_code="MANUAL_TAKEOVER",
                )
        with self._lock:
            if self._brake_cancel is not None:
                self._brake_cancel.set()
                self._brake_cancel = None
                self._brake_until = 0.0
            if self._experimental_collision_hold:
                self._restart_permission = None
                self._restart_pending = None
                self._waypoint_permit = None
                if request.enabled:
                    self._waypoint_hold_id = ""
            self._arbiter.set_manual_mode(request.enabled)
            response.enabled_after = self._arbiter.manual_enabled
        response.ok, response.error = True, ""
        self._event(DiagnosticStatus.OK, "MANUAL_MODE_CHANGED", "manual mode changed", enabled=response.enabled_after)
        return response

    @staticmethod
    def _waypoints(request: SetNavGoalLL.Request) -> tuple[tuple[tuple[float, float, float], ...] | None, str]:
        arrays = (list(request.lats), list(request.lons), list(request.yaws_deg))
        populated = any(values for values in arrays)
        if request.loop:
            return None, "route chunks must be finite; loop orchestration belongs to route_executor"
        if populated:
            if len(arrays[0]) != len(arrays[1]) or len(arrays[0]) != len(arrays[2]):
                return None, "waypoint arrays must have equal lengths"
            if not arrays[0]:
                return None, "at least one waypoint is required"
            waypoints = tuple(zip(*arrays))
        else:
            waypoints = ((request.lat, request.lon, request.yaw_deg),)
        converted = tuple(tuple(float(value) for value in waypoint) for waypoint in waypoints)
        return (converted, "") if all(math.isfinite(value) for waypoint in converted for value in waypoint) else (None, "invalid waypoint values")

    @staticmethod
    def _single_waypoint(request: SetNavGoalLL.Request) -> tuple[tuple[float, float, float] | None, str]:
        """Compatibility helper retained for scalar callers and focused tests."""
        waypoints, error = NavCommandServer._waypoints(request)
        if waypoints is None:
            return None, error
        if len(waypoints) != 1:
            return None, "request contains multiple waypoints"
        return waypoints[0], ""

    @staticmethod
    def _prepared_map_waypoints(request, waypoints):
        xs, ys = request.map_xs, request.map_ys
        if not xs and not ys:
            return None, ""
        if not request.lats or len(xs) != len(waypoints) or len(ys) != len(waypoints):
            return None, "prepared map positions must match the geographic waypoint arrays"
        if not all(math.isfinite(value) for values in (xs, ys) for value in values):
            return None, "invalid prepared map position"
        return [(x, y, point[2]) for x, y, point in zip(xs, ys, waypoints)], ""

    def _on_set_goal(self, request: SetNavGoalLL.Request, response: SetNavGoalLL.Response, *, rolling_bt="") -> SetNavGoalLL.Response:
        deadline = request.dispatch_deadline_steady_ns
        if deadline and time.monotonic_ns() >= deadline:
            response.error = "navigation goal dispatch deadline expired"
            return response
        waypoints, error = self._waypoints(request)
        with self._lock:
            manual = self._arbiter.manual_enabled
        if manual:
            response.ok, response.error = False, "manual control enabled; disable manual mode to send goals"
            return response
        if rolling_bt and waypoints is not None and not 2 <= len(waypoints) <= 32:
            response.ok, response.error = False, "rolling itinerary requires 2 to 32 poses"
            return response
        if waypoints is None:
            response.ok, response.error = False, error
            self._event(DiagnosticStatus.WARN, "GOAL_REJECTED", error)
            return response
        map_waypoints, error = self._prepared_map_waypoints(request, waypoints)
        if error:
            response.error = error
            self._event(DiagnosticStatus.WARN, "GOAL_REJECTED", error)
            return response
        if map_waypoints is None:
            client = next((candidate for candidate in self._fromll_clients if candidate.service_is_ready()), None)
            if client is None:
                response.ok, response.error = False, "fromLL service unavailable"
                self._event(DiagnosticStatus.ERROR, "FROMLL_FAILED", response.error)
                return response
            map_waypoints = []
            for index, waypoint in enumerate(waypoints):
                point, error = self._convert_goal_to_map(client, waypoint[0], waypoint[1])
                if point is None:
                    response.ok, response.error = False, f"waypoint {index}: {error}"
                    self._event(DiagnosticStatus.ERROR, "FROMLL_FAILED", response.error)
                    return response
                map_waypoints.append((point.x, point.y, waypoint[2]))
        response.error = self._request_map_goals(
            map_waypoints,
            suppress_success_brake=bool(request.suppress_success_brake),
            dispatch_deadline_steady_ns=deadline,
            optional_prefix=request.optional_prefix,
            **({"rolling_bt": rolling_bt} if rolling_bt else {}),
        )
        response.ok = not response.error
        if response.error:
            self._event(DiagnosticStatus.WARN, "GOAL_REJECTED", response.error, source="geographic")
            return response
        response.goal_event_id = self._event(
            DiagnosticStatus.OK,
            "GOAL_REQUESTED",
            "geographic goal requested",
            waypoint_count=len(waypoints),
        )
        return response

    @staticmethod
    def _rviz_map_goal(message: PoseStamped) -> tuple[tuple[float, float, float] | None, str]:
        if message.header.frame_id.lstrip("/") != "map":
            return None, "RViz goal must use the map frame"
        pose = message.pose
        values = (
            pose.position.x, pose.position.y,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        if not all(math.isfinite(value) for value in values):
            return None, "RViz goal contains non-finite values"
        norm = math.sqrt(sum(value * value for value in values[2:]))
        if norm < 1e-6:
            return None, "RViz goal orientation is invalid"
        x, y, z, w = (value / norm for value in values[2:])
        yaw_deg = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        return (float(values[0]), float(values[1]), yaw_deg), ""

    def _on_rviz_goal(self, message: PoseStamped) -> None:
        goal, error = self._rviz_map_goal(message)
        if goal is not None:
            error = self._request_map_goal(*goal, suppress_success_brake=False)
        if error:
            self._event(DiagnosticStatus.WARN, "GOAL_REJECTED", error, source="rviz")
            return
        self._event(
            DiagnosticStatus.OK, "GOAL_REQUESTED", "RViz map goal requested",
            source="rviz", x=goal[0], y=goal[1],
        )

    def _request_map_goal(
        self, x_m: float, y_m: float, yaw_deg: float, *, suppress_success_brake: bool,
    ) -> str:
        return self._request_map_goals(
            [(x_m, y_m, yaw_deg)], suppress_success_brake=suppress_success_brake
        )

    def _request_map_goals(
        self, waypoints, *, suppress_success_brake: bool, optional_prefix=False,
        dispatch_deadline_steady_ns: int = 0, rolling_bt="",
    ) -> str:
        if not waypoints:
            return "at least one map waypoint is required"
        if dispatch_deadline_steady_ns and time.monotonic_ns() >= dispatch_deadline_steady_ns:
            return "navigation goal dispatch deadline expired"
        with self._lock:
            if getattr(self, "_remote_link_paused", False):
                return "remote link pause is active"
            if getattr(self, "_localization_paused", False):
                return "localization pause is active"
            if self._arbiter.manual_enabled:
                return "manual control enabled; disable manual mode to send goals"
            replacing = self._goal_active_locked()
        for x_m, y_m, _yaw_deg in waypoints:
            if self._goal_in_keepout(x_m, y_m):
                return "goal lies in keepout zone"
        multiple = len(waypoints) > 1
        client = self._navigate_through_poses_client if multiple else self._navigate_client
        action_name = "NavigateThroughPoses" if multiple else "NavigateToPose"
        if not client.server_is_ready():
            return f"{action_name} action server unavailable"
        if replacing:
            _, completed = self._cancel_goal(
                "replaced by new goal", apply_brake=False, wait_terminal=True
            )
            if not completed:
                return (
                    "previous navigation goal cancellation did not reach a terminal "
                    f"state within {self._cancel_result_timeout_s:.1f}s"
                )
        with self._lock:
            if getattr(self, "_remote_link_paused", False):
                return "remote link pause is active"
            if getattr(self, "_localization_paused", False):
                return "localization pause is active"
            if self._arbiter.manual_enabled:
                return "manual control enabled; disable manual mode to send goals"
            if self._goal_active_locked():
                return "previous navigation goal is still active"
            self._goal_epoch += 1
            epoch = self._goal_epoch
            self._planner_failure.begin_goal(epoch)
            self._navigation_failure_code = ""
            self._navigation_failure_component = ""
            self._goal_pending = True
            self._goal_cancel_requested = False
            self._goal_cancel_reason = ""
            self._goal_terminal_event.clear()
            self._suppress_success_brake = suppress_success_brake
            self._active_action = action_name
            self._goal_result_status, self._goal_result_text = (
                GoalStatus.STATUS_UNKNOWN,
                "sending navigation goal",
            )
        reset = EvaluatePathHealth.Request()
        reset.context = EvaluatePathHealth.Request.RESET
        ready = threading.Event()
        if not self._path_guard_client.service_is_ready():
            with self._lock:
                self._goal_pending = False
                self._goal_terminal_event.set()
            return "path admission service unavailable"
        reset_future = self._path_guard_client.call_async(reset)
        reset_future.add_done_callback(lambda _done: ready.set())
        if (not ready.wait(1.0) or reset_future.exception() is not None
                or reset_future.result() is None):
            with self._lock:
                self._goal_pending = False
                self._goal_terminal_event.set()
            return "path admission reset failed"
        poses = [self._map_pose(x_m, y_m, yaw_deg) for x_m, y_m, yaw_deg in waypoints]
        return self._send_map_goals(
            poses, epoch, client, action_name, optional_prefix=optional_prefix, rolling_bt=rolling_bt,
            dispatch_deadline_steady_ns=dispatch_deadline_steady_ns,
        )

    def _convert_goal_to_map(self, primary_client, latitude: float, longitude: float):
        """Convert before acknowledging the service, including the legacy fallback."""
        request = FromLL.Request()
        request.ll_point.latitude, request.ll_point.longitude, request.ll_point.altitude = latitude, longitude, 0.0
        candidates = [primary_client] + [item for item in self._fromll_clients if item is not primary_client]
        last_error = "fromLL service unavailable"
        for client in candidates:
            if not client.wait_for_service(timeout_sec=self._fromll_timeout_s):
                continue
            completed = threading.Event()
            future = client.call_async(request)
            future.add_done_callback(lambda _future: completed.set())
            if not completed.wait(self._fromll_timeout_s):
                last_error = "fromLL conversion timed out"
                continue
            try:
                return future.result().map_point, ""
            except Exception as exc:
                last_error = f"fromLL conversion failed: {exc}"
        return None, last_error

    @staticmethod
    def _quaternion_from_yaw(yaw_deg: float) -> tuple[float, float]:
        half = math.radians(yaw_deg) * 0.5
        return math.sin(half), math.cos(half)

    def _send_map_goal(self, point, yaw_deg: float, epoch: int) -> None:
        self._send_map_goals(
            [self._map_pose(point.x, point.y, yaw_deg)],
            epoch,
            self._navigate_client,
            "NavigateToPose",
        )

    def _map_pose(self, x_m: float, y_m: float, yaw_deg: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x_m, y_m
        pose.pose.orientation.z, pose.pose.orientation.w = self._quaternion_from_yaw(yaw_deg)
        return pose

    def _send_map_goals(self, poses, epoch: int, client, action_name: str,
                        *, dispatch_deadline_steady_ns: int = 0, optional_prefix=False, rolling_bt="") -> str:
        goal = self._action_goal(poses)
        if rolling_bt and len(poses) > 1:
            goal.behavior_tree = rolling_bt
        elif optional_prefix and len(poses) > 1:
            goal.behavior_tree = self.get_parameter("optional_prefix_bt").value
        with self._lock:
            if epoch != self._goal_epoch:
                return "navigation goal superseded before dispatch"
            error = ""
            if self._arbiter.manual_enabled:
                error = "manual control enabled before goal dispatch"
            elif (dispatch_deadline_steady_ns
                  and time.monotonic_ns() >= dispatch_deadline_steady_ns):
                error = "navigation goal dispatch deadline expired"
            elif self._goal_cancel_requested:
                error = "navigation goal cancelled before dispatch"
            if error:
                self._goal_pending = False
                self._goal_result_text = error
                self._active_action = "none"
                self._goal_terminal_event.set()
                return error
            future = client.send_goal_async(goal)
        future.add_done_callback(lambda done: self._on_goal_response(done, epoch, action_name))
        return ""

    @staticmethod
    def _action_goal(poses):
        if len(poses) > 1:
            goal = NavigateThroughPoses.Goal()
            goal.poses = list(poses)
            return goal
        goal = NavigateToPose.Goal()
        goal.pose = poses[0]
        return goal

    def _on_goal_response(self, future, epoch: int, action_name: str = "NavigateToPose") -> None:
        try:
            handle = future.result()
        except Exception as exc:
            handle = None
            self.get_logger().error(f"{action_name} request failed: {exc}")
        with self._lock:
            stale = epoch != self._goal_epoch
            if handle is None or not handle.accepted:
                if not stale:
                    # Publish and bind the terminal event before exposing the
                    # goal as terminal to cancellation/replacement callers.
                    result_event_id = self._event(
                        DiagnosticStatus.ERROR,
                        "GOAL_REJECTED",
                        f"{action_name} goal rejected",
                    )
                    self._goal_pending = False
                    self._goal_cancel_requested = False
                    self._goal_cancel_reason = ""
                    self._goal_result_text = "goal rejected"
                    self._goal_result_event_id = int(result_event_id)
                    self._goal_terminal_event.set()
                accepted = False
                cancel_after_accept = False
            else:
                accepted = True
                cancel_after_accept = False
                if not stale:
                    self._goal_pending = False
                    self._goal_handle = handle
                    self._goal_result_text = (
                        f"cancelling: {self._goal_cancel_reason}"
                        if self._goal_cancel_requested
                        else "navigating"
                    )
                    cancel_after_accept = (
                        self._goal_cancel_requested or self._arbiter.manual_enabled
                    )
                    if (not cancel_after_accept and self._cancelled_epoch is not None
                            and epoch > self._cancelled_epoch):
                        self._cancelled_epoch = None
        if not accepted:
            return
        if stale:
            handle.cancel_goal_async()
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda done: self._on_goal_result(done, epoch))
        self._event(
            DiagnosticStatus.OK,
            "GOAL_ACCEPTED",
            f"{action_name} goal accepted",
            goal_generation=epoch,
        )
        if cancel_after_accept:
            handle.cancel_goal_async()

    def _on_goal_result(self, future, epoch: int) -> None:
        try:
            result = future.result()
            status = int(result.status)
        except Exception:
            status = GoalStatus.STATUS_ABORTED
        with self._lock:
            if epoch != self._goal_epoch:
                return
            if status == GoalStatus.STATUS_CANCELED:
                self._block_cancelled_goal_locked()
            self._goal_handle = None
            self._goal_pending = False
            self._goal_cancel_requested = False
            self._goal_cancel_reason = ""
            self._goal_result_status = status
            self._goal_result_text = (
                "succeeded"
                if status == GoalStatus.STATUS_SUCCEEDED
                else "cancelled"
                if status == GoalStatus.STATUS_CANCELED
                else "aborted"
            )
            suppress_brake = self._suppress_success_brake
            completed_action = getattr(self, "_active_action", "NavigateToPose")
            self._active_action = "none"
            if status == GoalStatus.STATUS_SUCCEEDED:
                result_event_id = self._event(
                    DiagnosticStatus.OK,
                    "GOAL_RESULT_SUCCEEDED",
                    "navigation goal succeeded",
                    goal_generation=epoch, action=completed_action,
                )
            elif status == GoalStatus.STATUS_CANCELED:
                result_event_id = self._event(
                    DiagnosticStatus.WARN,
                    "GOAL_CANCELLED",
                    "navigation goal cancelled",
                    goal_generation=epoch,
                )
            else:
                if self._planner_failure.aborted_for_no_path(
                        epoch=epoch, now_s=time.monotonic()):
                    self._navigation_failure_code = "NO_VALID_PATH"
                    self._navigation_failure_component = "planner_server"
                result_event_id = self._event(
                    DiagnosticStatus.ERROR,
                    "GOAL_RESULT_ABORTED",
                    "navigation goal aborted",
                    goal_generation=epoch,
                    failure_code=self._navigation_failure_code,
                )
            # This id belongs to the terminal result itself. Keep it stable
            # across later GOAL_REQUESTED/ACCEPTED or safety/debug events.
            self._goal_result_event_id = int(result_event_id)
            # Cancellation/replacement callers may proceed only after the
            # terminal result has an established causal event boundary.
            self._goal_terminal_event.set()
        if status == GoalStatus.STATUS_SUCCEEDED:
            if suppress_brake:
                # Tell the route executor about the handoff before the next periodic tick.
                self._publish_telemetry()
            else:
                self._start_brake_hold(0.25, 100)

    def _on_cancel_goal(self, _request: CancelNavGoal.Request, response: CancelNavGoal.Response) -> CancelNavGoal.Response:
        was_active, completed = self._cancel_goal(
            "cancelled by service", apply_brake=True, wait_terminal=True, block_idle=True
        )
        if was_active and not completed:
            response.ok = False
            response.error = (
                "Nav2 cancellation did not reach a terminal state within "
                f"{self._cancel_result_timeout_s:.1f}s"
            )
            self._event(
                DiagnosticStatus.ERROR,
                "GOAL_CANCEL_TIMEOUT",
                response.error,
            )
            return response
        response.ok, response.error = True, ""
        return response

    def _on_get_state(self, _request: GetNavState.Request, response: GetNavState.Response) -> GetNavState.Response:
        with self._lock:
            manual, fix = self._arbiter.manual_command, self._last_fix
            response.ok, response.error = True, ""
            response.goal_active = self._goal_active_locked()
            response.nav_result_status = self._goal_result_status
            response.nav_result_text = self._goal_result_text
            response.nav_result_event_id = self._goal_result_event_id
            response.manual_enabled = self._arbiter.manual_enabled
            response.manual_linear_x_cmd = 0.0 if manual is None else manual.twist.linear.x
            response.manual_angular_z_cmd = 0.0 if manual is None else manual.twist.angular.z
            response.cmd_vel_available = self._last_safe is not None
            response.cmd_vel_linear_x = 0.0 if self._last_safe is None else self._last_safe.linear.x
            response.cmd_vel_angular_z = 0.0 if self._last_safe is None else self._last_safe.angular.z
            response.robot_lat = 0.0 if fix is None else fix.latitude
            response.robot_lon = 0.0 if fix is None else fix.longitude
        return response

    def _report_odom_followup(self):
        # Use the existing telemetry timer. Never log from the DDS reader.
        with self._odom_lock:
            sample, self._odom_followup = self._odom_followup, None
        if sample is not None:
            decision, odom, source, entry, received = sample
            self.get_logger().info(
                f"ROLLING_ODOM_NEXT decision_ns={decision} stamp_ns={self._stamp_ns(odom.header.stamp)} "
                f"dds_ns={source} entry_ns={entry} callback_ns={received}")

    def _publish_telemetry(self) -> None:
        if getattr(self, "_real_rolling", False):
            self._report_odom_followup()
        with self._lock:
            now_s, manual, fix = self._now_s(), self._arbiter.manual_command, self._last_fix
            message = NavTelemetry()
            message.goal_active = self._goal_active_locked()
            message.manual_enabled = self._arbiter.manual_enabled
            message.auto_mode = "manual" if self._arbiter.manual_enabled else "navigation" if message.goal_active else "safety_arbitration"
            message.active_action = self._active_action if message.goal_active else "none"
            message.manual_linear_x_cmd = 0.0 if manual is None else manual.twist.linear.x
            message.manual_angular_z_cmd = 0.0 if manual is None else manual.twist.angular.z
            message.cmd_vel_available = self._last_safe is not None
            message.cmd_vel_safe_fresh = self._last_safe_stamp_s is not None and now_s - self._last_safe_stamp_s <= 1.0
            message.cmd_vel_safe_age_s = float("inf") if self._last_safe_stamp_s is None else now_s - self._last_safe_stamp_s
            message.cmd_vel_linear_x = 0.0 if self._last_safe is None else self._last_safe.linear.x
            message.cmd_vel_angular_z = 0.0 if self._last_safe is None else self._last_safe.angular.z
            message.collision_stop_active = self._arbiter.monitor_action == CollisionMonitorState.STOP
            message.robot_pose_available = fix is not None
            message.gps_fix_available = fix is not None
            message.gps_age_s = float("inf") if self._last_fix_stamp_s is None else now_s - self._last_fix_stamp_s
            message.robot_lat = 0.0 if fix is None else fix.latitude
            message.robot_lon = 0.0 if fix is None else fix.longitude
            message.nav_result_status, message.nav_result_text = self._goal_result_status, self._goal_result_text
            message.nav_result_event_id = self._goal_result_event_id
            message.failure_code = self._failure_code or self._navigation_failure_code
            message.failure_component = self._failure_component or self._navigation_failure_component
            self._telemetry_pub.publish(message)


def spin_supervised(server_type, args=None):
    # Join both receivers before invalidating their shared ROS context.
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = server_type()
    except BaseException:
        rclpy.try_shutdown()
        raise
    executor = MotionExecutor(num_threads=3)
    executor.add_node(node)
    try:
        node.start_odometry_receiver()
        while not stopping.is_set() and rclpy.ok():
            node.check_workers()
            executor.spin_once(timeout_sec=.1)
    finally:
        # Humble tracks running callbacks but does not join queued pool jobs.
        executor._executor.shutdown(wait=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavCommandServer()
    executor = MotionExecutor(num_threads=3)
    executor.add_node(node)
    try:
        node.start_odometry_receiver()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
