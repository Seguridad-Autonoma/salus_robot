#!/usr/bin/env python3
"""Smoke the route executor through its public ROS contracts."""
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from nav2_msgs.action import (
    ComputePathThroughPoses, ComputePathToPose, FollowPath,
    NavigateThroughPoses, NavigateToPose,
)
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path as NavPath
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from robot_localization.srv import FromLL
from salus_interfaces.msg import CmdVelFinal, NavEvent, NavTelemetry, PathHealth
from salus_interfaces.srv import (
    CancelRouteMission, GetRouteMissionState, SetManualMode, SetNavGoalLL,
    SetRouteMissionLL,
)
from salus_navigation.route_geometry import path_geometry_metrics
from salus_navigation.route_model import RouteWaypoint
from salus_navigation.route_preparation import dispatch_yaws, resolve_yaws
from smoke_runtime import (
    AsyncServicePoller, SmokeRuntime, finite_odometry, has_increasing_stamps, stamp_ns,
)
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

LAT, LON = -31.4858037, -64.2410570


def startup_evidence_is_ready(evidence):
    """Pure readiness decision; kept separate for deterministic harness tests."""
    return (
        all(evidence["actions"].values())
        and all(evidence["services"].values())
        and evidence["odometry_progressive"]
        and evidence["odometry_finite"]
        and evidence["telemetry_messages"] >= 2
        and evidence["bt_state"] == "active"
    )


class Smoke(Node):
    def __init__(self):
        super().__init__("route_executor_smoke", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.odom, self.local_odom = [], []
        self.mission_paths, self.chunks, self.plans, self.final = [], [], [], []
        self.final_stamped = []
        self.received_global_plans = []
        self.path_health, self.telemetry, self.events = [], [], []
        self.progress_trace = []
        self.next_progress_sample_at = 0.0
        self.course_heading_debug = []
        self.orientation_selection_debug = []
        self.global_costmaps, self.local_costmaps = [], []
        self.create_subscription(
            Odometry, "/odometry/global", self.odom.append, 10
        )
        self.create_subscription(
            Odometry, "/odometry/local", self.local_odom.append, 10
        )
        self.create_subscription(NavPath, "/route_executor/mission_path", self.mission_paths.append, 10)
        self.create_subscription(NavPath, "/route_executor/active_chunk_path", self.chunks.append, 10)
        self.create_subscription(NavPath, "/plan", self.plans.append, 10)
        self.create_subscription(
            NavPath, "/received_global_plan", self.received_global_plans.append, 10
        )
        self.create_subscription(CmdVelFinal, "/cmd_vel_final", self.on_final, 10)
        self.create_subscription(PathHealth, "/path_health", self.path_health.append, 10)
        self.create_subscription(
            NavTelemetry, "/nav_command_server/telemetry", self.telemetry.append, 10
        )
        self.create_subscription(NavEvent, "/nav_command_server/events", self.events.append, 10)
        self.create_subscription(
            Costmap, "/global_costmap/costmap_raw", self.global_costmaps.append, 10
        )
        self.create_subscription(
            Costmap, "/local_costmap/costmap_raw", self.local_costmaps.append, 10
        )
        self.create_subscription(
            String,
            "/gps/course_heading/debug",
            lambda message: self._append_json(
                self.course_heading_debug, message
            ),
            10,
        )
        self.create_subscription(
            String,
            "/localization/orientation_selection/debug",
            lambda message: self._append_json(
                self.orientation_selection_debug, message
            ),
            10,
        )
        self.set = self.create_client(SetRouteMissionLL, "/route_executor/set_route_mission_ll")
        self.state = self.create_client(GetRouteMissionState, "/route_executor/get_route_mission_state")
        self.cancel = self.create_client(CancelRouteMission, "/route_executor/cancel_route_mission")
        self.manual = self.create_client(SetManualMode, "/nav_command_server/set_manual_mode")
        self.nav_goal = self.create_client(SetNavGoalLL, "/nav_command_server/set_goal_ll")
        self.fromll = self.create_client(FromLL, "/fromLL")
        self.navigate_action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.navigate_through_poses_action = ActionClient(
            self, NavigateThroughPoses, "/navigate_through_poses"
        )
        self.plan_action = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.plan_through_action = ActionClient(
            self, ComputePathThroughPoses, "/compute_path_through_poses"
        )
        self.follow_action = ActionClient(self, FollowPath, "/follow_path")
        self.controller_parameters = self.create_client(
            GetParameters, "/controller_server/get_parameters"
        )
        self.bt_state = self.create_client(GetState, "/bt_navigator/get_state")
        self.bt_state_future = None
        self.bt_state_requested_at = 0.0
        self.bt_state_label = "unavailable"
        self.bt_state_requests = 0
        self.bt_state_timeouts = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_final(self, message):
        self.final.append(message)
        self.final_stamped.append((self.get_clock().now().nanoseconds, message))

    def poll_bt_state(self):
        now = time.monotonic()
        if self.bt_state_future is not None:
            if self.bt_state_future.done():
                response = self.bt_state_future.result()
                self.bt_state_label = (
                    response.current_state.label if response is not None else "invalid response"
                )
                self.bt_state_future = None
            elif now - self.bt_state_requested_at >= 2.0:
                self.bt_state_future.cancel()
                self.bt_state_future = None
                self.bt_state_timeouts += 1
        if self.bt_state_future is None and self.bt_state.service_is_ready():
            self.bt_state_future = self.bt_state.call_async(GetState.Request())
            self.bt_state_requested_at = now
            self.bt_state_requests += 1

    def startup_evidence(self):
        odom_stamps = [stamp_ns(message) for message in self.odom[-2:]]
        return {
            "actions": {
                "navigate_to_pose": self.navigate_action.server_is_ready(),
                "navigate_through_poses": self.navigate_through_poses_action.server_is_ready(),
                "compute_path_to_pose": self.plan_action.server_is_ready(),
                "follow_path": self.follow_action.server_is_ready(),
            },
            "services": {
                "route_set": self.set.service_is_ready(),
                "route_state": self.state.service_is_ready(),
                "route_cancel": self.cancel.service_is_ready(),
                "fromLL": self.fromll.service_is_ready(),
                "nav_goal": self.nav_goal.service_is_ready(),
                "bt_lifecycle": self.bt_state.service_is_ready(),
            },
            "odometry_messages": len(self.odom),
            "odometry_timestamps_ns": odom_stamps,
            "odometry_progressive": has_increasing_stamps(self.odom),
            "odometry_finite": bool(self.odom) and finite_odometry(self.odom[-1]),
            "telemetry_messages": len(self.telemetry),
            "bt_state": self.bt_state_label,
            "bt_state_requests": self.bt_state_requests,
            "bt_state_timeouts": self.bt_state_timeouts,
        }

    def startup_ready(self):
        evidence = self.startup_evidence()
        return startup_evidence_is_ready(evidence)

    @staticmethod
    def _append_json(target, message):
        try:
            payload = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            return
        if isinstance(payload, dict):
            target.append(payload)

    def _map_to_odom(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "odom", Time()
            )
        except Exception:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (
                rotation.y * rotation.y + rotation.z * rotation.z
            ),
        )
        return {
            "translation_xy": [
                float(translation.x),
                float(translation.y),
            ],
            "yaw_rad": float(yaw),
        }

    @staticmethod
    def _xy(message):
        position = message.pose.pose.position
        return float(position.x), float(position.y)

    @staticmethod
    def _displacement(start, current):
        start_x, start_y = Smoke._xy(start)
        current_x, current_y = Smoke._xy(current)
        return math.hypot(current_x - start_x, current_y - start_y)

    def sample_route_progress(
        self,
        poller,
        global_start,
        local_start,
        started_at,
    ):
        poller.poll()
        now = time.monotonic()
        if now < self.next_progress_sample_at:
            return
        self.next_progress_sample_at = now + 0.5
        state = poller.latest
        command = self.final[-1] if self.final else None
        telemetry = self.telemetry[-1] if self.telemetry else None
        sample = {
            "elapsed_s": now - started_at,
            "status": getattr(state, "status", "unavailable"),
            "reached": getattr(state, "reached_checkpoint_count", -1),
            "current_target_index": getattr(
                state, "current_target_index", -1
            ),
            "progress_ratio": getattr(
                state, "current_progress_ratio", None
            ),
            "cross_track_error_m": getattr(
                state, "cross_track_error_m", None
            ),
            "distance_to_target_m": getattr(
                state, "distance_to_target_m", None
            ),
            "blocked_state": getattr(
                state, "blocked_state", "unavailable"
            ),
            "blocked_reason": getattr(
                state, "blocked_reason_text", ""
            ),
            "global_pose_xy": (
                self._xy(self.odom[-1]) if self.odom else None
            ),
            "local_pose_xy": (
                self._xy(self.local_odom[-1])
                if self.local_odom
                else None
            ),
            "global_displacement_m": (
                self._displacement(global_start, self.odom[-1])
                if self.odom
                else None
            ),
            "local_displacement_m": (
                self._displacement(local_start, self.local_odom[-1])
                if self.local_odom
                else None
            ),
            "map_to_odom": self._map_to_odom(),
            "course_heading": (
                self.course_heading_debug[-1]
                if self.course_heading_debug
                else None
            ),
            "orientation_selection": (
                self.orientation_selection_debug[-1]
                if self.orientation_selection_debug
                else None
            ),
            "command": (
                {
                    "linear_x": float(command.twist.linear.x),
                    "angular_z": float(command.twist.angular.z),
                    "brake_pct": int(command.brake_pct),
                    "source": int(command.source),
                }
                if command is not None
                else None
            ),
            "nav": (
                {
                    "goal_active": bool(telemetry.goal_active),
                    "result": str(telemetry.nav_result_text),
                    "failure_code": str(telemetry.failure_code),
                }
                if telemetry is not None
                else None
            ),
        }
        self.progress_trace.append(sample)
        if len(self.progress_trace) > 100:
            del self.progress_trace[0]

    def geometry_evidence(self):
        dispatches = self.dispatch_evidence()
        observations = []
        for index, dispatch in enumerate(dispatches):
            next_stamp = (
                dispatches[index + 1]["stamp_ns"]
                if index + 1 < len(dispatches)
                else None
            )
            plans = [
                plan for plan in self.plans
                if stamp_ns(plan) >= dispatch["stamp_ns"]
                and (next_stamp is None or stamp_ns(plan) < next_stamp)
            ]
            if not plans:
                continue
            plan = plans[-1]
            plan_points = [
                (float(pose.pose.position.x), float(pose.pose.position.y))
                for pose in plan.poses
            ]
            robot_xy = dispatch.get("robot_xy")
            reference_points = [tuple(robot_xy)] if robot_xy else []
            reference_points.extend(dispatch.get("poses_xy") or [])
            if len(plan_points) < 2 or len(reference_points) < 2:
                continue
            metrics = path_geometry_metrics(plan_points, reference_points)
            observations.append({
                "chunk_id": dispatch.get("chunk_id"),
                "plan_frame": str(plan.header.frame_id),
                "plan_poses": len(plan_points),
                "reference_poses": len(reference_points),
                "length_m": metrics.length_m,
                "direct_distance_m": metrics.direct_distance_m,
                "detour_ratio": metrics.detour_ratio,
                "max_deviation_m": metrics.max_deviation_m,
                "self_intersections": metrics.self_intersections,
                "plan_messages": len(plans),
            })
        return {
            "available": bool(observations),
            "plans": len(self.plans),
            "chunks": len(self.chunks),
            "dispatches": len(dispatches),
            "per_dispatch": observations,
        }

    def dispatch_evidence(self):
        result = []
        for event in self.events:
            if event.code != "ROUTE_CHUNK_DISPATCHED":
                continue
            details = {item.key: item.value for item in event.details}
            for key in ("input_indices", "synthetic_offsets", "yaws_deg", "poses_xy", "robot_xy"):
                if key in details:
                    try:
                        details[key] = json.loads(details[key])
                    except (json.JSONDecodeError, TypeError):
                        pass
            result.append({
                "event_id": int(event.event_id),
                "stamp_ns": int(event.stamp.sec) * 1_000_000_000 + int(event.stamp.nanosec),
                **details,
            })
        return result


def wait(node, predicate, timeout, error, **kwargs):
    node.runtime.wait(error, predicate, timeout, **kwargs)


def call(node, client, request):
    return node.runtime.call("route service", client, request, timeout_s=8.0)


def _pose_stamped(node, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(float(yaw) * 0.5)
    pose.pose.orientation.w = math.cos(float(yaw) * 0.5)
    return pose


def compare_yaw_policies(node, runtime, robot_xy, robot_heading_deg):
    """Compare route tangents with the previous finite-window yaw policies."""
    origin_x, origin_y = robot_xy
    full_route = [
        RouteWaypoint(0, 0, math.nan, 0, map_x=origin_x, map_y=origin_y + 6.0),
        RouteWaypoint(0, 0, math.nan, 1, map_x=origin_x + 8.0, map_y=origin_y + 6.0),
        RouteWaypoint(0, 0, math.nan, 2, map_x=origin_x + 8.0, map_y=origin_y + 14.0),
    ]
    prepared = resolve_yaws(full_route, False, curve_tangent=True)
    window = tuple(prepared[:2])
    policies = {
        "route_tangent": dispatch_yaws(
            window, approach_xy=robot_xy,
            approach_heading_deg=robot_heading_deg, curve_tangent=True,
        ),
        "terminal_incoming": [0.0, 0.0],
        "outgoing": [0.0, 90.0],
    }
    evidence = {}
    for name, yaws in policies.items():
        goal = ComputePathThroughPoses.Goal()
        goal.goals = [
            _pose_stamped(node, point.map_x, point.map_y, math.radians(yaw))
            for point, yaw in zip(window, yaws)
        ]
        sent = node.plan_through_action.send_goal_async(goal)
        runtime.wait(
            f"yaw policy {name} accepted", lambda: sent.done(), 12.0,
            observe=lambda: {"done": sent.done(), "policy": name},
        )
        handle = sent.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f"Nav2 rejected yaw policy {name}")
        result_future = handle.get_result_async()
        runtime.wait(
            f"yaw policy {name} plan", lambda: result_future.done(), 12.0,
            observe=lambda: {"done": result_future.done(), "policy": name},
        )
        action_result = result_future.result()
        plan = action_result.result.path
        plan_points = [
            (float(pose.pose.position.x), float(pose.pose.position.y))
            for pose in plan.poses
        ]
        if len(plan_points) < 2:
            raise RuntimeError(f"Nav2 returned an empty path for yaw policy {name}")
        metrics = path_geometry_metrics(
            plan_points,
            [robot_xy] + [(float(point.map_x), float(point.map_y)) for point in window],
        )
        evidence[name] = {
            "request_yaws_deg": [float(value) for value in yaws],
            "plan_frame": str(plan.header.frame_id),
            "plan_poses": len(plan_points),
            "length_m": metrics.length_m,
            "detour_ratio": metrics.detour_ratio,
            "max_deviation_m": metrics.max_deviation_m,
            "self_intersections": metrics.self_intersections,
        }
    winner = min(
        evidence,
        key=lambda policy: (
            evidence[policy]["self_intersections"],
            evidence[policy]["detour_ratio"],
            evidence[policy]["max_deviation_m"],
            evidence[policy]["length_m"],
        ),
    )
    selected_policy = "route_tangent"
    return {
        "scenario": "wide_turn_two_pose_window",
        "policies": evidence,
        "winner": winner,
        "selected_policy": selected_policy,
        "selection_matches_measurement": winner == selected_policy,
        "decision": (
            "route_tangent minimizes topology/detour in the deterministic Nav2 comparison"
            if winner == selected_policy
            else f"measured winner is {winner}; selected policy requires review"
        ),
    }


def rpp_branch_selection_gate(node, runtime):
    """Require the production RPP bound to keep the first local path branch."""
    runtime.wait(
        "RPP parameter service unavailable",
        lambda: node.controller_parameters.service_is_ready(),
        8.0,
    )
    future = node.controller_parameters.call_async(
        GetParameters.Request(names=["FollowPath.max_robot_pose_search_dist"])
    )
    runtime.wait("RPP production parameter unavailable", lambda: future.done(), 5.0)
    values = future.result().values
    configured_value = float(values[0].double_value) if values else None
    if configured_value is None or abs(configured_value - 4.0) > 1.0e-9:
        raise RuntimeError(
            "RPP branch gate requires production max_robot_pose_search_dist=4.0, "
            f"got {configured_value}"
        )

    origin = node.odom[-1].pose.pose
    yaw = math.atan2(
        2.0 * (origin.orientation.w * origin.orientation.z),
        1.0 - 2.0 * origin.orientation.z * origin.orientation.z,
    )
    origin_x, origin_y = float(origin.position.x), float(origin.position.y)

    def world(forward, lateral):
        return (
            origin_x + forward * math.cos(yaw) - lateral * math.sin(yaw),
            origin_y + forward * math.sin(yaw) + lateral * math.cos(yaw),
        )

    # The second passage is closer to the robot, but lies beyond the
    # production integrated search bound from the start of the path.
    route = [
        world(-2.5, 0.5), world(0.0, 0.5), world(2.5, 0.5),
        world(2.5, 2.5), world(0.0, 2.5),
        world(0.0, 0.1), world(2.5, 0.1),
    ]
    path = NavPath()
    path.header.frame_id = "map"
    path.header.stamp = node.get_clock().now().to_msg()
    for x, y in route:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        path.poses.append(pose)

    node.received_global_plans.clear()
    goal = FollowPath.Goal()
    goal.path = path
    goal.controller_id = "FollowPath"
    sent = node.follow_action.send_goal_async(goal)
    runtime.wait("RPP branch probe was not accepted", lambda: sent.done(), 8.0)
    handle = sent.result()
    if handle is None or not handle.accepted:
        raise RuntimeError("RPP branch probe was rejected")
    result_future = handle.get_result_async()

    def classify(plan):
        first = plan.poses[0].pose.position
        first_y = float(first.y)
        local_error = abs(first_y - 0.5)
        later_error = abs(first_y - 0.1)
        return {
            "first_transformed_pose": [float(first.x), first_y],
            "selected_branch": (
                "first_local_passage" if local_error < later_error else "later_crossing"
            ),
            "first_branch_error_m": local_error,
            "later_branch_error_m": later_error,
        }

    def local_branch_received():
        return any(
            plan.poses and classify(plan)["selected_branch"] == "first_local_passage"
            for plan in node.received_global_plans
        )

    runtime.wait(
        "RPP production bound selected a later crossing",
        local_branch_received,
        8.0,
        observe=lambda: {
            "plans": len(node.received_global_plans),
            "branches": [
                classify(plan)["selected_branch"]
                for plan in node.received_global_plans
                if plan.poses
            ],
        },
    )
    selected = next(
        classify(plan)
        for plan in node.received_global_plans
        if plan.poses and classify(plan)["selected_branch"] == "first_local_passage"
    )
    cancel = handle.cancel_goal_async()
    runtime.wait("RPP branch probe cancellation unavailable", lambda: cancel.done(), 5.0)
    runtime.wait("RPP branch probe did not settle", lambda: result_future.done(), 5.0)
    return {
        "scenario": "crossing_path_near_robot",
        "production_search_distance_m": configured_value,
        **selected,
        "selection_matches_measurement": selected["selected_branch"] == "first_local_passage",
        "decision": "production bound keeps the first local passage",
    }


def request_from_pose(pose, *, loop=False):
    leg_spacing_m = float(os.environ.get("SMOKE_ROUTE_LEG_SPACING_M", "2.0"))
    chunk_span_m = float(os.environ.get("SMOKE_ROUTE_CHUNK_SPAN_M", "4.5"))
    chunk_max_waypoints = int(
        os.environ.get("SMOKE_ROUTE_CHUNK_MAX_WAYPOINTS", "3")
    )
    automatic_yaws = os.environ.get("SMOKE_ROUTE_AUTO_YAWS", "0").lower() in (
        "1", "true", "yes"
    )
    scenario = os.environ.get("SMOKE_ROUTE_SCENARIO", "open").lower()
    loop = loop or scenario in ("loop", "recovery_loop")
    yaw = math.atan2(2 * pose.orientation.w * pose.orientation.z, 1 - 2 * pose.orientation.z ** 2)
    x, y = pose.position.x, pose.position.y
    if scenario == "recovery_loop":
        distances = (12, 18, 24, 60, 66, 6)
        values = [(x + distance * math.cos(yaw), y + distance * math.sin(yaw))
                  for distance in distances]
    elif scenario == "horizon":
        distances = (6, 46)
        values = [(x + distance * math.cos(yaw), y + distance * math.sin(yaw))
                  for distance in distances]
    elif loop:
        # Broad Ackermann-compatible loop: the smoke stops after the first
        # causal dispatch of the second lap.  It is intentionally opt-in so
        # the historical open-route smoke remains unchanged.
        # Keep the robot's starting pose on a forward segment. Loop admission
        # now rejects starts outside the configured route-segment tolerance.
        local_values = [
            (-6.0, 0.0), (6.0, 0.0), (20.0, -14.0),
            (34.0, 0.0), (20.0, 14.0),
        ]
        values = [
            (
                x + forward * math.cos(yaw) - lateral * math.sin(yaw),
                y + forward * math.sin(yaw) + lateral * math.cos(yaw),
            )
            for forward, lateral in local_values
        ]
    else:
        distances = ((6, 18, 30) if scenario == "recovery_action"
                     else (6, 20, 34) if scenario == "recovery_partial"
                     else (6, 12) if scenario == "recovery_synthetic"
                     else (3, 6, 9))
        values = [(x + distance * math.cos(yaw), y + distance * math.sin(yaw))
                  for distance in distances]
    action_index = int(os.environ.get("SMOKE_ROUTE_ACTION_INDEX", "-1"))
    actions = ["" for _ in values]
    if 0 <= action_index < len(actions):
        actions[action_index] = '[{"type":"brake_hold","duration_s":0.5,"brake_pct":20}]'
    request = SetRouteMissionLL.Request()
    request.lats = [LAT + point_y / 111_320.0 for _, point_y in values]
    request.lons = [LON + point_x / (111_320.0 * math.cos(math.radians(LAT))) for point_x, _ in values]
    request.yaws_deg = ([float("nan")] * len(values)
                        if automatic_yaws else [math.degrees(yaw)] * len(values))
    if automatic_yaws:
        request.auto_yaw_policy = "route_tangent"
    request.loop, request.leg_spacing_m = loop, leg_spacing_m
    request.waypoint_action_jsons = actions
    if scenario == "recovery_action":
        request.waypoint_roles = ["hard", "normal", "normal"]
    request.chunk_span_m, request.chunk_max_waypoints = (
        chunk_span_m, chunk_max_waypoints
    )
    return request


def mission_is_active_or_raise(poller):
    if poller.latest is None:
        return False
    if poller.latest.status in ("PAUSED", "ABORTED", "CANCELLED"):
        raise RuntimeError(
            f"route entered {poller.latest.status}: {poller.latest.blocked_reason_text}"
        )
    return poller.latest.status == "ACTIVE"


def mission_crossed_chunk_transition_or_raise(poller):
    if poller.latest is None:
        return False
    if poller.latest.status in ("PAUSED", "ABORTED", "CANCELLED"):
        raise RuntimeError(
            f"route entered {poller.latest.status}: {poller.latest.blocked_reason_text}"
        )
    return poller.latest.chunk_id >= 1 and poller.latest.reached_checkpoint_count >= 2


def mission_started_second_loop_or_raise(node, poller):
    if poller.latest is None:
        return False
    if poller.latest.status in ("PAUSED", "ABORTED", "CANCELLED"):
        raise RuntimeError(
            f"loop entered {poller.latest.status}: {poller.latest.blocked_reason_text}"
        )
    dispatches = node.dispatch_evidence()
    return (
        poller.latest.loop_iteration >= 1
        and poller.latest.reached_checkpoint_count >= 4
        and any(int(item.get("loop_iteration", -1)) >= 1 for item in dispatches)
    )


def route_event(node, code, input_index=None):
    for event in node.events:
        if event.code != code:
            continue
        if input_index is None:
            return event
        details = {item.key: item.value for item in event.details}
        event_index = details.get("input_index", details.get("waypoint_index", ""))
        if str(event_index) == str(input_index):
            return event
    return None


def main():
    rclpy.init(); node = Smoke()
    runtime = SmokeRuntime(
        node, "routes-free-world",
        Path(os.environ.get("SMOKE_ARTIFACT_DIR", ".")) / "route_probe.json",
        global_timeout_s=210.0,
    )
    node.runtime = runtime
    success = False
    failure = None
    rpp_branch_evidence = {}
    scenario_cancelled = False
    state_poller = AsyncServicePoller(
        node.state, GetRouteMissionState.Request, interval_s=0.5, response_timeout_s=8.0
    )
    acceptance_latency_s = None
    try:
        # Full-stack discovery happens concurrently. A single startup budget
        # prevents a slow early dependency from consuming several sequential
        # readiness windows while preserving short functional timeouts below.
        wait(
            node, node.startup_ready, 40, "route startup readiness unavailable",
            stimulate=node.poll_bt_state,
            observe=node.startup_evidence,
        )
        wait(
            node,
            lambda: (
                len(node.global_costmaps) >= 2
                and node.global_costmaps[-1].header.frame_id == "map"
                and node.global_costmaps[-1].metadata.size_x > 0
                and node.global_costmaps[-1].metadata.size_y > 0
                and bool(node.global_costmaps[-1].data)
            ),
            40,
            "global costmap data unavailable",
            observe=lambda: {
                "messages": len(node.global_costmaps),
                "frame": getattr(node.global_costmaps[-1].header, "frame_id", "") if node.global_costmaps else "",
                "cells": len(node.global_costmaps[-1].data) if node.global_costmaps else 0,
            },
        )
        # Require fresh costmaps after activation. This gives Nav2's own TF
        # buffers time to join the graph instead of relying on this probe's TF
        # buffer becoming ready first.
        node.global_costmaps.clear()
        node.local_costmaps.clear()
        wait(
            node,
            lambda: len(node.global_costmaps) >= 2 and len(node.local_costmaps) >= 2,
            15,
            "fresh local/global costmaps unavailable after Nav2 activation",
            observe=lambda: {
                "global": len(node.global_costmaps), "local": len(node.local_costmaps)
            },
        )
        runtime.wait_transform(
            "map to base_footprint",
            node.tf_buffer,
            "map",
            "base_footprint",
            timeout_s=15.0,
        )
        wait(
            node,
            lambda: bool(node.local_odom)
            and finite_odometry(node.local_odom[-1]),
            5,
            "local odometry unavailable for route progress diagnostics",
        )
        rpp_branch_evidence = rpp_branch_selection_gate(node, runtime)
        orientation = node.odom[-1].pose.pose.orientation
        robot_heading_deg = math.degrees(math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        ))
        yaw_policy_evidence = compare_yaw_policies(
            node, runtime,
            (float(node.odom[-1].pose.pose.position.x),
             float(node.odom[-1].pose.pose.position.y)),
            robot_heading_deg,
        )
        tangent = yaw_policy_evidence["policies"]["route_tangent"]
        incoming = yaw_policy_evidence["policies"]["terminal_incoming"]
        if (tangent["self_intersections"] > incoming["self_intersections"]
                or tangent["length_m"] > incoming["length_m"] + 2.0):
            raise RuntimeError(f"route tangent yaw worsened the baseline plan topology: {yaw_policy_evidence}")
        initial_state = call(node, node.state, GetRouteMissionState.Request())
        if not initial_state.ok:
            raise RuntimeError(f"route state handshake failed: {initial_state.error}")
        # The planner/controller preflight runs before this mission and may
        # legitimately emit safety zero while no route owns navigation.
        node.final.clear()
        node.final_stamped.clear()
        accepted_at = time.monotonic()
        result = call(node, node.set, request_from_pose(node.odom[-1].pose.pose))
        acceptance_latency_s = time.monotonic() - accepted_at
        if not result.ok: raise RuntimeError(result.error)
        wait(
            node,
            lambda: mission_is_active_or_raise(state_poller),
            12,
            "route preparation did not become ACTIVE",
            stimulate=state_poller.poll,
            observe=lambda: {
                **state_poller.evidence(),
                "status": getattr(state_poller.latest, "status", "unavailable"),
            },
        )
        wait(
            node,
            lambda: node.mission_paths and node.chunks,
            10,
            "route debug paths unavailable",
        )
        global_progress_start = node.odom[-1]
        local_progress_start = node.local_odom[-1]
        progress_started_at = time.monotonic()
        node.progress_trace.clear()
        node.next_progress_sample_at = 0.0
        scenario = os.environ.get("SMOKE_ROUTE_SCENARIO", "open").lower()
        if scenario == "loop":
            predicate = lambda: mission_started_second_loop_or_raise(node, state_poller)
            timeout_s = 120
            description = "route did not enter the second loop iteration"
        elif scenario in ("takeover", "restart", "cancel"):
            predicate = lambda: (
                route_event(node, "ROUTE_CHECKPOINT_REACHED", 0) is not None
                or mission_is_active_or_raise(state_poller) is False
            )
            timeout_s = 50
            description = "route did not acknowledge the soft checkpoint before takeover"
        elif scenario == "horizon":
            predicate = lambda: mission_crossed_chunk_transition_or_raise(state_poller)
            timeout_s = 85
            description = "synthetic subgoal did not advance to the real checkpoint"
        else:
            predicate = lambda: mission_crossed_chunk_transition_or_raise(state_poller)
            timeout_s = 50
            description = "route did not cross a real multi-pose chunk transition"
        try:
            wait(
                node,
                predicate,
                timeout_s,
                description,
                stimulate=lambda: node.sample_route_progress(
                    state_poller,
                    global_progress_start,
                    local_progress_start,
                    progress_started_at,
                ),
                observe=lambda: {
                    **state_poller.evidence(),
                    "scenario": scenario,
                    "status": getattr(state_poller.latest, "status", "unavailable"),
                    "reached": getattr(state_poller.latest, "reached_checkpoint_count", -1),
                    "loop_iteration": getattr(state_poller.latest, "loop_iteration", -1),
                    "dispatches": node.dispatch_evidence(),
                    "progress_samples": len(node.progress_trace),
                    "latest_progress": node.progress_trace[-1] if node.progress_trace else None,
                },
            )
            if scenario == "action":
                wait(
                    node,
                    lambda: route_event(node, "ROUTE_WAYPOINT_ACTION_STARTED", 1) is not None,
                    10,
                    "action checkpoint did not start",
                )
                wait(
                    node,
                    lambda: route_event(node, "ROUTE_WAYPOINT_ACTION_FINISHED", 1) is not None,
                    10,
                    "action checkpoint did not finish",
                )
            elif scenario in ("takeover", "restart"):
                wait(
                    node,
                    lambda: route_event(node, "ROUTE_CHECKPOINT_REACHED", 0) is not None,
                    20,
                    "soft checkpoint was not acknowledged before takeover",
                )
                takeover = call(node, node.manual, SetManualMode.Request(enabled=True))
                if not takeover.ok:
                    raise RuntimeError(f"manual takeover was rejected: {takeover.error}")
                wait(
                    node,
                    lambda: state_poller.latest is not None and state_poller.latest.status == "PAUSED",
                    10,
                    "manual takeover did not pause the route",
                    stimulate=state_poller.poll,
                )
                release = call(node, node.manual, SetManualMode.Request(enabled=False))
                if not release.ok:
                    raise RuntimeError(f"manual takeover release was rejected: {release.error}")
            elif scenario == "cancel":
                cancel_index = len(node.final)
                result = call(node, node.cancel, CancelRouteMission.Request())
                if not result.ok:
                    raise RuntimeError(f"pair cancellation failed: {result.error}")
                scenario_cancelled = True
                wait(
                    node,
                    lambda: state_poller.latest is not None
                    and state_poller.latest.status == "CANCELLED",
                    10,
                    "pair cancellation did not reach CANCELLED",
                    stimulate=state_poller.poll,
                )
        except RuntimeError as exc:
            state = state_poller.latest or initial_state
            health = node.path_health[-1].reason if node.path_health else "unavailable"
            telemetry = node.telemetry[-1] if node.telemetry else None
            nav_result = "unavailable" if telemetry is None else telemetry.nav_result_text
            event = node.events[-1] if node.events else None
            event_text = "unavailable" if event is None else f"{event.code}: {event.message}"
            raise RuntimeError(
                f"{exc}; status={state.status}; reason={state.blocked_reason_text!r}; "
                f"path_health={health}; nav_result={nav_result!r}; last_event={event_text!r}"
            ) from exc
        state = state_poller.latest
        if scenario == "horizon":
            dispatches = node.dispatch_evidence()
            synthetic_terminals = [item for item in dispatches
                                   if item.get("synthetic_offsets")
                                   and item["synthetic_offsets"][-1]
                                   == len(item.get("input_indices", [])) - 1]
            if not synthetic_terminals:
                raise RuntimeError("long leg did not use a synthetic terminal")
            reached = [
                {detail.key: detail.value for detail in event.details}.get("input_index")
                for event in node.events if event.code == "ROUTE_CHECKPOINT_REACHED"
            ]
            if reached.count("0") != 1 or reached.count("1") != 1:
                raise RuntimeError(f"synthetic subgoal changed checkpoint credits: {reached}")
            first_dispatch, second_dispatch = dispatches[:2]
            if any(
                first_dispatch["stamp_ns"] <= stamp_ns < second_dispatch["stamp_ns"]
                and command.source == CmdVelFinal.SOURCE_SAFETY
                and command.brake_pct > 0
                for stamp_ns, command in node.final_stamped
            ):
                raise RuntimeError("safety brake occurred before synthetic subgoal handoff")
        if state.active_chunk_size:
            target = int(state.current_target_index)
            if (scenario != "horizon" and
                    (target >= len(state.mission_key_flags) or
                     not state.mission_key_flags[target])):
                raise RuntimeError("active chunk ends at a synthetic point")
        if not any(
            message.source == CmdVelFinal.SOURCE_AUTO for message in node.final
        ):
            raise RuntimeError("route did not reach command chain")
        if scenario not in ("action", "takeover", "restart", "cancel", "horizon") and any(
            message.source == CmdVelFinal.SOURCE_SAFETY
            and message.brake_pct > 0
            for message in node.final
        ):
            raise RuntimeError("route braked between contiguous chunks")
        if scenario == "restart":
            paused_id = state.mission_id
            replacement = call(node, node.set, request_from_pose(node.odom[-1].pose.pose))
            if not replacement.ok or not replacement.preparation_id:
                raise RuntimeError(f"replacement route rejected: {replacement.error}")
            wait(
                node,
                lambda: state_poller.latest is not None
                and state_poller.latest.preparation_id == replacement.preparation_id
                and state_poller.latest.mission_id != paused_id
                and mission_is_active_or_raise(state_poller),
                12,
                "the paused route was not replaced",
                stimulate=state_poller.poll,
            )
            state = state_poller.latest
            if os.environ.get("SMOKE_HYBRID_DISPATCH") == "true":
                new_id = state.mission_id

                def replacement_done():
                    current = state_poller.latest
                    if (not new_id or current.mission_id != new_id
                            or current.status in ("CANCELLED", "ABORTED", "PAUSED")):
                        raise RuntimeError("replacement mission interrupted")
                    return current.status == "COMPLETED"

                wait(node, replacement_done, 55, "replacement did not complete",
                     stimulate=state_poller.poll)
                state = state_poller.latest
                credits = []
                for event in node.events:
                    if event.code == "ROUTE_CHECKPOINT_REACHED":
                        fields = {v.key: v.value for v in event.details}
                        if fields.get("mission_id") == new_id:
                            credits.append(int(fields["input_index"]))
                replacement_result = dict(old=paused_id, new=new_id, status=state.status,
                                          credits=credits)
                if credits != [0, 1, 2]:
                    raise RuntimeError(f"unexpected replacement credits: {credits}")
        if (not scenario_cancelled and scenario != "takeover"
                and state.status != "COMPLETED"):
            result = call(node, node.cancel, CancelRouteMission.Request())
            if not result.ok: raise RuntimeError(result.error)
            wait(
                node,
                lambda: state_poller.latest is not None and state_poller.latest.status == "CANCELLED",
                5,
                "route was not cancelled",
                stimulate=state_poller.poll,
                observe=lambda: {
                    **state_poller.evidence(),
                    "status": getattr(state_poller.latest, "status", "unavailable"),
                },
            )
        if scenario_cancelled:
            until = time.monotonic() + .6
            wait(node, lambda: time.monotonic() >= until, 2., "cancel observation timed out")
            window = node.final[cancel_index:]
            first = next((i for i, m in enumerate(window)
                          if m.source == CmdVelFinal.SOURCE_SAFETY and m.brake_pct == 100), None)
            if first is None or any(m.source == CmdVelFinal.SOURCE_AUTO for m in window[first:]):
                raise RuntimeError("route cancellation lacked a sustained brake boundary")
        print("Route executor simulation smoke test passed")
        success = True
        return 0
    except Exception as exc:
        failure = exc
        raise
    finally:
        runtime.finish(success, error=failure, evidence={
            "replacement": locals().get("replacement_result"),
            "odometry": len(node.odom),
            "local_odometry": len(node.local_odom),
            "mission_paths": len(node.mission_paths),
            "chunks": len(node.chunks),
            "plans": len(node.plans),
            "geometry": node.geometry_evidence(),
            "rpp_branch_selection": rpp_branch_evidence,
            "yaw_policy_comparison": locals().get("yaw_policy_evidence", {}),
            "dispatches": node.dispatch_evidence(),
            "scenario": os.environ.get("SMOKE_ROUTE_SCENARIO", "open"),
            "action_events": [
                event.code for event in node.events
                if event.code.startswith("ROUTE_WAYPOINT_ACTION_")
            ],
            "final_commands": len(node.final),
            "first_checkpoint_progress_trace": node.progress_trace,
            "last_course_heading": (
                node.course_heading_debug[-1]
                if node.course_heading_debug
                else None
            ),
            "last_orientation_selection": (
                node.orientation_selection_debug[-1]
                if node.orientation_selection_debug
                else None
            ),
            "global_costmaps": len(node.global_costmaps),
            "local_costmaps": len(node.local_costmaps),
            "set_route_acceptance_latency_s": acceptance_latency_s,
            "state_poller": state_poller.evidence(),
            "last_status": getattr(state_poller.latest, "status", "unavailable"),
            "last_path_health": getattr(node.path_health[-1], "reason", "unavailable") if node.path_health else "unavailable",
            "last_nav_result": getattr(node.telemetry[-1], "nav_result_text", "unavailable") if node.telemetry else "unavailable",
            "last_nav_event": ({"code": node.events[-1].code, "message": node.events[-1].message} if node.events else None),
        })
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
