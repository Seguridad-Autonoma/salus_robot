"""Simulation-only executor adapter for testing checkpoint-preserving FollowPath handoff."""

from math import hypot

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticStatus
from nav2_msgs.action import ComputePathThroughPoses, FollowPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from salus_interfaces.msg import PathHealth
from salus_interfaces.srv import EvaluatePathHealth
from salus_navigation.blocked_waypoint import eligible_checkpoint
from salus_navigation.route_chunker import build_chunk, limit_chunk_to_horizon, next_start
from salus_navigation.route_executor_node import RouteExecutorNode, chunk_goal_request
from salus_navigation.route_model import RoutePhase


class SimHandoffExecutor(RouteExecutorNode):
    """Exercise the actual route, waypoint and preference machinery in Gazebo."""

    def __init__(self):
        super().__init__()
        if not self.get_parameter("use_sim_time").value:
            raise RuntimeError("This executor requires simulation time")
        self.gazebo_pose = False
        self.create_subscription(Odometry, "/simulation/ground_truth", self._gazebo_pose, 10)
        self.compute = ActionClient(self, ComputePathThroughPoses, "/compute_path_through_poses")
        self.follow = ActionClient(self, FollowPath, "/follow_path")
        self.evaluate = self.create_client(EvaluatePathHealth, "/path_health/evaluate")
        self.preview = self.create_client(EvaluatePathHealth, "/path_health/preview")
        self.follow_handle = self.follow_result = self.work = self.health_check = None
        self.active_path = None
        self.next_chunk = None
        self.attempted = False
        self.crossing = False
        self.prepared_path = None
        self.last_check = 0.0
        self.future_deadline = None
        self.validation_ready_at = 0.0
        self.validation_delay = float(self.declare_parameter("sim_future_validation_delay_s", 0.0).value)
        if not 0.0 <= self.validation_delay <= 15.0:
            raise ValueError("sim_future_validation_delay_s must be between 0 and 15")
        self.create_timer(0.05, self._handoff_tick)

    def _gazebo_pose(self, _message):
        self.gazebo_pose = True

    def _event_handoff(self, code, **details):
        self._event(DiagnosticStatus.OK, code, "simulation handoff",
                    chunk_id=self._mission.chunk_id, **details)

    def _send_confirmed_chunk(self, request, *, require_validated_path=False):
        if require_validated_path:
            self._cancel_experiment()
            self._event_handoff("ROUTE_HANDOFF_STANDARD_RECOVERY")
            return super()._send_confirmed_chunk(request, require_validated_path=True)
        if self.prepared_path is not None and self.next_chunk == self._chunk:
            self.active_path = self.prepared_path
            self.prepared_path = self.next_chunk = None
            self.attempted = False
            self._target_offset = len(self._chunk.waypoints) - 1
            self._prepare_checkpoint_tracker()
            return
        if not self.gazebo_pose:
            self._pause("SIM_HANDOFF_UNSUPPORTED_ROUTE")
            return
        self._prepare_checkpoint_tracker()
        self.attempted = False
        self.next_chunk = self.prepared_path = None
        self._goal_request_pending = True
        self._plan(request, "initial")

    def _plan(self, request, kind):
        goals = [self._entry_pose((x, y), yaw) for x, y, yaw in
                 zip(request.map_xs, request.map_ys, request.yaws_deg)]
        self._event_handoff("ROUTE_HANDOFF_PLAN_REQUESTED", kind=kind)
        goal = ComputePathThroughPoses.Goal(goals=goals, planner_id="GridBased")
        self.work = (kind + "_accepted", self.compute.send_goal_async(goal), goals)

    def _preference_points(self):
        points = super()._preference_points()
        if self.next_chunk is not None and self._mission.phase == RoutePhase.ACTIVE:
            return points + tuple((p.map_x, p.map_y) for p in self.next_chunk.waypoints)
        return points

    def _select_next(self):
        route = self._mission.prepared
        start = next_start(route, self._chunk)
        if start == 0 or start >= len(route.waypoints):
            return None
        if not eligible_checkpoint(self._chunk.waypoints[-1]):
            return None
        chunk = build_chunk(
            route, start, self._mission.loop_iteration, mode=self._route_execution_mode,
            adaptive_dense_leg_max_m=self._adaptive_dense_leg_max_m,
            adaptive_dense_horizon_m=self._adaptive_dense_horizon_m)
        if chunk is None or not all(eligible_checkpoint(p) for p in chunk.waypoints):
            return None
        return limit_chunk_to_horizon(
            route, chunk, robot_xy=(self._pose.x, self._pose.y),
            max_goal_distance_m=self._nav_goal_horizon_m)

    def _advance(self):
        if self.prepared_path is self.active_path and self.prepared_path is not None and self.next_chunk is not None:
            # Preserve the ordinary boundary event and tracker. The accepted
            # FollowPath goal already owns the continuation in this experiment.
            self._mission.target_index = self.next_chunk.start
            self._mission.chunk_id += 1
            self._chunk = self.next_chunk
            self._publish_paths()
            self._send_confirmed_chunk(None)
            return
        if self.attempted:
            self._pause("SIM_HANDOFF_CONTINUATION_UNAVAILABLE")
            return
        super()._advance()

    def _pause(self, reason, *, cancel_goal=True):
        self._event_handoff("ROUTE_HANDOFF_PAUSED", reason=reason)
        self._cancel_experiment()
        super()._pause(reason, cancel_goal=cancel_goal)

    def _cancel(self, request, response):
        with self._lock:
            self._cancel_experiment()
            return super()._cancel(request, response)

    def _cancel_experiment(self):
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
        if self.work is not None and self.work[0] in ("start_follow", "switch_follow"):
            self.work[1].add_done_callback(self._cancel_late_entry_plan)
        self.follow_handle = self.follow_result = self.work = self.health_check = None
        self.next_chunk = self.prepared_path = self.active_path = None
        self.attempted = False
        self.crossing = False
        self.future_deadline = None

    def _handoff_tick(self):
        with self._lock:
            if self._mission.phase != RoutePhase.ACTIVE or not self._pose_sample_is_fresh():
                return
            now = self._steady_now()
            if self.future_deadline is not None and now >= self.future_deadline:
                self.work = None
                self._reject("future", "handoff_deadline_expired")
            if self.work is not None and self.work[1].done() and (
                self.work[0] != "future_checked" or now >= self.validation_ready_at
            ):
                kind, pending, data = self.work
                self.work = None
                try:
                    self._step(kind, pending.result(), data)
                except Exception as error:
                    self._pause(f"SIM_HANDOFF_ERROR: {error}")
                    return
            if self.follow_result is None or (
                self.work is not None and self.work[0] == "switch_follow"
            ):
                return
            if self.follow_result.done():
                if self.crossing:
                    self._pause("SIM_HANDOFF_JOIN_NOT_REACHED")
                    return
                status = self.follow_result.result().status
                self.follow_handle = self.follow_result = self.active_path = None
                if status == GoalStatus.STATUS_SUCCEEDED:
                    if self.next_chunk is not None:
                        self.work = None
                        self._reject("future", "terminal_reached_before_handoff")
                    self._apply_terminal_result("succeeded")
                else:
                    self._pause("SIM_HANDOFF_ACTIVE_PATH_STOPPED")
                return
            self._watch_active_path()
            if self._mission.phase != RoutePhase.ACTIVE:
                return
            endpoint = self._chunk.waypoints[-1]
            distance = hypot(self._pose.x - endpoint.map_x, self._pose.y - endpoint.map_y)
            # A loop can pass near its terminal before traversing the chunk.
            # Require ordered visits to its intermediate checkpoints before
            # publishing or planning a continuation from this position.
            tracker = self._checkpoint_tracker
            if not self.attempted and distance <= 8.0 and tracker is not None and tracker.complete:
                candidate = self._select_next()
                if candidate is not None:
                    self.attempted = True
                    self.next_chunk = candidate
                    self.future_deadline = now + 3.0
                    self._publish_preference_path()
            if self.crossing:
                if distance <= 2.5:
                    self.crossing = False
                    self._complete_current_chunk("sim_handoff")
                    self._event_handoff("ROUTE_HANDOFF_COMMITTED")
                return
            if self.work is not None or self.next_chunk is None:
                return
            if self.prepared_path is None and self.attempted is True and self._preference_is_applied():
                self.attempted = "requested"
                request = chunk_goal_request(self.next_chunk, self._mission.prepared)
                # Keep the join in the prepared path until odometry credits it.
                request.map_xs = [endpoint.map_x, *request.map_xs]
                request.map_ys = [endpoint.map_y, *request.map_ys]
                request.yaws_deg = [endpoint.yaw_deg, *request.yaws_deg]
                self._plan(request, "future")
            elif self.prepared_path is not None and distance <= 4.0:
                if self._checkpoint_tracker is not None and not self._checkpoint_tracker.complete:
                    return
                path, goal = self.prepared_path
                self.work = ("revalidated", self.preview.call_async(
                    EvaluatePathHealth.Request(path=path, goals=[goal])), path)

    def _watch_active_path(self):
        if self.health_check is not None and self.health_check.done():
            verdict = self.health_check.result().health
            self.health_check = None
            if verdict.state == PathHealth.STOP_AND_WAIT:
                self._pause(f"SIM_HANDOFF_ACTIVE_PATH_BLOCKED: {verdict.reason}")
                return
        now = self._steady_now()
        if self.health_check is None and now - self.last_check >= 0.25:
            self.last_check = now
            chunk = self.next_chunk if self.crossing else self._chunk
            first_pending = 0
            for offset, index, iteration in chunk.checkpoint_occurrences:
                if (self._mission.mission_id, iteration, index) not in self._reached_occurrences:
                    break
                first_pending = offset + 1
            goals = [self._entry_pose((point.map_x, point.map_y), point.yaw_deg)
                     for point in chunk.waypoints[first_pending:]]
            self.health_check = self.evaluate.call_async(EvaluatePathHealth.Request(
                path=self.active_path, goals=goals, context=EvaluatePathHealth.Request.ACTIVE))

    def _step(self, kind, result, data):
        if kind.endswith("_accepted"):
            if result.accepted:
                self.work = (kind.replace("_accepted", "_planned"), result.get_result_async(), data)
            else:
                self._reject(kind)
        elif kind.endswith("_planned"):
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self._reject(kind, f"planner_action_status_{result.status}")
                return
            path = result.result.path
            client = self.evaluate if kind == "initial_planned" else self.preview
            request = EvaluatePathHealth.Request(
                path=path, goals=data, context=EvaluatePathHealth.Request.CANDIDATE)
            if kind == "future_planned":
                self.validation_ready_at = self._steady_now() + self.validation_delay
            self.work = (kind.replace("_planned", "_checked"), client.call_async(request), (path, data[-1]))
        elif kind.endswith("_checked"):
            if result.health.state != PathHealth.KEEP_PATH:
                self._reject(kind, result.health.reason)
            elif kind == "initial_checked":
                self._send_follow("start_follow", data[0])
            else:
                self.prepared_path = data
                self.future_deadline = None
                self._event_handoff("ROUTE_HANDOFF_PREPARED")
        elif kind == "revalidated":
            if result.health.state != PathHealth.KEEP_PATH:
                self._reject(kind, result.health.reason)
            else:
                self._send_follow("switch_follow", data)
        elif kind in ("start_follow", "switch_follow"):
            if not result.accepted:
                self._pause("SIM_HANDOFF_FOLLOW_REJECTED")
                return
            self.follow_handle = result
            self.follow_result = result.get_result_async()
            self.active_path = data
            self._goal_request_pending = False
            if kind == "switch_follow":
                self.prepared_path = data
                self.crossing = True

    def _send_follow(self, kind, path):
        self.work = (kind, self.follow.send_goal_async(
            FollowPath.Goal(path=path, controller_id="FollowPath")), path)

    def _reject(self, kind, reason="planner_rejected"):
        if kind.startswith("initial"):
            self._pause(f"SIM_HANDOFF_INITIAL_REJECTED: {reason}")
        else:
            self.next_chunk = self.prepared_path = None
            self.future_deadline = None
            self._event_handoff("ROUTE_HANDOFF_DISCARDED", reason=reason)


def main():
    rclpy.init()
    node = SimHandoffExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
