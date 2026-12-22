"""Deterministic route recovery policy with no ROS dependencies."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
from math import hypot, inf

from .route_model import PreparedRoute, RouteChunk, RoutePhase


def pending_checkpoint_suffix(
    chunk: RouteChunk, reached_occurrences: set[tuple[int, int]],
) -> RouteChunk:
    """Keep only the uncredited suffix of this exact finite request.

    Occurrences are (loop_iteration, input_index). An out-of-order credit
    cannot authorize skipping an earlier checkpoint.
    """
    cut = 0
    iterations = chunk.checkpoint_iterations
    if iterations and len(iterations) != len(chunk.checkpoint_offsets):
        raise ValueError("checkpoint iteration count does not match chunk")
    for offset, input_index, iteration in chunk.checkpoint_occurrences:
        if (iteration, input_index) not in reached_occurrences:
            break
        cut = offset + 1
    if cut >= len(chunk.waypoints):
        return chunk  # Terminal completion is handled by the executor.
    consumed = sum(offset < cut for offset in chunk.checkpoint_offsets)
    pending_iterations = iterations[consumed:] if iterations else ()
    next_iteration = (
        chunk.checkpoint_occurrences[consumed][2]
        if consumed < len(chunk.checkpoint_occurrences)
        else (chunk.checkpoint_occurrences[-1][2] if consumed else chunk.iteration)
    )
    # Preserve rolling dispatch even when only a suffix needs replanning.
    return replace(
        chunk, waypoints=chunk.waypoints[cut:], iteration=next_iteration,
        checkpoint_iterations=pending_iterations,
    )


class RecoveryState(str, Enum):
    CLEAR = "CLEAR"
    PENDING = "PENDING"
    WAITING_DATA = "WAITING_DATA"
    WAITING_RETRY = "WAITING_RETRY"
    RECOVERING = "RECOVERING"
    NEEDS_OPERATOR = "NEEDS_OPERATOR"


class RecoveryAction(str, Enum):
    NONE = "NONE"
    CANCEL_AND_BRAKE = "CANCEL_AND_BRAKE"
    BEGIN_RETRY = "BEGIN_RETRY"
    RESUME = "RESUME"


def profile_change_allowed(phase: RoutePhase, recovery_state: RecoveryState) -> bool:
    """A failed route awaiting an operator has no active navigation goal."""
    return (phase not in (RoutePhase.ACTIVE, RoutePhase.PAUSED)
            or recovery_state == RecoveryState.NEEDS_OPERATOR)


@dataclass(frozen=True)
class RecoveryObservation:
    now_s: float
    path_state: int = 0
    path_reason: str = ""
    path_wait_remaining_s: float = 0.0
    nav_failure_code: str = ""
    collision_stop: bool = False
    tf_fresh: bool = True
    costmap_fresh: bool = True
    data_reason: str = ""
    progress_m: float | None = None
    optional_prefix: bool = False


@dataclass(frozen=True)
class RecoveryDecision:
    state: RecoveryState
    action: RecoveryAction = RecoveryAction.NONE
    reason: str = ""
    attempt: int = 0
    wait_remaining_s: float = 0.0


@dataclass(frozen=True)
class ReanchorResolution:
    requested_index: int
    resolved_index: int
    reanchored: bool
    reason: str
    distance_m: float = inf


BLOCKING_FAILURE_CODES = frozenset({
    "NO_VALID_PATH", "CONTROLLER_COLLISION", "COLLISION_STOP",
    "COLLISION_STOP_ACTIVE", "SMOOTHED_PATH_COLLISION", "RECOVERY_FAILED",
    "RECOVERY_OFF_GRID", "COSTMAP_CLEAR_TIMEOUT", "NAV_ABORTED",
})


def candidate_rejected(reason: str) -> bool:
    return reason.startswith("candidate_invalid:") and not is_costmap_data_issue(reason)


def is_costmap_data_issue(reason: str) -> bool:
    return reason.removeprefix("candidate_invalid:") in {
        "costmap_unavailable", "costmap_stale", "costmap_frame_mismatch",
    }


class BlockedRecoveryPolicy:
    """Classify observations and own the single retry budget for a mission."""

    def __init__(self, *, persistence_s: float = 1.5,
                 retry_wait_s: float = 5.0, max_attempts: int = 3,
                 short_clearance_retry: bool = False) -> None:
        self.short_clearance_retry = short_clearance_retry
        self.persistence_s = max(0.0, float(persistence_s))
        self.retry_wait_s = max(0.0, float(retry_wait_s))
        self.max_attempts = max(0, int(max_attempts))
        self.reset()

    def reset(self) -> None:
        self.state = RecoveryState.CLEAR
        self.reason = ""
        self.attempt = 0
        self._pending_since: float | None = None
        self._retry_at: float | None = None
        self._resume_state = RecoveryState.CLEAR
        self._resume_reason = ""
        self._maneuver_remaining_s = 0.0

    def observe(self, observation: RecoveryObservation) -> RecoveryDecision:
        now = float(observation.now_s)
        # Maneuver admission already owns its total deadline. Never use the
        # obstacle retry/reanchor flow or geometric credit to escape this hold.
        if self.state == RecoveryState.NEEDS_OPERATOR:
            return self._decision(now)
        if observation.path_reason.startswith("maneuver:"):
            _, phase, cause = observation.path_reason.split(":", 2)
            self.reason = cause
            self._maneuver_remaining_s = observation.path_wait_remaining_s
            if phase == "NEEDS_OPERATOR":
                self.state = RecoveryState.NEEDS_OPERATOR
                return self._decision(now, RecoveryAction.CANCEL_AND_BRAKE)
            self.state = RecoveryState.WAITING_DATA
            self._resume_state, self._resume_reason = RecoveryState.CLEAR, ""
            return self._decision(now)
        # An in-flight retry owns its result until validation or a terminal
        # Nav2 result. Data stops still apply inside the path guard.
        if self.state == RecoveryState.RECOVERING:
            return self._decision(now)
        if observation.data_reason or not observation.tf_fresh or not observation.costmap_fresh:
            reason = observation.data_reason or (
                "TF_STALE" if not observation.tf_fresh else "COSTMAP_STALE"
            )
            if self.state != RecoveryState.WAITING_DATA:
                self._resume_state = self.state
                self._resume_reason = self.reason
            self.state, self.reason = RecoveryState.WAITING_DATA, reason
            return self._decision(now)

        if self.state == RecoveryState.WAITING_DATA:
            resumed = self._resume_state
            self.state = resumed if resumed != RecoveryState.WAITING_DATA else RecoveryState.CLEAR
            self.reason = self._resume_reason
            if self.state == RecoveryState.CLEAR and not self._blocking_reason(observation):
                return self._decision(now, RecoveryAction.RESUME)

        if self.state == RecoveryState.WAITING_RETRY:
            reason = self._blocking_reason(observation)
            if candidate_rejected(reason):
                self.reason = reason
            if self._retry_at is None or now < self._retry_at:
                return self._decision(now)
            if self.attempt >= self.max_attempts:
                self.state = RecoveryState.NEEDS_OPERATOR
                return self._decision(now)
            self.attempt += 1
            self.state = RecoveryState.RECOVERING
            return self._decision(now, RecoveryAction.BEGIN_RETRY)

        reason = self._blocking_reason(observation)
        if not reason:
            self.state, self.reason, self._pending_since = RecoveryState.CLEAR, "", None
            return self._decision(now)
        # A terminal planning failure on a disposable guide is not a
        # failed attempt at the real checkpoint. Keep its full retry budget.
        if (observation.optional_prefix and not observation.collision_stop
                and reason in ("NO_VALID_PATH", "candidate_invalid:clearance_degraded")
                and self.state == RecoveryState.CLEAR and self.attempt == 0):
            self.state, self.reason = RecoveryState.RECOVERING, reason
            return self._decision(now, RecoveryAction.BEGIN_RETRY)
        if self.state != RecoveryState.PENDING or self.reason != reason:
            self.state, self.reason = RecoveryState.PENDING, reason
            self._pending_since = now
            return self._decision(now)
        pending_since = self._pending_since if self._pending_since is not None else now
        if now - float(pending_since) < self.persistence_s:
            return self._decision(now)
        if self.max_attempts == 0:
            self.state = RecoveryState.NEEDS_OPERATOR
            return self._decision(now, RecoveryAction.CANCEL_AND_BRAKE)
        self.state = RecoveryState.WAITING_RETRY
        # Gazebo experiment: keep the separate retry and its admission checks.
        delay = self.retry_wait_s
        if (self.short_clearance_retry and self.attempt == 0 and not observation.collision_stop
                and reason == "candidate_invalid:clearance_degraded"):
            delay = min(delay, 0.5)
        self._retry_at = now + delay
        return self._decision(now, RecoveryAction.CANCEL_AND_BRAKE)

    def defer_retry_for_data(self, *, now_s: float, reason: str) -> RecoveryDecision:
        if self.state != RecoveryState.RECOVERING:
            raise RuntimeError("cannot defer a retry that is not active")
        self.attempt = max(0, self.attempt - 1)
        self._resume_state, self._resume_reason = RecoveryState.WAITING_RETRY, self.reason
        self.state, self.reason = RecoveryState.WAITING_DATA, reason
        self._retry_at = now_s
        return self._decision(now_s)

    def finish_retry(self, *, now_s: float, accepted: bool,
                     reason: str = "", require_operator: bool = False) -> RecoveryDecision:
        if self.state != RecoveryState.RECOVERING:
            raise RuntimeError("retry result received while recovery is not active")
        if accepted:
            self.state, self.reason, self._retry_at = RecoveryState.CLEAR, "", None
            return self._decision(now_s, RecoveryAction.RESUME)
        self.reason = reason or self.reason or "RETRY_REJECTED"
        if require_operator or self.attempt >= self.max_attempts:
            self.state = RecoveryState.NEEDS_OPERATOR
        else:
            self.state = RecoveryState.WAITING_RETRY
            self._retry_at = float(now_s) + self.retry_wait_s
        return self._decision(now_s, RecoveryAction.CANCEL_AND_BRAKE)

    def snapshot(self, now_s: float) -> RecoveryDecision:
        """Return observable state without advancing timers or transitions."""
        return self._decision(now_s)

    def _decision(self, now_s: float,
                  action: RecoveryAction = RecoveryAction.NONE) -> RecoveryDecision:
        remaining = (self._maneuver_remaining_s
                     if self.state == RecoveryState.WAITING_DATA
                     and self.reason in ("PLANNER_LOOP", "PLANNER_U_TURN", "MANEUVER_GEOMETRY_INVALID")
                     else 0.0)
        if self.state == RecoveryState.WAITING_RETRY and self._retry_at is not None:
            remaining = max(0.0, self._retry_at - float(now_s))
        return RecoveryDecision(self.state, action, self.reason, self.attempt, remaining)

    @staticmethod
    def _blocking_reason(observation: RecoveryObservation) -> str:
        code = str(observation.nav_failure_code or "")
        if code and candidate_rejected(observation.path_reason):
            return observation.path_reason
        if code in BLOCKING_FAILURE_CODES:
            return code
        if observation.collision_stop:
            return "COLLISION_STOP_ACTIVE"
        return ""


def resolve_forward_reanchor(route: PreparedRoute, *, current_index: int,
                             robot_x: float | None, robot_y: float | None,
                             tolerance_m: float = 8.0,
                             max_index: int | None = None) -> ReanchorResolution:
    """Choose a nearby point without moving backwards in the active lap."""
    points = route.waypoints
    if not points:
        return ReanchorResolution(current_index, current_index, False, "empty_route")
    current = max(0, min(int(current_index), len(points) - 1))
    if robot_x is None or robot_y is None:
        return ReanchorResolution(current, current, False, "pose_unavailable")
    # Do not wrap here. A loop may wrap only after the executor has crossed
    # its closure and advanced loop_iteration.
    upper = len(points) - 1 if max_index is None else max(
        current, min(int(max_index), len(points) - 1)
    )
    candidates = range(current, upper + 1)
    nearest = min(candidates, key=lambda index:
                  ((points[index].map_x or 0.0) - robot_x) ** 2
                  + ((points[index].map_y or 0.0) - robot_y) ** 2)
    distance = (((points[nearest].map_x or 0.0) - robot_x) ** 2
                + ((points[nearest].map_y or 0.0) - robot_y) ** 2) ** 0.5
    if distance > max(0.0, float(tolerance_m)):
        return ReanchorResolution(current, current, False, "no_forward_match", distance)
    return ReanchorResolution(current, nearest, nearest != current,
                              "forward_match" if nearest != current else "already_anchored",
                              distance)


def checkpoint_within_tolerance(*, checkpoint_x: float | None,
                                checkpoint_y: float | None,
                                robot_x: float | None,
                                robot_y: float | None,
                                tolerance_m: float) -> bool:
    """Return explicit geometric evidence that the pending checkpoint was reached."""
    if None in (checkpoint_x, checkpoint_y, robot_x, robot_y):
        return False
    return hypot(
        float(checkpoint_x) - float(robot_x),
        float(checkpoint_y) - float(robot_y),
    ) <= max(0.0, float(tolerance_m))
