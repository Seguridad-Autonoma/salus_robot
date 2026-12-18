import threading
from concurrent.futures import Future as CompletedFuture
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Log

from salus_interfaces.srv import GetNavState
from salus_navigation.nav_command_server import NavCommandServer
from salus_navigation.planner_failure import PlannerFailureEvidence


class FakeHandle:
    accepted = True

    def __init__(self, on_cancel=None):
        self.cancel_calls = 0
        self.on_cancel = on_cancel
        self.result_callbacks = []

    def cancel_goal_async(self):
        self.cancel_calls += 1
        if self.on_cancel is not None:
            self.on_cancel()
        return SimpleNamespace()

    def get_result_async(self):
        return SimpleNamespace(add_done_callback=self.result_callbacks.append)


class Future:
    def __init__(self, value):
        self.value = value

    def result(self):
        return self.value


def make_server(*, handle=None, pending=False, manual=False, timeout_s=0.01):
    server = object.__new__(NavCommandServer)
    server._cancelled_epoch = None
    server._brake_until = 0.0
    server._lock = threading.Lock()
    server._experimental_collision_hold = False
    server._goal_epoch = 3
    server._planner_failure = PlannerFailureEvidence()
    server._planner_failure.begin_goal(3)
    server._navigation_failure_code = ""
    server._navigation_failure_component = ""
    server._goal_pending = pending
    server._goal_handle = handle
    server._goal_cancel_requested = False
    server._goal_cancel_reason = ""
    server._goal_terminal_event = threading.Event()
    if not pending and handle is None:
        server._goal_terminal_event.set()
    server._goal_result_status = GoalStatus.STATUS_UNKNOWN
    server._goal_result_text = "navigating" if handle is not None else "sending navigation goal"
    server._goal_result_event_id = 10
    server._suppress_success_brake = False
    server._cancel_result_timeout_s = timeout_s
    server._arbiter = SimpleNamespace(
        manual_enabled=manual,
        manual_command=None,
    )
    server._last_fix = None
    server._last_safe = None
    server._publish = lambda _message: None
    server._start_brake_hold = lambda _duration, _pct: None
    event_ids = iter(range(14, 1000))
    server._event = lambda *_args, **_kwargs: next(event_ids)
    server.get_logger = lambda: SimpleNamespace(error=lambda _message: None)
    server._goal_in_keepout = lambda _x, _y: False
    server._navigate_client = SimpleNamespace(server_is_ready=lambda: True)
    reset_result = CompletedFuture()
    reset_result.set_result(SimpleNamespace())
    server._path_guard_client = SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda _request: reset_result)
    return server


def terminal_future(status):
    return Future(SimpleNamespace(status=status))


def test_get_state_returns_terminal_result_atomically() -> None:
    server = make_server(handle=FakeHandle())
    server._on_goal_result(terminal_future(GoalStatus.STATUS_SUCCEEDED), 3)

    response = NavCommandServer._on_get_state(
        server,
        GetNavState.Request(),
        GetNavState.Response(),
    )

    assert response.ok
    assert not response.goal_active
    assert response.nav_result_status == GoalStatus.STATUS_SUCCEEDED
    assert response.nav_result_text == "succeeded"
    assert response.nav_result_event_id == 14


def test_successful_route_handoff_publishes_terminal_telemetry_immediately() -> None:
    server = make_server(handle=FakeHandle())
    server._suppress_success_brake = True
    observations = []
    server._publish_telemetry = lambda: observations.append(
        (server._goal_result_event_id, server._goal_result_text, server._goal_active_locked())
    )
    server._start_brake_hold = lambda *_: observations.append("unexpected brake")

    server._on_goal_result(terminal_future(GoalStatus.STATUS_SUCCEEDED), 3)

    assert observations == [(14, "succeeded", False)]


def test_planner_log_is_reported_on_matching_goal_abort() -> None:
    server = make_server(handle=FakeHandle())
    server._on_rosout(Log(name="planner_server", msg="GridBased: failed to create plan"))
    server._on_goal_result(terminal_future(GoalStatus.STATUS_ABORTED), 3)
    assert server._navigation_failure_code == "NO_VALID_PATH"
    assert server._navigation_failure_component == "planner_server"


def test_abort_without_planner_evidence_remains_generic() -> None:
    server = make_server(handle=FakeHandle())
    server._on_goal_result(terminal_future(GoalStatus.STATUS_ABORTED), 3)
    assert server._navigation_failure_code == ""


def test_cancel_keeps_goal_active_until_terminal_result() -> None:
    handle = FakeHandle()
    server = make_server(handle=handle)

    was_active, completed = server._cancel_goal(
        "cancelled by service", apply_brake=False, wait_terminal=False
    )

    assert was_active
    assert not completed
    assert handle.cancel_calls == 1
    assert server._goal_active_locked()
    assert server._goal_handle is handle
    assert server._goal_cancel_requested
    assert server._goal_result_text == "cancelling: cancelled by service"

    server._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)

    assert not server._goal_active_locked()
    assert server._goal_handle is None
    assert not server._goal_cancel_requested
    assert server._goal_terminal_event.is_set()
    assert server._goal_result_text == "cancelled"


def test_replacement_dispatches_only_after_previous_goal_is_terminal() -> None:
    server = make_server()
    handle = FakeHandle(
        on_cancel=lambda: server._on_goal_result(
            terminal_future(GoalStatus.STATUS_CANCELED), 3
        )
    )
    server._goal_handle = handle
    server._goal_terminal_event.clear()
    dispatched = []
    server._map_pose = lambda x, y, yaw: (x, y, yaw)
    def record_dispatch(poses, epoch, _client, action, **_kwargs):
        dispatched.append((poses, epoch, action))
        return ""
    server._send_map_goals = record_dispatch

    error = server._request_map_goal(
        4.0, -2.0, 15.0, suppress_success_brake=False
    )

    assert error == ""
    assert handle.cancel_calls == 1
    assert dispatched == [([(4.0, -2.0, 15.0)], 4, "NavigateToPose")]
    assert server._goal_pending
    assert server._goal_epoch == 4
    assert not server._goal_terminal_event.is_set()


def test_replacement_is_rejected_if_previous_cancel_does_not_finish() -> None:
    handle = FakeHandle()
    server = make_server(handle=handle, timeout_s=0.001)
    dispatched = []
    server._send_map_goal = lambda *args: dispatched.append(args)

    error = server._request_map_goal(
        4.0, -2.0, 15.0, suppress_success_brake=False
    )

    assert error.startswith(
        "previous navigation goal cancellation did not reach a terminal state"
    )
    assert handle.cancel_calls == 1
    assert not dispatched
    assert server._goal_active_locked()
    assert server._goal_cancel_requested


def test_pending_goal_is_cancelled_when_acceptance_arrives_during_manual_takeover() -> None:
    server = make_server(pending=True, manual=True)
    was_active, completed = server._cancel_goal(
        "manual takeover", apply_brake=False, wait_terminal=False
    )
    assert was_active
    assert not completed

    handle = FakeHandle()
    server._on_goal_response(Future(handle), 3)

    assert server._goal_handle is handle
    assert server._goal_active_locked()
    assert handle.cancel_calls == 1
    assert len(handle.result_callbacks) == 1

    handle.result_callbacks[0](
        terminal_future(GoalStatus.STATUS_CANCELED)
    )

    assert not server._goal_active_locked()
    assert server._goal_terminal_event.is_set()


def test_terminal_result_event_id_does_not_advance_on_unrelated_events() -> None:
    server = make_server(handle=FakeHandle())

    server._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)

    assert server._goal_result_text == "cancelled"
    assert server._goal_result_event_id == 14

    unrelated_event_id = server._event(
        0, "UNRELATED_EVENT", "must not re-identify the old terminal result"
    )
    assert unrelated_event_id == 15
    assert server._goal_result_event_id == 14


def test_waypoint_bypass_arms_active_brake_only_after_terminal_goal():
    from std_srvs.srv import Trigger
    from salus_interfaces.msg import CmdVelFinal, ControllerPathEvent
    from salus_navigation.nav_command_server import CommandArbiter

    server = make_server(handle=FakeHandle())
    server._arbiter = CommandArbiter(manual_timeout_s=.4, monitor_timeout_s=1.)
    server._restart_plan_sequence = 7
    stamp = ControllerPathEvent().stamp
    stamp.sec = 10
    server.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp))
    commands = []
    server._publish = commands.append

    def arm():
        return server._on_hold_for_waypoint_bypass(Trigger.Request(), Trigger.Response())

    assert not arm().success
    assert not commands
    server._goal_handle = None
    server._arbiter.set_manual_mode(True)
    assert not arm().success
    assert not commands
    server._arbiter.set_manual_mode(False)
    assert arm().success
    assert server._collision_event.plan_sequence == 7
    assert server._collision_event.stamp.sec == 10
    assert commands[-1].brake_pct == 100
    assert commands[-1].source == CmdVelFinal.SOURCE_SAFETY


def test_expired_geographic_request_rejected_before_conversion(monkeypatch):
    from salus_interfaces.srv import SetNavGoalLL

    monkeypatch.setattr("salus_navigation.nav_command_server.time.monotonic_ns", lambda: 10)
    server = make_server()
    reply = server._on_set_goal(
        SetNavGoalLL.Request(dispatch_deadline_steady_ns=10), SetNavGoalLL.Response()
    )
    assert not reply.ok
    assert reply.error == "navigation goal dispatch deadline expired"
    assert not server._goal_active_locked()


def test_deadline_expiring_during_path_reset_prevents_action_dispatch(monkeypatch):
    ticks = iter((9, 10))
    monkeypatch.setattr("salus_navigation.nav_command_server.time.monotonic_ns", lambda: next(ticks))
    server = make_server()
    server._map_pose = lambda *_args: PoseStamped()

    error = server._request_map_goals(
        [(4.0, -2.0, 15.0)], suppress_success_brake=False, dispatch_deadline_steady_ns=10
    )

    assert error == "navigation goal dispatch deadline expired"
    assert not server._goal_active_locked()
    assert server._goal_terminal_event.is_set()


def moving_server(*, polo=False):
    from geometry_msgs.msg import Twist
    from salus_navigation.nav_command_server import CommandArbiter

    node = make_server(handle=FakeHandle())
    node._arbiter = CommandArbiter(manual_timeout_s=.4, monitor_timeout_s=1.)
    node._arbiter.set_scan_received(10., source_age_s=0.)
    node._now_s = lambda: 10.
    node._polo_motion = polo
    node._experimental_collision_hold = polo
    node._waypoint_hold_id = ""
    node._restart_permission = None
    node._restart_wait_reason = ""
    node._motion_state = ""
    node._odom_lock = threading.Lock()
    node._restart_odometry = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0)),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=1.26))))
    node._odom_received_ns = 10_000_000_000
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
    node._brake_cancel = None
    node._brake_hold_hz = 10.
    commands = []
    node._publish = commands.append
    request = Twist()
    request.linear.x = 1.6
    request.angular.z = -.1
    return node, commands, request


def test_cancel_prevents_late_auto_before_and_after_terminal_even_with_fresh_polo_odom(monkeypatch):
    monkeypatch.setattr(threading.Thread, "start", lambda self: None)
    for polo in (False, True):
        node, commands, request = moving_server(polo=polo)
        node._on_safe(request)
        assert commands.pop().twist.linear.x == 1.6
        node._goal_handle.on_cancel = lambda: node._on_safe(request)
        assert node._cancel_goal("service", apply_brake=True, wait_terminal=True) == (True, False)
        node._on_safe(request)
        node._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)
        node._on_safe(request)
        assert commands and all(c.brake_pct == 100 and c.twist.linear.x == 0. for c in commands)


def test_only_fresh_accepted_goal_reopens_auto_after_cancel():
    node, commands, request = moving_server()
    node._cancel_goal("replace", apply_brake=False)
    node._on_goal_result(terminal_future(GoalStatus.STATUS_SUCCEEDED), 3)
    node._goal_epoch = 4
    node._goal_pending = True
    node._on_safe(request)
    node._on_goal_response(Future(FakeHandle()), 3)
    node._on_safe(request)
    node._on_goal_response(Future(SimpleNamespace(accepted=False)), 4)
    node._on_safe(request)
    assert not commands
    node._goal_epoch = 5
    node._goal_pending = True
    node._on_goal_response(Future(FakeHandle()), 5)
    node._on_safe(request)
    assert commands.pop().twist.linear.x == 1.6


def test_cancel_pending_goal_cannot_rearm_on_late_acceptance_or_manual_release():
    node, commands, request = moving_server()
    node._goal_handle, node._goal_pending = None, True
    node._cancel_goal("takeover", apply_brake=False)
    node._on_goal_response(Future(FakeHandle()), 3)
    node._on_safe(request)
    node._arbiter.set_manual_mode(True)
    node._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)
    node._arbiter.set_manual_mode(False)
    node._on_safe(request)
    assert not commands


def test_brake_service_precedes_cancel_as_on_recorded_route(monkeypatch):
    from salus_interfaces.srv import BrakeNav, CancelNavGoal

    node, commands, request = moving_server(polo=True)
    del node._start_brake_hold
    now = [10.]
    node._now_s = lambda: now[0]
    # Freeze only the repeating worker. Admission must not depend on its scheduling.
    monkeypatch.setattr(threading.Thread, "start", lambda self: None)
    node._on_safe(request)
    assert commands.pop().twist.linear.x == 1.6
    node._on_brake(BrakeNav.Request(duration_s=.25, brake_pct=100), BrakeNav.Response())
    now[0] += .027
    node._on_safe(request)
    assert len(commands) == 1 and commands.pop().brake_pct == 100
    node._goal_handle.on_cancel = lambda: node._on_safe(request)
    response = node._on_cancel_goal(CancelNavGoal.Request(), CancelNavGoal.Response())
    assert not response.ok
    assert len(commands) == 1 and commands[0].brake_pct == 100
    now[0] = 10.099
    node._on_safe(request)
    node._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)
    now[0] = 10.157
    node._on_safe(request)
    now[0] = 11.
    node._arbiter.set_scan_received(now[0], source_age_s=0.)
    node._on_safe(request)
    assert len(commands) == 1 and node._last_safe is None


def test_external_cancellation_and_idle_service_cannot_be_undone_by_late_auto():
    from salus_interfaces.srv import CancelNavGoal

    node, commands, request = moving_server()
    node._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)
    node._on_safe(request)
    assert not commands
    node, commands, request = moving_server()
    node._goal_handle = None
    assert node._on_cancel_goal(CancelNavGoal.Request(), CancelNavGoal.Response()).ok
    node._on_safe(request)
    assert not commands


def test_new_goal_waits_for_brake_expiry_and_requires_new_safe_sample(monkeypatch):
    from salus_interfaces.msg import CmdVelFinal

    node, commands, request = moving_server()
    monkeypatch.setattr(threading.Thread, "start", lambda self: None)
    node._cancel_goal("service", apply_brake=True)
    node._on_goal_result(terminal_future(GoalStatus.STATUS_CANCELED), 3)
    node._goal_epoch = 4
    node._goal_pending = True
    node._on_goal_response(Future(FakeHandle()), 4)
    node._on_safe(request)
    assert node._last_safe is None
    assert all(c.source == CmdVelFinal.SOURCE_SAFETY for c in commands)
    node._now_s = lambda: 10.41
    request.linear.x = .25
    node._on_safe(request)
    assert commands[-1].twist.linear.x == .25
