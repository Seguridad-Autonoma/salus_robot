"""Run explicitly with the Gazebo overlay and the navigation test helpers."""
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import LaserScan
from test_waypoint_permit import setup_transition
from salus_navigation.nav_command_server import CommandArbiter, CollisionMonitorState
from salus_interfaces.msg import PathHealth


def stopped():
    _, node, _ = setup_transition()
    node._odom_received_ns = None
    node._waypoint_hold_id = ""
    node._slow_hold_epoch = None
    node._slow_replan_pub = None
    node._restart_permission = None
    node._polo_motion = node._experimental_collision_hold = True
    node._curved_restart = True
    node._experimental_collision_restart = True
    node._restart_plan_sequence = 7
    node._localization_paused = False
    node._arbiter = CommandArbiter(manual_timeout_s=.4, monitor_timeout_s=1.)
    node._arbiter.path_health_reason = "path_healthy"
    node._arbiter.path_health_state = PathHealth.KEEP_PATH
    node._arbiter.set_scan_received(10., source_age_s=.1)
    node._motion_state = ""
    node.get_logger = Mock()
    node._event = Mock()
    node._sim_scan = LaserScan(angle_min=-.36, angle_increment=.01, range_min=.4,
                               range_max=20., ranges=[3.15]*4)
    node._sim_scan.header.frame_id = "base_footprint"
    return node


def command(speed=1.333):
    return Twist(linear=Vector3(x=speed),
                 angular=Vector3(z=speed*.16))


def armed():
    node = stopped()
    node._on_safe(command())
    assert node._slow_hold_epoch == 3 and node._arbiter.predicted_collision_latched
    assert node._publish.call_args.args[0].brake_pct == 100
    from builtin_interfaces.msg import Time
    node._collision_event.stamp = Time(sec=11)
    node._restart_permission = (.16, 9.96, 3, 12_200_000_000)
    return node


def test_launch_consumes_permission_once():
    node = armed()
    node._on_safe(command())
    assert node._publish.call_args.args[0].twist.linear.x == 1.2
    assert node._restart_permission is None and node._slow_hold_epoch is None
    assert not node._arbiter.predicted_collision_latched


@pytest.mark.parametrize("fault", [
    "scan", "odom", "goal", "expired", "manual", "cancel", "stop", "path", "localization",
    "curve", "missing", "critical", "blocked", "hold"])
def test_no_motion_on_fault(fault):
    node = armed()
    cmd = command()
    if fault == "scan":
        node._restart_scan_stamp_ns = 11_749_000_000
    elif fault == "odom":
        node._restart_odometry.header.stamp.sec = 11
    elif fault == "goal":
        node._goal_epoch += 1
    elif fault == "expired":
        node._restart_permission = (.16, 9.96, 3, 12_000_000_000)
    elif fault == "manual":
        node._arbiter.manual_enabled = True
    elif fault == "cancel":
        node._goal_cancel_requested = True
    elif fault == "stop":
        node._arbiter.monitor_action = CollisionMonitorState.STOP
    elif fault == "path":
        node._arbiter.path_health_state = PathHealth.STOP_AND_WAIT
    elif fault == "localization":
        node._localization_paused = True
    elif fault == "curve":
        cmd.angular.z *= -1
    elif fault == "missing":
        node._restart_permission = None
    elif fault == "critical":
        cmd = command(.58)
    elif fault == "blocked":
        node._sim_scan.angle_min = .18
    elif fault == "hold":
        node._waypoint_hold_id = "early-other"
    node._on_safe(cmd)
    assert node._arbiter.predicted_collision_latched
    assert all(call.args[0].twist.linear.x == 0. for call in node._publish.call_args_list)


@pytest.mark.parametrize("speed", [.58, 0., .99, 1.199, 1.6])
def test_only_normal_reduction_can_arm(speed):
    node = stopped()
    node._on_safe(command(speed))
    assert node._slow_hold_epoch is None


def test_does_not_replace_active_bypass_or_moving_command():
    node = stopped()
    node._waypoint_hold_id = "early-pending"
    node._on_safe(command())
    assert node._slow_hold_epoch is None
    node._waypoint_hold_id = ""
    node._restart_odometry.twist.twist.linear.x = .5
    node._on_safe(command())
    assert node._slow_hold_epoch is None
    assert node._publish.call_args.args[0].twist.linear.x == pytest.approx(.99975)


def test_old_plan_cannot_request_a_permission():
    from salus_interfaces.msg import ControllerPathEvent
    node = stopped()
    node._on_safe(command())
    node._restart_client = Mock()
    msg = ControllerPathEvent(plan_sequence=7)
    msg.stamp.sec = 12
    msg.path_header.stamp.sec = 11
    node._request_restart_validation_locked(msg)
    node._restart_plan_sequence = msg.plan_sequence = 8
    node._request_restart_validation_locked(msg)
    node._restart_client.call_async.assert_not_called()


@pytest.mark.parametrize("case", ["blocked", "clear", "stale", "wrong_frame", "empty", "missing"])
def test_timer_rechecks_curved_scan_before_consuming_permission(case):
    # Rectangle misses these points. They lie in the swept zone of the turn.
    from zone import in_slow_zone
    route, _, _ = setup_transition()
    node = stopped()
    node._waypoint_hold_id = "early-1"
    route._permit_pub.publish = node._on_waypoint_permit
    route._publish_bypass_permit()
    node._arbiter.latch_predicted_collision()
    node._restart_pending = None
    node._sim_scan.angle_min = .76
    node._sim_scan.ranges = [4.6] * 11
    assert not in_slow_zone(3.3, 3.2, .3, held=True, stopped=True, validated=False)
    assert in_slow_zone(3.3, 3.2, .3, held=True, stopped=True, validated=True)
    cmd = command(1.2)
    cmd.angular.z = .36
    node._on_safe(cmd)
    assert node._last_safe.linear.x == 1.2
    assert node._publish.call_args.args[0].brake_pct == 100
    node._restart_permission = (.3, 9.99, 3, 12_200_000_000)
    if case == "clear":
        node._sim_scan.angle_min = -.76
    elif case == "stale":
        node._restart_scan_stamp_ns = 11_749_000_000
    elif case == "wrong_frame":
        node._sim_scan.header.frame_id = "map"
    elif case == "empty":
        node._sim_scan.ranges = []
    elif case == "missing":
        node._sim_scan = None
    node._check_early_restart()
    assert node._arbiter.predicted_collision_latched == (case != "clear")
    assert node._publish.call_args.args[0].twist.linear.x == (1.2 if case == "clear" else 0.)
    assert node._event.call_count == int(case == "clear")


def test_scan_gap_during_launch_cannot_resume_into_blocked_turn():
    from nav2_msgs.msg import Costmap

    node = armed()
    node._on_safe(command())
    assert node._publish.call_args.args[0].twist.linear.x == 1.2
    grid = node._phase_grid = Costmap()
    grid.header.frame_id = node._restart_odometry.header.frame_id = "odom"
    grid.header.stamp.sec = 12
    grid.metadata.resolution = .1
    grid.metadata.size_x = grid.metadata.size_y = 100
    grid.metadata.origin.position.x = grid.metadata.origin.position.y = -5.
    grid.data = [0] * 10000
    node._restart_scan_stamp_ns = 11_700_000_000
    node._on_safe(command())
    assert node._publish.call_args.args[0].twist.linear.x == 0.
    assert node._launch_phase is None
    # Fresh returns outside the rectangle but on the sweeping turn.
    node._restart_scan_stamp_ns = 11_940_000_000
    node._sim_scan.angle_min = .40
    node._sim_scan.ranges = [4.] * 11
    node._on_safe(command())
    assert node._publish.call_args.args[0].twist.linear.x == 0.
    assert node._arbiter.predicted_collision_latched
    assert node._restart_permission is None


@pytest.mark.parametrize("fault", ["blocked", "goal", "cancel", "stale", "clear"])
def test_slow_hold_timer_requires_current_arc_and_goal(fault):
    node = armed()
    node._restart_pending = None
    node._last_safe, node._last_safe_stamp_s = command(), 9.99
    if fault == "blocked":
        node._sim_scan.angle_min = .4
        node._sim_scan.ranges = [4.] * 11
    elif fault == "goal":
        node._goal_epoch += 1
    elif fault == "cancel":
        node._goal_cancel_requested = True
    elif fault == "stale":
        node._restart_scan_stamp_ns = 11_740_000_000
    node._check_early_restart()
    node._check_early_restart()
    assert node._event.call_count == int(fault == "clear")
    assert node._arbiter.predicted_collision_latched == (fault != "clear")
    assert node._publish.call_args.args[0].twist.linear.x == (1.2 if fault == "clear" else 0.)


def test_slow_hold_requests_one_new_plan_without_releasing_brake(monkeypatch):
    from builtin_interfaces.msg import Time
    from salus_interfaces.srv import EvaluatePathHealth
    from test_maneuver_adapter import node_fixture, make_path

    server = stopped()
    server._slow_replan_pub = Mock()
    server._on_safe(command())
    server._on_safe(command())
    server._slow_replan_pub.publish.assert_called_once_with(Time(sec=12))
    assert server._arbiter.predicted_collision_latched
    assert server._publish.call_args.args[0].brake_pct == 100
    assert server._restart_permission is None

    health, _, _ = node_fixture(monkeypatch)
    health._restart_evidence_enabled = True
    health._restart_local_grid = None
    health.get_logger = Mock()
    req = EvaluatePathHealth.Request()
    req.path = make_path(((0., 0.), (12., 0.)))

    def evaluate(context, ns):
        req.context = context
        req.path.header.stamp = Time(sec=9, nanosec=ns)
        return health._on_evaluate(req, EvaluatePathHealth.Response()).health.state

    assert evaluate(req.CANDIDATE, 100) == PathHealth.KEEP_PATH
    for stamp in (Time(sec=8), Time(sec=11), Time(sec=9)):
        health._on_slow_replan(stamp)
        assert health._restart_candidate is not None
    hold = Time(sec=9, nanosec=900000000)
    health._on_slow_replan(hold)
    assert health._restart_candidate is None
    assert evaluate(req.ACTIVE, 100) == PathHealth.REPLAN
    assert evaluate(req.CANDIDATE, 950000000) == PathHealth.KEEP_PATH
    health._on_slow_replan(hold)
    assert health._restart_candidate is not None
    assert evaluate(req.ACTIVE, 950000000) == PathHealth.KEEP_PATH
