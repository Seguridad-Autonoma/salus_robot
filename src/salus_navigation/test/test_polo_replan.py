"""A replanning request never grants a motion permit."""
from unittest.mock import Mock

from builtin_interfaces.msg import Time
from rclpy.time import Time as ClockTime
from salus_interfaces.msg import PathHealth
from salus_interfaces.srv import EvaluatePathHealth
from test_maneuver_adapter import node_fixture, make_path
from test_nav_goal_cancellation import moving_server


def test_request_once_while_braked():
    node, commands, request = moving_server(polo=True)
    node._slow_replan_pub = Mock()
    node.get_logger = Mock()
    node.get_clock = lambda: Mock(now=lambda: ClockTime(seconds=10))
    node._restart_odometry.twist.twist.linear.x = 0.
    node._arbiter.path_health_state = PathHealth.KEEP_PATH
    request.linear.x = 1.
    node._on_safe(request)
    node._on_safe(request)
    node._slow_replan_pub.publish.assert_called_once_with(Time(sec=10))
    assert [cmd.brake_pct for cmd in commands] == [100, 100]
    assert node._restart_permission is None


def test_old_requests_cannot_invalidate_a_newer_plan(monkeypatch):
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
