from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

from salus_interfaces.msg import CmdVelFinal
from salus_navigation.nav_command_server import CommandArbiter, NavCommandServer
from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import RoutePhase
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def test_fault_stops_once_and_release_needs_fault_clear_and_operator():
    node = SimpleNamespace(
        _lock=Lock(), _localization_paused=False, _localization_fault_active=False,
        _arbiter=SimpleNamespace(stop=CommandArbiter.stop, manual_enabled=False),
        _publish=Mock(), _cancel_goal=Mock(), _event=Mock(), _goal_active_locked=lambda: False,
    )
    NavCommandServer._on_localization_pause(node, Bool(data=True))
    NavCommandServer._on_localization_pause(node, Bool(data=True))
    assert node._localization_paused
    assert node._publish.call_args.args[0].brake_pct == 100
    node._cancel_goal.assert_called_once()
    response = NavCommandServer._release_localization_pause(node, None, Trigger.Response())
    assert not response.success
    NavCommandServer._on_localization_pause(node, Bool(data=False))
    assert node._localization_paused
    response = NavCommandServer._release_localization_pause(node, None, Trigger.Response())
    assert response.success and not node._localization_paused


def test_localization_pause_blocks_auto_motion():
    node = SimpleNamespace(_localization_paused=True, _final_pub=Mock())
    motion = CmdVelFinal(source=CmdVelFinal.SOURCE_AUTO)
    motion.twist.linear.x = 1.2
    NavCommandServer._publish(node, motion)
    assert node._final_pub.publish.call_args.args[0].twist.linear.x == 0.0
    motion.brake_pct = 20
    NavCommandServer._publish(node, motion)
    stopped = node._final_pub.publish.call_args.args[0]
    assert stopped.twist.linear.x == 0.0 and stopped.brake_pct == 20


def test_route_fault_pauses_and_release_never_dispatches():
    node = SimpleNamespace(
        _lock=Lock(), _localization_paused=False, _localization_fault_active=False,
        _preparation_epoch=0, _preparation=None, _preparation_rejection='',
        _pause=Mock(), _dispatch=Mock(), _mission=SimpleNamespace(phase=RoutePhase.PAUSED),
    )
    RouteExecutorNode._on_localization_pause(node, Bool(data=True))
    node._pause.assert_called_once_with('ROUTE_LOCALIZATION_PAUSED', cancel_goal=False)
    assert not RouteExecutorNode._release_localization_pause(node, None, Trigger.Response()).success
    RouteExecutorNode._on_localization_pause(node, Bool(data=False))
    assert node._localization_paused
    assert RouteExecutorNode._release_localization_pause(node, None, Trigger.Response()).success
    node._dispatch.assert_not_called()
    assert node._mission.phase == RoutePhase.PAUSED


def test_route_requires_current_active_guard_before_dispatch():
    from salus_navigation.route_executor_node import RouteStartGuard
    gate = RouteStartGuard()
    assert not gate.ready(12., 19.)
    gate.update(12., 19., {'mode': 'shadow', 'route_ready': 'True'})
    assert not gate.ready(12., 19.)
    gate.update(12., 19., {'mode': 'active', 'route_ready': 'True'})
    assert gate.ready(12.1, 19.1)
    assert not gate.ready(13., 19.1)
    assert not gate.ready(12.1, 20.)
    assert not gate.ready(1., 19.1)
    gate.update(12.2, 19.2, {'mode': 'active', 'route_ready': 'False'})
    assert not gate.ready(12.2, 19.2)


def test_guard_lost_during_conversion_rejects_before_dispatch():
    node = SimpleNamespace(_route_start_guard=object(), _route_start_ready=lambda: False,
                           _reject_preparation=Mock(), _dispatch=Mock())
    job = {"epoch": 3}
    RouteExecutorNode._activate_prepared(node, job)
    node._reject_preparation.assert_called_once_with(job, "localization_not_ready")
    node._dispatch.assert_not_called()


def test_route_rejects_before_conversion_with_no_guard_sample():
    from salus_interfaces.srv import SetRouteMissionLL
    from salus_navigation.route_executor_node import RouteStartGuard
    node = SimpleNamespace(_lock=Lock(), _route_start_guard=RouteStartGuard(),
                           _route_start_ready=lambda: False)
    request = SetRouteMissionLL.Request()
    request.lats, request.lons = [0., .001], [0., 0.]
    request.yaws_deg = [0., 0.]
    request.loop = True
    result = RouteExecutorNode._set(node, request, SetRouteMissionLL.Response())
    assert not result.ok and result.error == "localization_not_ready"
