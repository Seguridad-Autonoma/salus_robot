from threading import Lock
from functools import partial

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from types import SimpleNamespace
from unittest.mock import Mock

from salus_interfaces.msg import CmdVelFinal
from salus_navigation.nav_command_server import CommandArbiter, NavCommandServer
from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import RoutePhase
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def clock():
    return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9))


def test_fault_stops_once_and_manual_release_needs_fault_clear():
    node = SimpleNamespace(
        get_clock=clock, _lock=Lock(), _localization_paused=False, _localization_fault_active=False,
        _arbiter=SimpleNamespace(stop=CommandArbiter.stop, manual_enabled=False),
        _publish=Mock(), _cancel_goal=Mock(), _event=Mock(), _goal_active_locked=lambda: False,
    )
    NavCommandServer._on_localization_pause(node, Bool(data=True))
    NavCommandServer._on_localization_pause(node, Bool(data=True))
    assert node._localization_paused
    assert node._publish.call_args.args[0].brake_pct == 100
    node._cancel_goal.assert_called_once_with("GNSS localization discrepancy", apply_brake=False, block_idle=True)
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
        get_clock=clock, _lock=Lock(), _localization_paused=False, _localization_fault_active=False,
        _preparation_epoch=0, _preparation=None, _preparation_rejection='',
        _pause=Mock(), _dispatch=Mock(), _mission=SimpleNamespace(phase=RoutePhase.PAUSED),
    )
    node._clear_localization_hold_locked = partial(RouteExecutorNode._clear_localization_hold_locked, node)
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


def sample(**overrides):
    values = dict(mode="active", state="TRACKING", route_ready="True",
                  stationary="True", pause_latched="False")
    values.update(overrides)
    msg = DiagnosticArray(status=[DiagnosticStatus(name="salus/gnss_guard", values=[
        KeyValue(key=k, value=v) for k, v in values.items() if v is not None])])
    msg.header.stamp.sec = 1
    return msg


@pytest.mark.parametrize("adapter", [NavCommandServer, RouteExecutorNode])
def test_auto_release_requires_new_ready_stopped_sample_and_idle_owner(adapter):
    node = SimpleNamespace(
        _lock=Lock(), get_clock=clock, _localization_paused=True, _localization_fault_active=True,
        _route_start_guard=None, _remote_link_paused=True, _cancelled_epoch=3,
        _mission=SimpleNamespace(phase=RoutePhase.PAUSED), _preparation_rejection="ROUTE_LOCALIZATION_PAUSED",
        _arbiter=SimpleNamespace(manual_enabled=False), _goal_active_locked=lambda: False,
        _dispatch=Mock(), _publish=Mock(),
    )
    node._clear_localization_hold_locked = partial(RouteExecutorNode._clear_localization_hold_locked, node)
    observe = partial(adapter._on_guard_status, node)
    observe(sample())
    assert node._localization_paused
    adapter._on_localization_pause(node, Bool(data=False))
    observe(sample())  # same timestamp as clearance
    assert node._localization_paused
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2*10**9))
    observe(sample())  # stale
    assert node._localization_paused
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=12*10**8))
    adapter._on_localization_pause(node, Bool(data=False))  # repeated heartbeat
    for overrides in [dict(mode="shadow"), dict(state="WAIT_HEADING"), dict(route_ready="False"),
                      dict(stationary="False"), dict(stationary=None), dict(pause_latched="True")]:
        msg = sample(**overrides)
        msg.header.stamp.nanosec = 100000000
        observe(msg)
        assert node._localization_paused
    msg = sample()
    msg.header.stamp.nanosec = 100000000
    node._arbiter.manual_enabled = True
    node._mission.phase = RoutePhase.ACTIVE
    observe(msg)
    assert node._localization_paused
    node._arbiter.manual_enabled = False
    node._goal_active_locked = lambda: True
    node._mission.phase = RoutePhase.PREPARING
    observe(msg)
    assert node._localization_paused
    node._goal_active_locked = lambda: False
    node._mission.phase = RoutePhase.PAUSED
    observe(msg)
    observe(msg)
    assert not node._localization_paused
    if adapter is RouteExecutorNode:
        assert not node._preparation_rejection
    assert node._remote_link_paused and node._cancelled_epoch == 3
    assert node._mission.phase == RoutePhase.PAUSED
    node._dispatch.assert_not_called()
    node._publish.assert_not_called()
