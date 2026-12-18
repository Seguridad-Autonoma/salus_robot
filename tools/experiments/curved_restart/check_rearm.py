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
