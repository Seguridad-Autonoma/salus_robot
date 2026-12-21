"""Closed-loop Nav2 FollowPath + protected global EKF in a networkless container."""
from contextlib import ExitStack
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as Route
import rclpy
from rclpy.action import ActionClient
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus, NavTelemetry
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
import yaml

from salus_localization.gnss_initialization_guard import GnssInitializationGuard


def center(x):
    return 1.5*(1-math.cos(math.pi*max(0., min(x, 18.))/18.))


def run(case):
    g = GnssInitializationGuard()
    g.mode = 'active'
    if case == 'reference':
        # Negative control confined to this isolated test process.
        g.continuity.advance = lambda *args: False
    tf = TransformBroadcaster(g)
    local = g.create_publisher(Odometry, '/odometry/local_global', 10)
    odom = g.create_publisher(Odometry, '/odometry/local', 10)
    commands, pauses, states = [], [], []
    g.create_subscription(Twist, '/cmd_vel', commands.append, 10)
    g.create_subscription(Bool, '/localization/gnss_guard/pause_due', pauses.append, 10)
    g.status_pub = type('Recorder', (), {'publish': staticmethod(states.append)})()
    action = ActionClient(g, FollowPath, '/follow_path')
    lifecycle = g.create_client(ChangeState, '/controller_server/change_state')
    assert lifecycle.wait_for_service(timeout_sec=10)
    pending = None
    phase = 0
    route = Route()
    route.header.frame_id = 'map'
    for i in range(101):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = i*.2
        p.pose.position.y = center(i*.2)
        p.pose.orientation.w = 1.
        route.poses.append(p)
    x = y = theta = v = rate = worst = 0.
    start = time.monotonic()
    sent_step = stopped = None
    recovered = False
    handle = result = None
    for i in range(800):
        stamp = g.get_clock().now().to_msg()
        elapsed = (i-sent_step)*.05 if sent_step is not None else -1
        if phase < 2 and (pending is None or pending.done()):
            if pending is not None:
                assert pending.result().success
            req = ChangeState.Request()
            req.transition.id = (1, 3)[phase]
            pending = lifecycle.call_async(req)
            phase += 1
        if phase == 2 and pending.done():
            assert pending.result().success
            phase = 3
        if g.estimate:
            p = g.estimate.pose.pose
            t = TransformStamped()
            t.header.frame_id = 'map'
            t.header.stamp = stamp
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = p.position.x
            t.transform.translation.y = p.position.y
            t.transform.rotation = p.orientation
            tf.sendTransform(t)
        if sent_step is not None and pending.done() and handle is None:
            handle = pending.result()
            assert handle.accepted
            result = handle.get_result_async()
        if stopped is None and any(a.data for a in pauses):
            assert case in ('long', 'silent') and g.policy.fault_reason == 'dead_reckoning_limit'
            stopped = elapsed
            print('pause', elapsed, x, g.continuity.distance)
            cancel = handle.cancel_goal_async()
        target = commands[-1].linear.x if commands and stopped is None else 0.
        v += min(.05, max(-.05, target-v))
        rate = v*max(-.45, min(.45, commands[-1].angular.z/target)) if target > .01 else 0.
        theta += rate*.05
        x += v*.05*math.cos(theta)
        y += v*.05*math.sin(theta)
        for a in (-.17, 1.10):
            for b in (-.43, .43):
                px = x+a*math.cos(theta)-b*math.sin(theta)
                py = y+a*math.sin(theta)+b*math.cos(theta)
                worst = max(worst, abs(py-center(px)))
        if case == 'reference' and worst >= 1.:
            print('REFERENCE footprint crossed edge', elapsed, x, y, worst)
            return
        assert worst < 1., (case, x, y, worst)
        outage = (case == 'brief' and (4 <= i*.05 < 6 or 4 <= elapsed < 6)
                  or case == 'gap' and 4 <= elapsed < 6
                  or case in ('long', 'silent', 'reference') and elapsed >= 4)
        g.on_nav(NavTelemetry(goal_active=sent_step is not None))
        drive = DriveTelemetry()
        drive.stamp = stamp
        drive.fresh = drive.speed_valid = True
        drive.speed_mps_measured = v
        g.on_drive(drive)
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'base_footprint'
        imu.angular_velocity.z = rate
        g.on_imu(imu)
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = 'odom'
        m.child_frame_id = 'base_footprint'
        m.twist.twist.linear.x = v
        m.twist.twist.angular.z = rate + (.018 if outage and v else 0.)
        for j in (0, 7, 35):
            m.twist.covariance[j] = .001
        local.publish(m)
        odom.publish(m)
        if i % 10 == 0 and not (case in ('silent', 'gap', 'reference') and outage):
            r = GnssRtkStatus()
            r.header.stamp = stamp
            r.fix_quality = r.RTK_FLOAT if outage else r.RTK_FIXED
            g.on_rtk(r)
            fix = NavSatFix()
            fix.header.stamp = stamp
            fix.position_covariance[0] = fix.position_covariance[4] = .01
            g.on_fix(fix)
            jump = case == 'brief' and 6 <= elapsed < 6.5
            gps = Odometry()
            gps.header.frame_id = 'map'
            gps.header.stamp = stamp
            gps.pose.pose.position.x = x
            gps.pose.pose.position.y = y + (2.391 if jump else 0.)
            gps.pose.covariance[0] = gps.pose.covariance[7] = .01
            g.on_position(gps)
            if jump:
                assert g.policy.last_reason == 'position_discrepancy'
            if not outage and not jump and (i < 80 or (v > .5 and x >= 18.)):
                imu.orientation.z = math.sin(theta/2)
                imu.orientation.w = math.cos(theta/2)
                imu.orientation_covariance[8] = .01
                g.on_heading(imu)
            if elapsed > 7 and g.policy.state.value == 'TRACKING':
                recovered = True
            print(i, phase, g.policy.state.value, g.policy.route_heading_count, x, y, worst)
        if case == 'brief' and i == 120:
            assert not g.policy.route_ready(g.now())
        if case in ('brief', 'gap') and elapsed == 5.5:
            assert g.policy.state.value == 'DEGRADED'
        if 2 < elapsed < 11 and stopped is None:
            assert v > .2, ('interruption', elapsed, v)
        if i >= 150 and sent_step is None and phase == 3 and action.server_is_ready():
            fields = {v.key: v.value for v in states[-1].status[0].values}
            assert fields['route_ready'] == 'True', fields
            sent_step = i
            pending = action.send_goal_async(FollowPath.Goal(path=route))
        if result and result.done() and v == 0.:
            if case in ('long', 'silent'):
                assert stopped and cancel.done() and result.result().status == GoalStatus.STATUS_CANCELED
            else:
                assert recovered and not stopped and result.result().status == GoalStatus.STATUS_SUCCEEDED
                assert x >= 19.
            assert case != 'reference', 'negative control unexpectedly stayed inside'
            print('PASS', case, x, y, 'minimum margin', 1-worst, 'pause', stopped)
            return
        until = start+(i+1)*.05
        while time.monotonic() < until:
            rclpy.spin_once(g, timeout_sec=.002)
    raise AssertionError('route timeout')


def main(case):
    if {name for _, name in socket.if_nameindex()} != {'lo'}:
        raise SystemExit('Requires docker --network none')
    if case not in ('normal', 'brief', 'gap', 'long', 'silent', 'reference'):
        raise SystemExit('Expected normal, brief, gap, long, silent or reference')
    rclpy.init()
    cfg = yaml.safe_load(Path('src/salus_navigation/config/nav2_core_no_obstacles_sim.yaml').read_text())
    ctrl = cfg['controller_server']['ros__parameters']
    ctrl.update(use_sim_time=False)
    ctrl['general_goal_checker'].update(plugin='nav2_controller::SimpleGoalChecker',
                                        xy_goal_tolerance=.65, yaw_goal_tolerance=.5)
    cost = cfg['local_costmap']['local_costmap']['ros__parameters']
    cost.update(use_sim_time=False, global_frame='map', plugins=['inflation_layer'])
    with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
        path = Path(tmp)/'nav.yaml'
        path.write_text(yaml.safe_dump({k: cfg[k] for k in ('controller_server', 'local_costmap')}))
        for binary, args in [('nav2_controller/controller_server', ['--params-file', str(path)]),
                             ('robot_localization/ekf_node', [
                                 '-r', '__node:=salus_global_ekf', '--params-file',
                                 'src/salus_localization/config/localization_global_real.yaml',
                                 '-p', 'publish_tf:=false', '-p', 'odom1:=/localization/gnss_guarded',
                                 '-p', 'imu1:=/localization/heading_guarded',
                                 '-r', 'odometry/filtered:=/odometry/global'])]:
            proc = stack.enter_context(subprocess.Popen(['/opt/ros/humble/lib/'+binary, '--ros-args', *args]))
            stack.callback(proc.terminate)
        run(case)
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1])
