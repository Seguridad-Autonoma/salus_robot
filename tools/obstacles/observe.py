"""Passive ROS recorder plus fixture-only Gazebo events in the isolated container."""
import json
import math
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as Plan
from rcl_interfaces.msg import Log
import rclpy
from rclpy.qos import qos_profile_sensor_data
from salus_interfaces.msg import ControllerPathEvent, CmdVelFinal, DriveTelemetry, NavEvent, PathHealth, WaypointArrival
from sensor_msgs.msg import LaserScan

from fixture import model
from metrics import fire, matched

case = json.loads(Path('/trial/case.json').read_text())
rclpy.init()
node = rclpy.create_node('obstacle_observer')
pending = case.get('trigger')
adoption = None
plans = {}
accepted = None
preview = None
last_scan = -1
odom = None
aborted = None


def stamp(s):
    return s.sec + s.nanosec * 1e-9


def now():
    return node.get_clock().now().nanoseconds * 1e-9


def log(key, *values):
    print(json.dumps([now(), time.time(), key, *values], allow_nan=False), flush=True)


def change():
    global pending
    barrier = pending == 'wp2'
    create = pending == 'x12' or barrier
    pending = None
    name = f"box{len(case['edges'])}"
    if barrier:
        name = 'return_barrier'
    if create:
        op, kind = 'create', 'EntityFactory'
        req = 'sdf: "<sdf version=\'1.8\'>' + model(name, case['barrier'] if barrier else case['boxes'][0]) + '</sdf>"'
    else:
        op, kind, req = 'remove', 'Entity', f'name: "{name}" type: MODEL'
    log("fixture_request", op)
    r = subprocess.Popen(['ign', 'service', '-s', '/world/salus_empty/'+op,
                        '--reqtype', 'ignition.msgs.'+kind, '--reptype', 'ignition.msgs.Boolean',
                        '--timeout', '3000', '--req', req], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    deadline = time.monotonic()+6

    def poll():
        if r.poll() is None:
            if time.monotonic() < deadline:
                return
            r.kill()
        timer.cancel()
        stdout, stderr = r.communicate()
        log('trigger' if r.returncode == 0 and 'data: true' in stdout else 'trigger_error',
            op, stdout, stderr)

    # Keep collecting 50 Hz poses while the separate Gazebo client is running.
    timer = node.create_timer(.02, poll)


def pose(m):
    p = m.pose.pose
    q = p.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    log('truth', p.position.x, p.position.y, yaw, m.twist.twist.linear.x, stamp(m.header.stamp))
    if fire(pending, p.position.x, False):
        change()


def roslog(m):
    global adoption
    if 'SUCCESSOR_ADOPTION ' in m.msg:
        adoption = now()
    if any(k in m.msg for k in ('SUCCESSOR_', 'SLOW_REPLAN', 'POLO_MOTION', 'SALUS_PLAN ')) or m.level >= 30:
        log('notice', m.name, m.msg)


def check_removal():
    # PLAN_ADOPTED does not populate waypoint. Join on the exact plan stamp.
    if pending != 'adopted_successor' or adoption is None:
        return
    if accepted in plans:
        received, end = plans[accepted]
        if matched(preview, adoption, received, now(), end, case['route'][3]):
            log('matched_successor', accepted, end)
            change()


def plan(m):
    points = [[p.pose.position.x, p.pose.position.y] for p in m.poses]
    key = stamp(m.header.stamp)
    log('plan', points, key, m.header.frame_id)
    if points and m.header.frame_id == 'map':
        if case.get('reentry'):
            goal = case['route'][4]
            i = min(range(len(points)), key=lambda j: math.dist(points[j], goal))
            if math.dist(points[i], goal) <= 1.2:
                q = m.poses[i].pose.orientation
                log('wp3', key, math.degrees(math.atan2(2*q.w*q.z, 1-2*q.z*q.z)))
        plans[key] = (now(), points[-1])
        check_removal()


def event(m):
    global adoption, preview, aborted
    details = {v.key: v.value for v in m.details}
    log('event', m.code, details, stamp(m.stamp))
    if m.code == 'GOAL_RESULT_ABORTED' and details.get('failure_code') == 'NO_VALID_PATH':
        aborted = stamp(m.stamp)
    elif m.code == 'GOAL_REQUESTED':
        aborted = None
    if pending == 'wp2' and m.code == 'ROUTE_CHECKPOINT_REACHED' and details.get('input_index') == '3':
        change()
    if details.get('input_index') == '2':
        if m.code == 'WAYPOINT_BYPASS_PREVIEW_STARTED':
            preview = now()
            adoption = None
        if m.code == 'WAYPOINT_BYPASS_PREVIEW_ACCEPTED' and preview is not None:
            adoption = now()
            check_removal()


def adopted(m):
    global accepted
    if m.kind == WaypointArrival.PLAN_ADOPTED:
        key = stamp(m.plan_stamp)
        log('adopt', m.waypoint.x, m.waypoint.y, key)
        accepted = key
        check_removal()


def scan(m):
    global last_scan
    t = stamp(m.header.stamp)
    hits = []
    if t-last_scan > .25:
        last_scan = t
        hits = [[round(m.angle_min+i*m.angle_increment, 4), round(r, 3)]
                for i, r in enumerate(m.ranges) if m.range_min <= r <= min(20, m.range_max)]
    log('scan', t, m.header.frame_id, hits)


def global_pose(m):
    global odom
    p = m.pose.pose.position
    odom = (p.x, p.y, stamp(m.header.stamp))
    log('odom', *odom)


def observe_approach(m):
    # Independent of the executor's decision. Each abort starts new evidence.
    if aborted is None or m.header.frame_id != 'map':
        return
    grid = costmap_view_from_message(m)
    t = now()
    if not (odom and 0 <= t-odom[2] <= .5 and aborted < grid.stamp_s and 0 <= t-grid.stamp_s < 1):
        log('wp1_approach', grid.stamp_s, False)
        return
    approach.observe(aborted, approach_point(wp1, odom), grid, received_at=t)
    log('wp1_approach', grid.stamp_s, approach.ready_for_preview(aborted, now=t))


def sub(kind, topic, callback):
    node.create_subscription(kind, topic, callback, qos_profile_sensor_data)


sub(Odometry, '/simulation/ground_truth', pose)
sub(Odometry, '/odometry/local', lambda m: log('odom_local', stamp(m.header.stamp)))
sub(Odometry, '/odometry/global', global_pose)
if case.get('reentry') in ('camion', 'retraido'):
    from nav2_msgs.msg import Costmap
    from salus_navigation.blocked_waypoint import WaypointOccupancy, approach_point
    from salus_navigation.path_health import costmap_view_from_message
    from salus_navigation.route_model import RouteWaypoint
    x, y = case['route'][2]
    wp1 = RouteWaypoint(0., 0., 0., 2, map_x=x, map_y=y)
    approach = WaypointOccupancy()
    sub(Costmap, '/global_costmap/costmap_raw', observe_approach)
sub(Plan, '/plan', plan)
if case.get('reentry'):
    sub(ControllerPathEvent, '/controller_server/path_events',
        lambda m: log('controller_plan', stamp(m.path_header.stamp))
        if m.kind == ControllerPathEvent.PLAN_RECEIVED else None)
    sub(Plan, '/route_executor/active_chunk_path',
        lambda m: log('chunk_path', [[p.pose.position.x, p.pose.position.y] for p in m.poses]))
sub(Log, '/rosout', roslog)
sub(WaypointArrival, '/controller_server/waypoint_arrival', adopted)
sub(LaserScan, '/scan_clean', scan)
sub(PathHealth, '/path_health', lambda m: log('health', m.reason,
                                             m.costmap_age_s if math.isfinite(m.costmap_age_s) else None))
sub(NavEvent, '/nav_command_server/events', event)
for topic in ('/cmd_vel', '/cmd_vel_safe'):
    sub(Twist, topic, lambda m, name=topic: log(name, m.linear.x, m.angular.z))
sub(CmdVelFinal, '/cmd_vel_final', lambda m: log('final', m.twist.linear.x, m.brake_pct, m.source))
sub(DriveTelemetry, '/controller/drive_telemetry',
    lambda m: log('drive', m.speed_mps_measured, m.steer_deg_measured, m.brake_applied_pct))
log('observer_version', 4)
rclpy.spin(node)
