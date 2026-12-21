"""Synthetic closed loop. Run only inside a fresh Docker --network none namespace."""
import math
import socket
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus
from sensor_msgs.msg import Imu, NavSatFix

from salus_localization.gnss_initialization_guard import GnssInitializationGuard, yaw
from salus_localization.gps_course_heading import GpsCourseHeading
from salus_localization.orientation_source_selector import OrientationSourceSelectorNode


def exercise(*, guard_factory=GnssInitializationGuard, trial=None):
    guard = guard_factory()
    guard.mode = 'active'
    course = GpsCourseHeading(parameter_overrides=[
        Parameter('rtk_status_wire_type', value='gnss_rtk_status'),
        Parameter('gps_topic', value='/salus/gps/fix'),
        Parameter('rtk_status_topic', value='/salus/hardware/gnss_primary/rtk_status'),
        Parameter('odom_topic', value='/odometry/local'),
    ])
    selector = OrientationSourceSelectorNode()
    executor = SingleThreadedExecutor()
    for node in (guard, course, selector):
        executor.add_node(node)
    pubs = {topic: guard.create_publisher(cls, topic, 10) for topic, cls in [
        ('/odometry/local', Odometry), ('/odometry/local_global', Odometry), ('/controller/drive_telemetry', DriveTelemetry),
        ('/salus/hardware/gnss_primary/rtk_status', GnssRtkStatus),
        ('/salus/imu/data', Imu), ('/salus/gps/fix', NavSatFix), ('/odometry/gps', Odometry)]}

    def spin(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.002)

    spin(1.5)
    start = time.monotonic()
    epoch = guard.get_clock().now().nanoseconds
    previous = None
    p = guard.policy
    results = {}
    reports = []
    guard.status_pub = type('Recorder', (), {'publish': staticmethod(reports.append)})()
    restored = 23 if trial else 16
    for step in range((restored+10)*20):
        t = step/20
        stamp = rclpy.time.Time(nanoseconds=epoch+step*50_000_000).to_msg()
        fixed = 4 <= t < 13 or t >= restored
        speed = .92 if 6 <= t < 13 or t >= restored+2 else 0.
        x = .92*(min(7., max(0., t-6))+max(0., t-restored-2))
        if trial:
            speed, x = trial.trajectory(t)
        # Accumulate initial yaw error through local angular velocity only.
        rate = math.radians(41) if 1 <= t < 2 else 0.
        drive = DriveTelemetry()
        drive.stamp = stamp
        drive.fresh = drive.steer_valid = drive.speed_valid = True
        drive.control_source = 'RC'
        drive.speed_mps_measured = speed
        pubs['/controller/drive_telemetry'].publish(drive)
        imu = Imu()
        imu.header.stamp = stamp
        imu.angular_velocity.z = rate
        pubs['/salus/imu/data'].publish(imu)
        local = Odometry()
        local.header.stamp = stamp
        local.header.frame_id = 'odom'
        local.child_frame_id = 'base_footprint'
        local.twist.twist.linear.x = speed+trial.drift(t) if trial else speed
        local.twist.twist.angular.z = rate
        for i in (0, 7, 35):
            local.twist.covariance[i] = .001
        pubs['/odometry/local'].publish(local)
        pubs['/odometry/local_global'].publish(local)
        if step % 10 == 0:
            status = GnssRtkStatus()
            status.header.stamp = stamp
            status.fix_quality = status.RTK_FIXED if fixed else status.RTK_FLOAT
            if trial:
                trial.status(status, t)
            pubs['/salus/hardware/gnss_primary/rtk_status'].publish(status)
            spin(.005)
            fix = NavSatFix()
            fix.header.stamp = stamp
            measured = x+trial.bias(t) if trial else x
            fix.longitude = measured/111320
            fix.position_covariance[0] = fix.position_covariance[4] = .01
            pubs['/salus/gps/fix'].publish(fix)
            spin(.005)
            gps = Odometry()
            gps.header.stamp = stamp
            gps.header.frame_id = 'map'
            gps.pose.pose.position.x = measured
            gps.pose.covariance[0] = gps.pose.covariance[7] = .01
            pubs['/odometry/gps'].publish(gps)
        spin(max(0., start+(step+1)/20-time.monotonic()))
        guard.publish_state(guard.now())
        fields = {v.key: v.value for v in reports[-1].status[0].values}
        ready = fields['route_ready'] == 'True'
        if t == 5:
            assert abs(math.degrees(yaw(guard.estimate.pose.pose.orientation))-41) < 1
        state = (p.state.value, ready)
        if state != previous or step % 20 == 0:
            print(t, state, 'yaw', round(math.degrees(yaw(guard.estimate.pose.pose.orientation)), 2)
                  if guard.estimate else None, 'position error', p.last_position_error,
                  'headings', p.accepted_headings, p.last_reason)
            previous = state
        if trial:
            trial.record(guard, t, x, ready)
        if ready:
            assert fixed and speed > 0
            assert abs(math.degrees(yaw(guard.estimate.pose.pose.orientation))) <= 5
            assert p.last_position_error <= .5
            results.setdefault(t >= restored, t)
    assert len(results) == 2, results
    print('first admission times', results)


if __name__ == '__main__':
    if {name for _, name in socket.if_nameindex()} != {'lo'}:
        raise SystemExit('Requires an isolated network namespace')
    rclpy.init()
    executable = get_package_prefix('robot_localization')+'/lib/robot_localization/ekf_node'
    ekf = subprocess.Popen([
        executable, '--ros-args', '-r', '__node:=salus_global_ekf',
        '--params-file', 'src/salus_localization/config/localization_global_real.yaml',
        '-p', 'publish_tf:=false', '-p', 'odom1:=/localization/gnss_guarded',
        '-p', 'imu1:=/localization/heading_guarded', '-r', 'odometry/filtered:=/odometry/global'])
    try:
        exercise()
    finally:
        ekf.terminate()
        ekf.wait()
        rclpy.shutdown()
