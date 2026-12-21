"""Passive ROS observer for traction tests. JSONL on stdout, no actuator clients."""
import argparse
import json
import math
import sys
import time
from collections import Counter


def capture(seconds, gps_topic):
    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from rclpy.qos import qos_profile_sensor_data
    from salus_interfaces.msg import CmdVelFinal, DriveTelemetry, GnssRtkStatus
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node('traction_observer', enable_rosout=False,
                             start_parameter_services=False)
    counts = Counter()
    size = 0

    def write(kind, *values):
        nonlocal size
        values = [None if isinstance(x, float) and not math.isfinite(x) else x for x in values]
        line = json.dumps([time.time(), kind, *values], allow_nan=False, separators=(',', ':'))
        size += len(line) + 1
        counts[kind] += 1
        print(line)

    def controller(m):
        state = json.loads(m.data)
        for row in state.get('traction_samples', []):
            write('trace', row)
        write('health', state.get('sensor_health'), state.get('stats'))

    def gps(m):
        write('gps', math.hypot(m.twist.linear.x, m.twist.linear.y),
              m.header.stamp.sec + m.header.stamp.nanosec / 1e9)

    def sub(cls, name, cb):
        node.create_subscription(cls, name, cb, qos_profile_sensor_data)

    sub(String, '/controller/telemetry', controller)
    sub(DriveTelemetry, '/controller/drive_telemetry',
        lambda m: write('d', m.speed_mps_measured, m.steer_deg_measured, m.brake_applied_pct,
                        m.reverse_requested, m.estop, m.drive_enabled, m.speed_valid, m.steer_valid,
                        m.fresh, m.control_source, m.ready))
    sub(Twist, '/cmd_vel', lambda m: write('cmd', m.linear.x, m.angular.z))
    sub(Twist, '/cmd_vel_safe', lambda m: write('safe', m.linear.x, m.angular.z))
    sub(CmdVelFinal, '/cmd_vel_final',
        lambda m: write('c', m.twist.linear.x, m.twist.angular.z, m.brake_pct, m.source))
    sub(TwistStamped, gps_topic, gps)
    sub(GnssRtkStatus, '/salus/hardware/gnss_primary/rtk_status',
        lambda m: write('quality', m.fix_quality))
    sub(BatteryState, '/battery_state', lambda m: write('battery', m.voltage, m.current))
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end and size < 32 * 1024 * 1024:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print(json.dumps(dict(counts=counts, bytes=size, capped=size >= 32*1024*1024)),
              file=sys.stderr)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds', type=int, default=60)
    p.add_argument('--gps-topic', default='/mavros_node/mavros_node/raw/gps_vel')
    args = p.parse_args()
    if not 1 <= args.seconds <= 600:
        p.error('expected 1..600 seconds')
    capture(args.seconds, args.gps_topic)
