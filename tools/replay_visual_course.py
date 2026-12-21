"""Read a private JSONL stream on stdin. Print only aggregate visual evidence."""
import json
import statistics
import socket
import sys

import rclpy
from rosidl_runtime_py.set_message import set_message_fields
from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus, NavTelemetry
from sensor_msgs.msg import Imu, NavSatFix

from salus_localization.gnss_initialization_guard import GnssInitializationGuard


def main():
    if {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise SystemExit("Requires an isolated network namespace")
    rclpy.init()
    node = GnssInitializationGuard()
    node.mode = 'active'
    handlers = {
        '/imu/data': (Imu, node.on_imu),
        '/controller/drive_telemetry': (DriveTelemetry, node.on_drive),
        '/nav_command_server/telemetry': (NavTelemetry, node.on_nav),
        '/salus/gps/fix': (NavSatFix, node.on_fix),
    }
    courses = []
    for line in sys.stdin:
        now, topic, data = json.loads(line)
        node.now = lambda: now
        if topic == '/localization/gnss_guard/status':
            # heading1 lacks typed RTK. Model FLOAT only where the recorded guard reports it.
            values = {v['key']: v['value'] for v in data['status'][0]['values']}
            status = GnssRtkStatus()
            status.header.stamp.sec = int(now)
            status.header.stamp.nanosec = int((now-int(now))*1e9)
            if values.get('rtk_quality') == '4':
                status.fix_quality = status.RTK_FLOAT
            node.on_rtk(status)
        if topic not in handlers:
            continue
        cls, callback = handlers[topic]
        message = cls()
        set_message_fields(message, data)
        callback(message)
        if cls is NavSatFix and node.visual.degrees is not None:
            courses.append(node.visual.degrees)
    print('visual samples', len(courses), 'median ENU', statistics.median(courses) if courses else None)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
