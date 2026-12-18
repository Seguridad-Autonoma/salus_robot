"""Replay a finalized SQLite bag through the shadow callbacks without publishing."""
import argparse
import os
from pathlib import Path
import sqlite3
from types import SimpleNamespace

import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from salus_localization.gnss_initialization_guard import GnssInitializationGuard


def replay(node, directory, *, manual=False):
    callbacks = {
        '/odometry/global': node.on_estimate,
        '/salus/imu/data': node.on_imu,
        '/odometry/local_global': node.on_local,
        '/controller/drive_telemetry': node.on_drive,
        '/salus/gps/fix': node.on_fix,
        '/salus/hardware/gnss_primary/rtk_status': node.on_rtk,
        '/odometry/gps': node.on_position,
        '/localization/orientation': node.on_heading,
    }
    events = '/nav_command_server/events'
    timer = '/localization/gnss_guard/status'
    seen = set()
    last = None
    first = None
    ready = False
    start_requests = 0

    def status(message):
        nonlocal ready, last
        values = {item.key: item.value for item in message.status[0].values}
        ready = values['route_ready'] == 'True'
        state = values['state'], ready
        if state != last:
            print(round(now-first, 3), *state, values['reason'])
            last = state

    reverse_stamps = []

    def heading(message):
        if node.reverse is not None:
            reverse_stamps.append(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)

    sink = SimpleNamespace(publish=lambda _: None)
    node.position_pub = node.pause_pub = sink
    node.heading_pub = SimpleNamespace(publish=heading)
    node.status_pub = SimpleNamespace(publish=status)
    node.now = lambda: now
    files = sorted(directory.glob('*.db3'), key=lambda path: int(path.stem.rsplit('_', 1)[1]))
    for path in files:
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True) as db:
            topics = {i: (name, get_message(typ)) for i, name, typ in
                      db.execute('SELECT id,name,type FROM topics')
                      if name in callbacks or name in (events, timer)}
            for ns, key, data in db.execute('SELECT timestamp,topic_id,data FROM messages ORDER BY timestamp,id'):
                if key not in topics:
                    continue
                name, cls = topics[key]
                seen.add(name)
                now = ns * 1e-9
                if first is None:
                    first = now
                    tick = now
                while tick <= ns * 1e-9:
                    now = tick
                    node.tick()
                    tick += .2
                now = ns * 1e-9
                if name == timer:
                    continue  # Advance time through shutdown without consuming recorded decisions.
                message = deserialize_message(data, cls)
                if name == events:
                    if message.code == 'ROUTE_LOOP_STARTED':
                        start_requests += 1
                        print('recorded start', round(now-first, 3), 'ready', ready)
                else:
                    callbacks[name](message)
    if set(callbacks) - seen or (not manual and not start_requests):
        raise ValueError('Missing guard inputs or loop events')
    print('Local reverse estimates', len(reverse_stamps))
    print('Recorded starts', start_requests, 'transitions', node.transitions)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('--manual', action='store_true', help='Allow recordings without route starts')
    args = parser.parse_args()
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or not os.getenv('ROS_DOMAIN_ID'):
        parser.error('Use an isolated container and a dedicated ROS_DOMAIN_ID')
    rclpy.init()
    guard = GnssInitializationGuard()
    try:
        replay(guard, args.directory, manual=args.manual)
    finally:
        guard.destroy_node()
        rclpy.shutdown()
