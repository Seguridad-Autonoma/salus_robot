"""Report bypass transitions and map arrival intervals in a local simulation."""
import time

import rclpy
from nav2_msgs.msg import Costmap
from salus_interfaces.msg import NavEvent


def main():
    rclpy.init()
    node = rclpy.create_node('clearance_bypass_observer')
    previous = None

    def grid(msg):
        nonlocal previous
        now = time.monotonic()
        stamp = msg.header.stamp
        print('map', round(now - previous, 3) if previous else 0.,
              stamp.sec + stamp.nanosec / 1e9, msg.data.count(254), flush=True)
        previous = now

    def event(msg):
        details = {kv.key: kv.value for kv in msg.details if kv.key in (
            'input_index', 'loop_iteration', 'reason_code', 'waypoint_index', 'mission_id')}
        print('event', msg.stamp.sec + msg.stamp.nanosec / 1e9, msg.code, details, flush=True)

    node.create_subscription(NavEvent, '/nav_command_server/events', event, 10)
    node.create_subscription(Costmap, '/global_costmap/costmap_raw', grid, 10)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
