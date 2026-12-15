"""Read-only statistics for an isolated Gazebo run. No positions are published."""
import math
import time

from nav2_msgs.msg import Costmap
from nav_msgs.msg import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('clearance_trial_observer')
    counts = dict(scan=0, maps=0, private_maps=0, plans=0)
    last = dict(ranges=0, lethal=0, length=0.)

    previous_stamp = None
    last['max_scan_gap_s'] = 0.

    def scan(msg):
        nonlocal previous_stamp
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if previous_stamp is not None:
            last['max_scan_gap_s'] = max(last['max_scan_gap_s'], round(stamp - previous_stamp, 3))
        previous_stamp = stamp
        counts['scan'] += 1
        last['ranges'] = sum(math.isfinite(v) for v in msg.ranges)

    def grid(msg):
        counts['maps'] += 1
        last['lethal'] = msg.data.count(254)

    def private_grid(_):
        counts['private_maps'] += 1

    def plan(msg):
        counts['plans'] += 1
        pts = [p.pose.position for p in msg.poses]
        last['length'] = round(sum(math.hypot(b.x-a.x, b.y-a.y) for a, b in zip(pts, pts[1:])), 3)

    for topic, typ, cb in [('/scan', LaserScan, scan), ('/plan', Path, plan),
                           ('/global_costmap/costmap_raw', Costmap, grid),
                           ('/salus_clearance_private/costmap_raw', Costmap, private_grid)]:
        node.create_subscription(typ, topic, cb, qos_profile_sensor_data)
    node.create_timer(5., lambda: print(time.time(), counts, last, flush=True))
    rclpy.spin(node)


if __name__ == '__main__':
    main()
