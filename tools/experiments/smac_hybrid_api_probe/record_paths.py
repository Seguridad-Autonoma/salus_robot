"""Record only private simulated ground truth and plans; run in the isolated container."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import Odometry, Path


def main():
    rclpy.init()
    node = rclpy.create_node('clearance_trace')
    last = None
    track = Path()
    publisher = node.create_publisher(
        Path, '/polo_view/travelled',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_timer(1., lambda: publisher.publish(track) if track.poses else None)

    def record(kind, msg, points):
        stamp = msg.header.stamp
        print(json.dumps([time.time(), kind, stamp.sec + stamp.nanosec / 1e9,
                          msg.header.frame_id, points]), flush=True)

    def truth(msg):
        nonlocal last
        p = msg.pose.pose.position
        point = [p.x, p.y]
        if last is None or math.dist(last, point) >= .1:
            record('truth', msg, point)
            last = point
            if not track.poses or math.dist(
                    point, [track.poses[-1].pose.position.x, track.poses[-1].pose.position.y]) >= .5:
                track.header = msg.header
                track.poses.append(PoseStamped(header=msg.header, pose=msg.pose.pose))
                if len(track.poses) > 12000:
                    del track.poses[:1000]

    def plan(msg):
        record('plan', msg, [[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    node.create_subscription(Odometry, '/simulation/ground_truth', truth, 10)
    node.create_subscription(Path, '/plan', plan, 10)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
