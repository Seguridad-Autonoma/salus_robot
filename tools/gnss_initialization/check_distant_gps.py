"""Compare stationary map estimates with Gazebo far from the datum."""
import math
from statistics import median
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = rclpy.create_node('check_distant_gps')
    topics = ('/simulation/ground_truth', '/gps/odometry_map',
              '/localization/gnss_guarded', '/odometry/global')
    samples = {topic: [] for topic in topics}

    def collect(msg, topic):
        if msg.header.frame_id != 'map':
            raise ValueError(f'{topic}: unexpected frame {msg.header.frame_id}')
        p = msg.pose.pose.position
        samples[topic].append((p.x, p.y))

    try:
        for topic in topics:
            node.create_subscription(Odometry, topic, lambda msg, t=topic: collect(msg, t),
                                     qos_profile_sensor_data)
        deadline = time.monotonic() + 20
        while min(map(len, samples.values())) < 30:
            if time.monotonic() > deadline:
                raise TimeoutError({k: len(v) for k, v in samples.items()})
            rclpy.spin_once(node, timeout_sec=.1)
        truth = samples[topics[0]]
        origin = tuple(map(median, zip(*truth)))
        if not all(math.dist(p, (315., -180.)) < .1 for p in truth):
            raise ValueError(f'Unexpected stationary pose {origin}')
        for topic in topics[1:]:
            error = median(math.dist(p, origin) for p in samples[topic])
            print(topic, len(samples[topic]), 'median horizontal error (m)', error)
            if not error < .1:
                raise ValueError(f'{topic}: expected median below 10 cm')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
