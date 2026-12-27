"""LaserScan cleanup adapter."""
from __future__ import annotations
from copy import deepcopy
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from .scan_filters import clean_ranges
from .ring_support import TOPIC, SupportCache

class ScanNoiseFilter(Node):
    def __init__(self) -> None:
        super().__init__("scan_noise_filter")
        for name, value in {"input_topic":"/scan", "output_topic":"/scan_clean", "range_min":0.4, "range_max":20.0, "speckle_window":2, "speckle_max_range":12.0, "max_deviation_m":0.30}.items(): self.declare_parameter(name, value)
        names = ("range_min", "range_max", "speckle_window",
                 "speckle_max_range", "max_deviation_m")
        self.kwargs = {name: self.get_parameter(name).value for name in names}
        self.support = None
        if (self.declare_parameter("ring_support", False).value
                and tuple(self.kwargs.values()) == (0.4, 20.0, 2, 12.0, 0.30)):
            self.support = SupportCache()
            self.create_subscription(LaserScan, TOPIC, self.support.receive, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter("output_topic").value, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, self.get_parameter("input_topic").value, self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg: LaserScan) -> None:
        result = deepcopy(msg)
        cleaned = clean_ranges(msg.ranges, **self.kwargs)
        if self.support is not None and self.support.restore(msg, cleaned):
            self.get_logger().debug("Retained isolated beam with ring support")
        result.ranges = cleaned
        self.pub.publish(result)


def main(args=None) -> None:
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = ScanNoiseFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
