"""Check that the simulated active guard observes and fuses absolute inputs."""
import time

from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node


class Probe(Node):
    def __init__(self):
        super().__init__('gnss_guard_smoke_probe')
        self.latest = None
        self.create_subscription(DiagnosticArray, '/localization/gnss_guard/status', self.on_status, 10)

    def on_status(self, message):
        for status in message.status:
            if status.name == 'salus/gnss_guard':
                self.latest = {entry.key: entry.value for entry in status.values}


def main():
    rclpy.init()
    node = Probe()
    try:
        deadline = time.monotonic() + 35
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            status = node.latest or {}
            if (status.get('mode') == 'active' and status.get('state') == 'TRACKING'
                    and status.get('route_ready') == 'True'
                    and int(status.get('accepted_positions', 0)) >= 3
                    and int(status.get('accepted_headings', 0)) >= 3):
                print('Guard active and tracking:', status)
                return
        raise RuntimeError(f'Guard did not acquire in simulation: {node.latest}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
