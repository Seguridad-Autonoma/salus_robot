"""Polo only: deliver the original ROS TimeSource callbacks outside the worker pool."""

from pathlib import Path
import signal
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock

from salus_navigation.nav_command_server import NavCommandServer


class PoloClockServer(NavCommandServer):
    """Keep the Humble TimeSource, its QoS and its clock. Only change dispatch."""

    def __init__(self):
        # Node.__init__ creates the time subscription before returning.
        self._clock_owner = Node(
            "polo_clock_receiver", use_global_arguments=False,
            start_parameter_services=False, enable_rosout=False)
        self._clock_subscription = None
        self._clock_executor = SingleThreadedExecutor(context=self._clock_owner.context)
        self._clock_executor.add_node(self._clock_owner)
        self._clock_thread = None
        try:
            super().__init__()
            if self._clock_subscription is None or not self.get_parameter("use_sim_time").value:
                super().destroy_node()
                raise RuntimeError("Polo clock isolation requires simulated ROS time")
        except BaseException:
            self._clock_executor.shutdown()
            self._clock_owner.destroy_node()
            raise

    def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
        if msg_type is Clock and topic == "/clock":
            # Resolve on the original node so its namespace/remaps still apply.
            self._clock_subscription = self._clock_owner.create_subscription(
                msg_type, self.resolve_topic_name(topic), callback, qos_profile, **kwargs)
            return self._clock_subscription
        return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)

    def destroy_subscription(self, subscription):
        if subscription is self._clock_subscription:
            self._clock_subscription = None
            return self._clock_owner.destroy_subscription(subscription)
        return super().destroy_subscription(subscription)

    def _spin_clock(self):
        try:
            self._clock_executor.spin()
        except ExternalShutdownException:
            pass

    def start_odometry_receiver(self):
        if self._clock_thread is None:
            self._clock_thread = threading.Thread(target=self._spin_clock, name="polo_clock")
            self._clock_thread.start()
        super().start_odometry_receiver()

    def destroy_node(self):
        self._clock_executor.shutdown()
        if self._clock_thread is not None:
            self._clock_thread.join()
        self._clock_owner.destroy_node()
        return super().destroy_node()


def main():
    # ros2 launch places the original executable before its ROS arguments.
    if len(sys.argv) < 2 or Path(sys.argv[1]).name != "nav_command_server":
        raise SystemExit("Expected the simulation nav_command_server executable")
    # Join both receivers before invalidating their shared ROS context.
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    rclpy.init(args=sys.argv[1:], signal_handler_options=SignalHandlerOptions.NO)
    node = PoloClockServer()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        node.start_odometry_receiver()
        node.get_logger().info("Polo simulation: dedicated /clock executor")
        while not stopping.is_set() and rclpy.ok():
            if not node._clock_thread.is_alive():
                raise RuntimeError("Polo clock executor stopped unexpectedly")
            executor.spin_once(timeout_sec=.1)
    finally:
        # Humble tracks running callbacks but does not join queued pool jobs.
        executor._executor.shutdown(wait=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
