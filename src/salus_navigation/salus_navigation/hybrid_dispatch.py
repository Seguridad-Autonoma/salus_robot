"""Opt-in receive path. All decisions and final publications stay in NavCommandServer."""

from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy

from salus_interfaces.msg import CmdVelFinal
from salus_navigation_dispatch import MotionDispatch

from .polo_clock import PoloClockServer, spin_simulation


class NativeInputs:
    """Shared by the guarded simulation profile and the network-isolated bench."""

    def __init__(self):
        self.dispatch = MotionDispatch()
        self.dispatch_error = None
        try:
            super().__init__()
            if not self._motion_guard or not self._arbiter.obstacle_detection_required:
                super().destroy_node()
                raise RuntimeError("native dispatch requires motion guard and obstacle detection")
        except BaseException:
            self.dispatch.close()
            raise

    def _motion_input(self, msg_type, topic, callback, qos):
        if isinstance(qos, int):
            qos = QoSProfile(depth=qos, reliability=ReliabilityPolicy.RELIABLE)
        self.dispatch.subscribe(
            self.dispatch.inputs, msg_type, self.resolve_topic_name(topic), callback, qos
        )

    def _subscribe_odometry(self):
        self.dispatch.subscribe(
            self.dispatch.odom, Odometry, self.resolve_topic_name("/odometry/local"),
            self._on_restart_odometry, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        )

    def _start_motion_timer(self):
        self.dispatch.watch.watchdog(self._watch_motion)

    def _fail_dispatch(self, error):
        # Serialize the first brake with in-flight callbacks. The latch also covers
        # queued publications while the Python executor drains during shutdown.
        with self._lock:
            if self.dispatch_error is None:
                self.dispatch_error = error
                self._publish(self._arbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100))
                self.get_logger().error(f"Native dispatch failed, braking: {error!r}")

    def _publish(self, command, *, watchdog_fault=None):
        if self.dispatch_error is not None:
            command = self._arbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100)
        super()._publish(command, watchdog_fault=watchdog_fault)

    def start_odometry_receiver(self):
        super().start_odometry_receiver()
        self.dispatch.start(self._fail_dispatch)

    def destroy_node(self):
        self.dispatch.close()
        return super().destroy_node()


class HybridSimServer(NativeInputs, PoloClockServer):
    def start_odometry_receiver(self):
        super().start_odometry_receiver()
        self.get_logger().info("Hybrid simulation: rclcpp inputs and steady watchdog")

    def check_workers(self):
        if not self._clock_thread.is_alive():
            self._fail_dispatch(RuntimeError("simulation clock executor stopped"))
        if self.dispatch_error is not None:
            raise RuntimeError("hybrid simulation dispatch failed") from self.dispatch_error


def main(args=None):
    spin_simulation(HybridSimServer, args)
