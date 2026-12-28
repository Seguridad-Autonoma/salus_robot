"""Opt-in receive path. All decisions and final publications stay in NavCommandServer."""

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message

from salus_interfaces.msg import CmdVelFinal
from salus_navigation_dispatch import MotionDispatch

from .nav_command_server import NavCommandServer, spin_supervised
from .polo_clock import PoloClockServer, spin_simulation


class NativeInputs:
    """Receive inputs for the guarded profiles and the isolated bench."""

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

    def _subscribe_safe_velocity(self, topic):
        def receive(x, y, z, ax, ay, az, source_ns):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.linear.z = x, y, z
            msg.angular.x, msg.angular.y, msg.angular.z = ax, ay, az
            self._on_safe(msg, source_ns)

        self.dispatch.inputs.safe_velocity(self.resolve_topic_name(topic), receive)

    def _motion_input(self, msg_type, topic, callback, qos):
        if isinstance(qos, int):
            qos = QoSProfile(depth=qos, reliability=ReliabilityPolicy.RELIABLE)
        self.dispatch.subscribe(
            self.dispatch.inputs, msg_type, self.resolve_topic_name(topic), callback, qos
        )

    def _subscribe_odometry(self):
        if self._real_rolling:
            def receive(data, source_ns, entry_ns):
                self._on_restart_odometry(deserialize_message(data, Odometry), source_ns, entry_ns)

            self.dispatch.odom.odometry(self.resolve_topic_name("/odometry/local"), receive)
            return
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

    def check_workers(self):
        if self.dispatch_error is not None:
            raise RuntimeError("hybrid dispatch failed") from self.dispatch_error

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
        super().check_workers()


class HybridRealServer(NativeInputs, NavCommandServer):
    """Use system time and the real rolling guard, never the Polo clock receiver."""

    def __init__(self):
        super().__init__()
        if (self.get_parameter("use_sim_time").value
                or not self.get_parameter("real_rolling_horizon").value):
            self.destroy_node()
            raise RuntimeError("real hybrid requires system time and real rolling horizon")
        self.add_on_set_parameters_callback(self._guard_clock)

    @staticmethod
    def _guard_clock(parameters):
        if any(p.name == "use_sim_time" and p.value is not False for p in parameters):
            return SetParametersResult(successful=False, reason="real hybrid requires system time")
        return SetParametersResult(successful=True)

    def start_odometry_receiver(self):
        super().start_odometry_receiver()
        self.get_logger().info("Hybrid real: rclcpp inputs and steady watchdog")


def main_real(args=None):
    spin_supervised(HybridRealServer, args)


def main(args=None):
    spin_simulation(HybridSimServer, args)
