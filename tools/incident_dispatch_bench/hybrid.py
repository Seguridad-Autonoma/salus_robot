"""Bench-only receive adapter. Reuse the installed read-only rclcpp dispatcher."""

import os
from queue import Empty, Queue
from threading import Event, Lock, Thread

from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
from salus_incident.recorder import Recorder


# Only opaque, volatile inputs. Maps, triggers, durable data, service responses
# and /rosout stay with the Python executor and the stock recording policy.
PASSIVE = frozenset("""
/tf /odometry/local /odometry/global /odometry/local_global /odometry/gps
/imu/data /imu/data_global /salus/imu/data /salus/gps/fix /gps/filtered
/scan /scan_clean /cmd_vel /cmd_vel_safe /controller/drive_telemetry
/nav_command_server/telemetry /lookahead_point /lookahead_collision_arc
""".split())


def require_isolation():
    if (set(os.listdir("/sys/class/net")) != {"lo"}
            or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
            or not __debug__):
        raise RuntimeError("Requires an isolated network, local DDS and assertions")


class HybridRecorder(Recorder):
    def __init__(self):
        require_isolation()
        from _salus_nav_dispatch import Dispatcher, Runtime

        self.reader = Dispatcher(Runtime(), "incident_bench")
        self.pending = Queue(maxsize=len(PASSIVE))
        self.registered = set()
        self.arrival = Lock()
        self.done = Event()
        self.failure = None
        super().__init__()
        self.receiver = Thread(target=self._listen, name="incident-reception")
        self.receiver.start()

    def create_subscription(self, cls, topic, callback, qos_profile, **kwargs):
        if topic not in PASSIVE or not kwargs.get("raw"):
            return super().create_subscription(cls, topic, callback, qos_profile, **kwargs)
        if (qos_profile.history != HistoryPolicy.KEEP_LAST
                or qos_profile.reliability != ReliabilityPolicy.BEST_EFFORT
                or qos_profile.durability != DurabilityPolicy.VOLATILE):
            raise ValueError(f"Unexpected native QoS for {topic}")
        kind = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
        self.pending.put_nowait((topic, self.resolve_topic_name(topic), kind,
                                 qos_profile.depth, callback))
        # Recorder.discover needs a membership marker. The C++ node owns the handle.
        return self.reader

    def _listen(self):
        try:
            while not self.done.is_set():
                # Only this thread may mutate the dispatcher's subscription list.
                while True:
                    try:
                        topic, resolved, kind, depth, callback = self.pending.get_nowait()
                    except Empty:
                        break
                    self.reader.listen(resolved, kind, depth, False, callback)
                    self.registered.add(topic)
                self.reader.next()
        except BaseException as exc:
            self.failure = exc
            self.done.set()

    def receive(self, topic, kind, cls, raw):
        # Stamp and enqueue in a common order. A reversal would reset the ring.
        with self.arrival:
            super().receive(topic, kind, cls, raw)

    def close_receiver(self):
        self.done.set()
        self.receiver.join(timeout=3)
        if self.receiver.is_alive():
            raise RuntimeError("Receiver did not stop")
        self.reader = None
        self.subscriptions_by_topic.clear()
        if self.failure is not None:
            raise RuntimeError("Native reception failed") from self.failure
