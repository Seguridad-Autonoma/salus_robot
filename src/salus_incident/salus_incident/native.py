"""Receive opaque, volatile messages on one independently owned executor."""

from queue import Empty, Queue
from threading import Event, Thread

from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy


# Only opaque, volatile inputs. Maps, triggers, durable data, service responses
# and /rosout stay with the Python executor and the stock recording policy.
PASSIVE = frozenset("""
/tf /odometry/local /odometry/global /odometry/local_global /odometry/gps
/imu/data /imu/data_global /salus/imu/data /salus/gps/fix /gps/filtered
/scan /scan_clean /cmd_vel /cmd_vel_safe /controller/drive_telemetry
/nav_command_server/telemetry /lookahead_point /lookahead_collision_arc
""".split())


class NativeReceiver:
    def __init__(self, on_failure):
        from salus_navigation_dispatch import raw_dispatcher

        self.reader = raw_dispatcher("incident")
        self.on_failure = on_failure
        self.pending = Queue(maxsize=len(PASSIVE))
        self.registered = set()
        self.done = Event()
        self.failure = None
        self.thread = Thread(target=self._listen, name="incident-reception")

    def subscribe(self, topic, resolved, kind, qos, callback):
        if (topic not in PASSIVE or qos.history != HistoryPolicy.KEEP_LAST
                or qos.reliability != ReliabilityPolicy.BEST_EFFORT
                or qos.durability != DurabilityPolicy.VOLATILE):
            raise ValueError(f"Unexpected native subscription for {topic}")
        self.pending.put_nowait((topic, resolved, kind, qos.depth, callback))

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
            self.on_failure()

    def close(self):
        self.done.set()
        self.thread.join()
        self.reader = None
        if self.failure is not None:
            raise RuntimeError("Native reception failed") from self.failure
