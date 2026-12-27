"""Bounded DDS inputs and independent steady timer, with no command publisher."""

import threading

from _salus_nav_dispatch import Dispatcher, Runtime
from rclpy.qos import ReliabilityPolicy
from rclpy.serialization import deserialize_message


def raw_dispatcher(name):
    """Independent receive-only executor for serialized, volatile subscriptions."""
    return Dispatcher(Runtime(), name)


class MotionDispatch:
    def __init__(self):
        runtime = Runtime()
        self.odom = Dispatcher(runtime, "odom")
        self.inputs = Dispatcher(runtime, "inputs")
        self.watch = Dispatcher(runtime, "watch")
        self._done = threading.Event()
        self.workers = []

    @staticmethod
    def subscribe(worker, msg_type, topic, callback, qos):
        name = msg_type.__module__.split(".")[0] + "/msg/" + msg_type.__name__
        worker.listen(
            topic, name, qos.depth, qos.reliability == ReliabilityPolicy.RELIABLE,
            lambda data: callback(deserialize_message(data, msg_type)),
        )

    def start(self, on_failure):
        if self.workers:
            return

        def receive(worker):
            try:
                while not self._done.is_set():
                    worker.next()
            except BaseException as error:  # noqa: BLE001 - never lose the watchdog silently
                on_failure(error)
                self._done.set()

        for name in ("odom", "watch", "inputs"):
            thread = threading.Thread(target=receive, name="dispatch_" + name,
                                      args=(getattr(self, name),))
            thread.start()
            self.workers.append(thread)

    def close(self):
        self._done.set()
        for thread in self.workers:
            thread.join()
        # Release callback references while the Python node and its context still exist.
        self.inputs = self.watch = self.odom = None
