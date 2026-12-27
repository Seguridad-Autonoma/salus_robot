"""In-process Humble dispatch prototype. Only for the isolated benchmark."""

import os
import sys
import threading
from pathlib import Path

from rclpy.serialization import deserialize_message
from salus_navigation.nav_command_server import NavCommandServer

sys.path.insert(0, str(Path(__file__).resolve().parent / "build"))
from nav_dispatch import Dispatcher, Runtime


class Hybrid(NavCommandServer):
    def __init__(self):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or set(os.listdir("/sys/class/net")) != {
            "lo"
        }:
            raise RuntimeError("requires isolated localhost")
        super().__init__()
        if self._final_pub.topic_name != "/bench439/unused" or not self._motion_guard:
            raise RuntimeError("requires instrumented rolling benchmark")
        native = Runtime()
        self.workers = []
        self.done = threading.Event()
        self.failed = []
        self.odom = Dispatcher(native, "odom")
        self.inputs = Dispatcher(native, "inputs")
        self.watch = Dispatcher(native, "watch")
        subscriptions = list(self._odom_receiver.subscriptions)
        odom = next(s for s in subscriptions if s.topic_name == "/bench439/odom")
        self.move(self._odom_receiver, self.odom, odom)
        for topic in ("scan", "gps", "safe"):
            sub = next(s for s in self.subscriptions if s.topic_name == "/bench439/" + topic)
            self.move(self, self.inputs, sub)
        timer = next(t for t in self.timers if t.callback == self._watch_motion)
        if timer.timer_period_ns != 20_000_000 or not self.destroy_timer(timer):
            raise RuntimeError("unexpected motion timer")
        self.watch.watchdog(self._watch_motion)

    @staticmethod
    def move(owner, worker, sub):
        cls, callback, topic, qos = sub.msg_type, sub.callback, sub.topic_name, sub.qos_profile
        name = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
        if not owner.destroy_subscription(sub):
            raise RuntimeError(topic)
        from rclpy.qos import ReliabilityPolicy

        worker.listen(
            topic,
            name,
            qos.depth,
            qos.reliability == ReliabilityPolicy.RELIABLE,
            lambda data: callback(deserialize_message(data, cls)),
        )

    def start_odometry_receiver(self):
        if self.workers:
            return

        def receive(worker):
            try:
                while not self.done.is_set():
                    worker.next()
            except Exception as error:  # noqa: BLE001 - propagate worker failure on join
                self.failed.append(error)
                self.done.set()

        for worker in (self.odom, self.inputs, self.watch):
            thread = threading.Thread(target=receive, args=(worker,))
            thread.start()
            self.workers.append(thread)
        self._odom_worker = self.workers[0]

    def destroy_node(self):
        self.done.set()
        for worker in self.workers:
            worker.join()
        self.odom = self.inputs = self.watch = None
        result = super().destroy_node()
        if self.failed:
            raise RuntimeError("native dispatch failed") from self.failed[0]
        return result
