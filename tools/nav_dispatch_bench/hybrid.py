"""Bench-only access to the production callbacks with the synthetic system clock."""

import os

from salus_navigation.hybrid_dispatch import NativeInputs
from salus_navigation.nav_command_server import NavCommandServer


class Hybrid(NativeInputs, NavCommandServer):
    def __init__(self):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or set(os.listdir("/sys/class/net")) != {"lo"}:
            raise RuntimeError("requires isolated localhost")
        super().__init__()
        if self._final_pub.topic_name != "/bench439/unused":
            self.destroy_node()
            raise RuntimeError("requires intercepted final output")
