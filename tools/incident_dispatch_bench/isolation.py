import os


def require_isolation():
    if (set(os.listdir("/sys/class/net")) != {"lo"}
            or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
            or not __debug__):
        raise RuntimeError("Requires an isolated network, local DDS and assertions")
