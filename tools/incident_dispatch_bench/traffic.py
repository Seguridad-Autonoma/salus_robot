"""Deterministic mixed ROS workload. Publication runs in a separate process."""

from array import array
import json
import os
from pathlib import Path
import sys
import time

from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from salus_incident.recorder import DURABLE_TOPICS, GLOBAL_GRID
from salus_interfaces.msg import (
    CmdVelFinal, ControllerPathEvent, DriveTelemetry, NavEvent, NavTelemetry, PathHealth,
)
from sensor_msgs.msg import Imu, LaserScan, NavSatFix
from tf2_msgs.msg import TFMessage

from isolation import require_isolation

SECONDS = int(os.environ.get("INCIDENT_BENCH_SECONDS", "11"))
WINDOWS = {11: (3, 6, 2), 300: (30, 176, 120), 600: (30, 476, 120)}
if SECONDS not in WINDOWS:
    raise ValueError("Choose 11, 300 or 600 seconds")
SEGMENT, PRE, POST = WINDOWS[SECONDS]
NS = 10**9
MS = 10**6
# One period of the fastest IMU in the stress schedule.
MAX_LAG_NS = 5 * MS
LOCAL = "/local_costmap/costmap"


def schedule(seconds=SECONDS):
    """Times are offsets in ms. Every input is distinguishable within its topic."""
    events = []

    def add(ms, name, msg):
        header = getattr(msg, "header", msg)
        if hasattr(header, "stamp"):
            header.stamp = Time(sec=1700000000 + ms // 1000, nanosec=(ms % 1000) * 10**6)
        events.append((ms, name, msg))

    for topic, size in ((GLOBAL_GRID, 1200), (LOCAL, 160)):
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.width = grid.info.height = size
        grid.info.resolution = .05
        grid.data = array("b", [0]) * size**2
        add(0, topic, grid)
        for i, ms in enumerate(range(350, seconds * 1000, 250)):
            patch = OccupancyGridUpdate(x=i % 128, y=i % 128, width=32, height=32)
            patch.header.frame_id = "map"
            patch.data = array("b", [i % 100 + 1]) * 1024
            add(ms, topic + "_updates", patch)
    fixed = TransformStamped(child_frame_id="lidar")
    fixed.header.frame_id = "base_footprint"
    add(5, "/tf_static", TFMessage(transforms=[fixed]))
    for i, topic in enumerate(("/plan", "/route_executor/active_chunk_path",
                               "/route_executor/mission_path")):
        path = NavPath()
        path.header.frame_id = "map"
        for j in range(100):
            pt = PoseStamped()
            pt.pose.position.x = j * .15
            path.poses.append(pt)
        add(20 + i, topic, path)
    add(50, "/nav_command_server/events", NavEvent(
        code="PATROL_MISSION_STARTED", details=[KeyValue(key="mission_id", value="bench")]))
    trigger_ms = (WINDOWS[seconds][1] + 1) * 1000
    add(trigger_ms, "/controller_server/path_events", ControllerPathEvent(
        kind=ControllerPathEvent.COLLISION_PREDICTED, plan_sequence=2))
    add(trigger_ms + 300, "/nav_command_server/events", NavEvent(
        code="ROUTE_BLOCKED_WAITING", details=[KeyValue(key="reason", value="NO_VALID_PATH")]))
    for t in range(0, seconds * 1000, 10):
        add(t, "/salus/imu/data", Imu())
        if seconds == 600:
            # Stress the two existing IMU readers at 200 and 100 Hz.
            add(t+5, "/salus/imu/data", Imu())
        if t % 20 == 0 or seconds == 600:
            add(t+1, "/imu/data", Imu())
        if t % 20 == 0:
            for j, suffix in enumerate(("local", "local_global", "global")):
                odom = Odometry(child_frame_id="base_footprint")
                odom.pose.pose.position.x = t / 1000
                add(t+2+j, "/odometry/" + suffix, odom)
            trans = TransformStamped(child_frame_id="base_footprint")
            trans.header.frame_id = "odom"
            trans.header.stamp = odom.header.stamp
            trans.transform.translation.x = t / 1000
            add(t+5, "/tf", TFMessage(transforms=[trans]))
        if t % 50 == 0:
            v = 1.0 + t / 100000
            for j, topic in enumerate(("/cmd_vel", "/cmd_vel_safe", "/cmd_vel_final")):
                twist = Twist()
                twist.linear.x = v
                msg = CmdVelFinal(twist=twist, source=CmdVelFinal.SOURCE_AUTO) if j == 2 else twist
                add(t+6+j, topic, msg)
        if t % 100 == 0:
            for j, topic in enumerate(("/scan", "/scan_clean")):
                scan = LaserScan()
                scan.header.frame_id = "base_footprint"
                scan.ranges = array("f", [3.0 + t / 10000]) * 1440
                add(t+12+j, topic, scan)
            add(t+15, "/controller/drive_telemetry", DriveTelemetry(fresh=True))
            add(t+16, "/path_health", PathHealth(reason="clear"))
            add(t+17, "/salus/gps/fix", NavSatFix())
        if t % 200 == 0:
            add(t+19, "/nav_command_server/telemetry", NavTelemetry(cmd_vel_linear_x=t / 10000))
    return sorted(events, key=lambda item: item[0])


def publish_events(events, publish_one, seconds, *, clock=time.monotonic_ns, sleep=time.sleep):
    """Preserve the fixture timeline across stalls without dropping overdue messages."""
    origin = clock()
    start = origin
    shifts = peak = 0
    peak_ms = peak_topic = None
    for ms, name, msg in events:
        target = origin + ms * MS
        remaining = target - clock()
        if remaining > 0:
            sleep(remaining / NS)
        publish_one(name, msg)
        # Include late wakeups and blocking publish calls. Keep the absolute
        # schedule for ordinary jitter, so per-message overhead doesn't drift.
        lag = clock() - target
        if lag > peak:
            peak, peak_ms, peak_topic = lag, ms, name
        if lag >= MAX_LAG_NS:
            origin += lag
            shifts += 1
    remaining = origin + seconds * NS - clock()
    if remaining > 0:
        sleep(remaining / NS)
    return dict(shifts=shifts, shift_ns=origin - start, max_lag_ns=peak,
                max_lag_at_ms=peak_ms, max_lag_topic=peak_topic)


def publish(root):
    require_isolation()
    events = schedule()
    rclpy.init(args=[])
    node = rclpy.create_node("incident_fixture", enable_rosout=False)
    pubs = {}
    for _, topic, msg in events:
        if topic not in pubs:
            qos = QoSProfile(depth=10)
            if topic in DURABLE_TOPICS:
                qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            pubs[topic] = node.create_publisher(type(msg), topic, qos)
    deadline = time.monotonic() + 20
    while missing := [k for k, p in pubs.items() if p.get_subscription_count() != 1]:
        if time.monotonic() > deadline:
            raise RuntimeError(f"Wrong subscription count: {missing}")
        time.sleep(.02)
    (root / "ready").touch()
    while not (root / "go").exists():
        if time.monotonic() > deadline:
            raise RuntimeError("Recorder did not start")
        time.sleep(.002)
    pacing = publish_events(events, lambda name, msg: pubs[name].publish(msg), SECONDS)
    (root / "pacing.json").write_text(json.dumps(pacing))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    publish(Path(sys.argv[1]))
