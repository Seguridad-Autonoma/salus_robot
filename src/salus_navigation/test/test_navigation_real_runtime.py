"""PC-only runtime coverage for the real Nav2/safety composition.

The fixture supplies the external sensor and TF contracts.  It deliberately
does not publish ``/clock`` and does not provide a hardware or actuation node.
"""

from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

# This must happen before importing or initializing rclpy.
# Keep DDS ports (7400 + 250 * domain + offset) below Linux ephemeral ports.
_DOMAIN_ID = os.environ.get(
    "SALUS_NAVIGATION_REAL_DOMAIN_ID",
    str(70 + (os.getpid() % 30)),
)
os.environ["ROS_DOMAIN_ID"] = _DOMAIN_ID

import rclpy  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray  # noqa: E402
from geometry_msgs.msg import Point, TransformStamped, Twist  # noqa: E402
from lifecycle_msgs.msg import State  # noqa: E402
from lifecycle_msgs.srv import GetState  # noqa: E402
from nav2_msgs.action import ComputePathToPose  # noqa: E402
from nav2_msgs.msg import CollisionMonitorState, Costmap  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from robot_localization.srv import FromLL  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from salus_interfaces.msg import CmdVelFinal, ProjectedKeepoutState  # noqa: E402
from salus_interfaces.srv import (  # noqa: E402
    GetPatrolMissionState,
    GetNavSnapshot,
    GetRouteMissionState,
    GetZonesState,
    SetZonesGeoJson,
)
from tf2_ros import TransformBroadcaster  # noqa: E402


PACKAGE_LAUNCH = ["ros2", "launch", "salus_navigation"]
SNAPSHOT_STARTUP_ERRORS = (
    "MISSING_LOCAL_COSTMAP:",
    "MISSING_LOCAL_TF:",
)


def _spin_until(node: Node, predicate, timeout_s: float, description: str) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if getattr(node, "_fixture_executor_running", False):
            time.sleep(0.01)
        else:
            rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return
    raise AssertionError(f"timeout waiting for {description}")


def _call(node: Node, client, request, timeout_s: float = 15.0):
    _spin_until(node, client.service_is_ready, timeout_s, "service discovery")
    future = client.call_async(request)
    _spin_until(node, future.done, timeout_s, "service response")
    response = future.result()
    assert response is not None
    return response


def _stop_launch(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    os.killpg(os.getpgid(process.pid), signal.SIGINT)
    try:
        process.wait(timeout=20.0)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        process.wait(timeout=10.0)


class SyntheticNavigationInputs(Node):
    """External PC fixture for odometry, TF, clean scan and command input."""

    def __init__(self) -> None:
        super().__init__("navigation_real_pc_fixture")
        self.obstacle_range: float | None = None
        self.scan_ranges_override: list[float] | None = None
        self.scan_enabled = True
        self.scan_age_s = 0.0
        self.command_enabled = False
        self.command_speed = 1.0
        self.safe: list[Twist] = []
        self.final: list[CmdVelFinal] = []
        self.final_times: list[float] = []
        self.startup_values: dict[str, str] = {}
        self.local_costmaps: list[Costmap] = []
        self.global_costmaps: list[Costmap] = []
        self.input_cycles = 0
        self.sensor_trace = deque(maxlen=40)
        self.costmap_trace = deque(maxlen=40)
        self.monitor_states: list[CollisionMonitorState] = []
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.scan_pub = self.create_publisher(
            LaserScan, "/scan_clean", qos_profile_sensor_data
        )
        self.local_odom_pub = self.create_publisher(Odometry, "/odometry/local", 10)
        self.global_odom_pub = self.create_publisher(Odometry, "/odometry/global", 10)
        self.create_subscription(Twist, "/cmd_vel_safe", self.safe.append, 10)
        self.create_subscription(
            CmdVelFinal, "/cmd_vel_final", self._on_final, 10
        )
        self.create_subscription(
            DiagnosticArray, "/navigation_startup/diagnostics", self._on_startup, 10
        )
        self.create_subscription(
            Costmap, "/local_costmap/costmap_raw", self._on_local_costmap, 10
        )
        self.create_subscription(
            Costmap, "/global_costmap/costmap_raw", self.global_costmaps.append, 10
        )
        self.create_subscription(
            CollisionMonitorState,
            "/collision_monitor_state",
            self.monitor_states.append,
            10,
        )
        self._tf_broadcaster = TransformBroadcaster(self)
        self._timer = self.create_timer(0.05, self._publish_inputs)

    def _on_local_costmap(self, message: Costmap) -> None:
        self.local_costmaps.append(message)
        self.costmap_trace.append((
            time.monotonic(), message.header.stamp.sec,
            message.header.stamp.nanosec,
            _lethal_side_return_cells(message, 1),
            _lethal_side_return_cells(message, -1),
        ))

    def input_diagnostics(self) -> str:
        return (
            f"domain={_DOMAIN_ID}; sensors={list(self.sensor_trace)}; "
            f"local_history={list(self.costmap_trace)}; "
            f"scan_publishers={[endpoint.node_name for endpoint in self.get_publishers_info_by_topic('/scan_clean')]}; "
            f"tf_publishers={[endpoint.node_name for endpoint in self.get_publishers_info_by_topic('/tf')]}"
        )

    def _on_final(self, message: CmdVelFinal) -> None:
        self.final.append(message)
        self.final_times.append(time.monotonic())

    def _on_startup(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.name == "navigation_startup":
                self.startup_values = {
                    item.key: item.value for item in status.values
                }

    def _publish_inputs(self) -> None:
        stamp = self.get_clock().now().to_msg()
        local = Odometry()
        local.header.stamp = stamp
        local.header.frame_id = "odom"
        local.child_frame_id = "base_footprint"
        local.pose.pose.orientation.w = 1.0
        local.twist.twist.linear.x = 0.0
        global_odom = Odometry()
        global_odom.header.stamp = stamp
        global_odom.header.frame_id = "map"
        global_odom.child_frame_id = "base_footprint"
        global_odom.pose.pose.orientation.w = 1.0
        self.local_odom_pub.publish(local)
        self.global_odom_pub.publish(global_odom)

        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = stamp
        map_to_odom.header.frame_id = "map"
        map_to_odom.child_frame_id = "odom"
        map_to_odom.transform.rotation.w = 1.0
        odom_to_base = TransformStamped()
        odom_to_base.header.stamp = stamp
        odom_to_base.header.frame_id = "odom"
        odom_to_base.child_frame_id = "base_footprint"
        odom_to_base.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform([map_to_odom, odom_to_base])

        if self.scan_enabled:
            scan = LaserScan()
            scan.header.stamp = (
                self.get_clock().now() - Duration(seconds=self.scan_age_s)
            ).to_msg()
            scan.header.frame_id = "base_footprint"
            scan.angle_min = -math.pi / 2.0
            scan.angle_max = math.pi / 2.0
            scan.angle_increment = math.pi / 359.0
            scan.scan_time = 0.05
            scan.range_min = 0.4
            scan.range_max = 20.0
            scan.ranges = [float("inf")] * 360
            if self.scan_ranges_override is not None:
                scan.ranges = self.scan_ranges_override
            elif self.obstacle_range is not None:
                for index in range(176, 185):
                    scan.ranges[index] = self.obstacle_range
            self.scan_pub.publish(scan)
            if self.input_cycles % 10 == 0:
                self.sensor_trace.append((
                    time.monotonic(), stamp.sec, stamp.nanosec,
                    sum(math.isfinite(value) for value in scan.ranges[:180]),
                    sum(math.isfinite(value) for value in scan.ranges[180:]),
                ))
        if self.command_enabled:
            command = Twist()
            command.linear.x = self.command_speed
            self.cmd_pub.publish(command)
        self.input_cycles += 1


def _launch(command: list[str], log_path: Path) -> subprocess.Popen:
    environment = os.environ.copy()
    environment["ROS_DOMAIN_ID"] = _DOMAIN_ID
    environment["RCUTILS_COLORIZED_OUTPUT"] = "0"
    log_file = log_path.open("w", encoding="utf-8")
    return subprocess.Popen(
        command,
        env=environment,
        stdout=log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def _assert_lifecycle_active(node: Node, node_name: str) -> None:
    client = node.create_client(GetState, f"/{node_name}/get_state")
    _spin_until(node, client.service_is_ready, 20.0, f"{node_name} state service")
    future = client.call_async(GetState.Request())
    _spin_until(node, future.done, 10.0, f"{node_name} state response")
    response = future.result()
    assert response is not None
    assert response.current_state.id == State.PRIMARY_STATE_ACTIVE, (
        node_name,
        response.current_state.label,
    )


def _tilted_low_returns_scan(roll_deg: float) -> list[float]:
    """Project the low-return perception fixture after a signed roll."""
    ranges = [float("inf")] * 360
    roll = math.radians(roll_deg)
    sine, cosine = math.sin(roll), math.cos(roll)
    for side in (-1, 1):
        for ix in range(25):
            for iy in range(26):
                x = 6.0 + 0.25 * ix
                y = side * (1.5 + 0.1 * iy)
                z = 0.08 + 0.015 * ((ix + 2 * iy) % 5)
                lateral = cosine * y - sine * z
                height = sine * y + cosine * z
                if height <= 0.20:
                    continue
                radius = math.hypot(x, lateral)
                index = int((math.atan2(lateral, x) + math.pi / 2) / (math.pi / 359))
                if 0 <= index < 360:
                    ranges[index] = min(ranges[index], radius)
    return ranges


def _lethal_side_return_cells(costmap: Costmap, side: int) -> int:
    metadata = costmap.metadata
    resolution = metadata.resolution
    width = metadata.size_x
    count = 0
    # Visit only the observation rectangle; iterating the whole rolling grid
    # on every spin needlessly competes with this node's sensor/TF timer.
    low_y, high_y = ((1.0, 4.5) if side > 0 else (-4.5, -1.0))
    first_row = max(0, math.floor((low_y - metadata.origin.position.y) / resolution - 0.5))
    last_row = min(metadata.size_y, math.ceil((high_y - metadata.origin.position.y) / resolution - 0.5) + 1)
    first_col = max(0, math.floor((5.5 - metadata.origin.position.x) / resolution - 0.5))
    last_col = min(width, math.ceil((12.5 - metadata.origin.position.x) / resolution - 0.5) + 1)
    for row in range(first_row, last_row):
        y = metadata.origin.position.y + (row + 0.5) * resolution
        if not 1.0 <= side * y <= 4.5:
            continue
        for col in range(first_col, last_col):
            x = metadata.origin.position.x + (col + 0.5) * resolution
            if 5.5 <= x <= 12.5 and costmap.data[row * width + col] == 254:
                count += 1
    return count


def test_side_return_counter_matches_full_grid_at_region_boundaries() -> None:
    for origin_x, origin_y in ((-15.0, -15.0), (5.5, -4.5), (12.5, 4.5)):
        grid = Costmap()
        grid.metadata.resolution = 0.25
        grid.metadata.size_x = grid.metadata.size_y = 120
        grid.metadata.origin.position.x = origin_x
        grid.metadata.origin.position.y = origin_y
        grid.data = [254 if index % 3 == 0 else 253 for index in range(120 * 120)]
        for side in (-1, 1):
            # Independent full-grid oracle retains the original spatial rule,
            # including both boundaries and only lethal (254) cells.
            expected = sum(
                value == 254
                and 5.5 <= origin_x + (col + 0.5) * 0.25 <= 12.5
                and 1.0 <= side * (origin_y + (row + 0.5) * 0.25) <= 4.5
                for row in range(120)
                for col, value in enumerate(grid.data[row * 120:(row + 1) * 120])
            )
            assert _lethal_side_return_cells(grid, side) == expected


def _run_navigation_real_runtime(log_path: Path, runtime_dir: Path) -> None:
    rclpy.init(domain_id=int(_DOMAIN_ID))
    fixture = SyntheticNavigationInputs()
    # Sensor/TF publication must continue independently of service waits and
    # costmap assertions. Other physical-input fixtures use the same pattern.
    executor = SingleThreadedExecutor()
    executor.add_node(fixture)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    fixture._fixture_executor_running = True
    spinner.start()
    launch_process = _launch(
        PACKAGE_LAUNCH
        + [
            "navigation_real.launch.py",
            "use_keepout:=true",
            f"zones_runtime_dir:={runtime_dir}",
            f"patrol_runtime_dir:={runtime_dir.parent / 'patrol'}",
        ],
        log_path,
    )
    try:
        _spin_until(
            fixture,
            lambda: fixture.startup_values.get("projected_keepouts_ready") == "True",
            30.0,
            "zones_manager mask_ready",
        )
        zones = fixture.create_client(GetZonesState, "/zones_manager/get_state")
        zones_state = _call(fixture, zones, GetZonesState.Request())
        assert zones_state.ok and zones_state.mask_ready
        assert zones_state.frame_id == "map"

        try:
            _spin_until(
                fixture,
                lambda: fixture.startup_values.get("state") == "ACTIVE",
                45.0,
                "navigation_startup ACTIVE without /clock",
            )
        except AssertionError as exc:
            raise AssertionError(
                f"{exc}; readiness={fixture.startup_values}; "
                f"launch_log={log_path.read_text(encoding='utf-8')[-12000:]}"
            ) from exc
        for node_name in (
            "planner_server", "controller_server", "bt_navigator", "behavior_server",
        ):
            _assert_lifecycle_active(fixture, node_name)
        _spin_until(
            fixture,
            lambda: {endpoint.node_name for endpoint in
                     fixture.get_subscriptions_info_by_topic("/goal_pose")}
            == {"nav_command_server"},
            10.0,
            "unique SALUS public goal subscription",
        )
        _spin_until(
            fixture,
            lambda: bool(fixture.local_costmaps) and bool(fixture.global_costmaps),
            20.0,
            "local and global costmaps",
        )
        for roll_deg, side in ((8.0, 1), (-8.0, -1)):
            assert _lethal_side_return_cells(fixture.local_costmaps[-1], side) <= 1
            fixture.scan_ranges_override = _tilted_low_returns_scan(roll_deg)
            try:
                _spin_until(
                    fixture,
                    lambda: bool(fixture.local_costmaps)
                    and _lethal_side_return_cells(fixture.local_costmaps[-1], side) >= 10,
                    10.0,
                    "tilted low returns marked in local costmap",
                )
            except AssertionError as exc:
                raise AssertionError(
                    f"{exc}; side={side}; input_cycles={fixture.input_cycles}; "
                    f"marked={_lethal_side_return_cells(fixture.local_costmaps[-1], side)}; "
                    f"costmaps={len(fixture.local_costmaps)}; "
                    f"scan_subscribers={fixture.scan_pub.get_subscription_count()}; "
                    f"{fixture.input_diagnostics()}; "
                    f"launch_log={log_path.read_text(encoding='utf-8')[-8000:]}"
                ) from exc
            marked_cells = _lethal_side_return_cells(fixture.local_costmaps[-1], side)
            fixture.scan_ranges_override = None
            try:
                _spin_until(
                    fixture,
                    lambda: bool(fixture.local_costmaps)
                    and _lethal_side_return_cells(fixture.local_costmaps[-1], side)
                    <= max(2, marked_cells // 20),
                    10.0,
                    "at least 95 percent of tilted returns cleared from local costmap",
                )
            except AssertionError as exc:
                raise AssertionError(
                    f"{exc}; side={side}; domain={_DOMAIN_ID}; marked={marked_cells}; "
                    f"remaining={_lethal_side_return_cells(fixture.local_costmaps[-1], side)}; "
                    f"input_cycles={fixture.input_cycles}; "
                    f"costmaps={len(fixture.local_costmaps)}; "
                    f"scan_subscribers={fixture.scan_pub.get_subscription_count()}; "
                    f"{fixture.input_diagnostics()}; "
                    f"launch_log={log_path.read_text(encoding='utf-8')[-8000:]}"
                ) from exc
            assert marked_cells >= 10
        snapshot_client = fixture.create_client(
            GetNavSnapshot, "/nav_snapshot_server/get_nav_snapshot"
        )
        _spin_until(
            fixture,
            snapshot_client.service_is_ready,
            20.0,
            "Snapshot service discovery",
        )
        snapshot_deadline = time.monotonic() + 5.0
        snapshot = None
        last_snapshot_error = ""
        while time.monotonic() < snapshot_deadline:
            future = snapshot_client.call_async(GetNavSnapshot.Request())
            remaining = snapshot_deadline - time.monotonic()
            try:
                _spin_until(
                    fixture,
                    future.done,
                    remaining,
                    "Snapshot response",
                )
            except AssertionError as exc:
                raise AssertionError(
                    f"Snapshot readiness timed out waiting for response; "
                    f"last_error={last_snapshot_error!r}; "
                    f"startup_values={fixture.startup_values}; "
                    f"local_costmaps={len(fixture.local_costmaps)}; "
                    f"global_costmaps={len(fixture.global_costmaps)}; "
                    f"launch_log={log_path.read_text(encoding='utf-8')[-12000:]}"
                ) from exc
            snapshot = future.result()
            assert snapshot is not None
            if snapshot.ok:
                break
            last_snapshot_error = str(snapshot.error)
            if not last_snapshot_error.startswith(SNAPSHOT_STARTUP_ERRORS):
                raise AssertionError(
                    f"Snapshot readiness failed: {last_snapshot_error}"
                )
            cycles_after_error = fixture.input_cycles
            remaining = snapshot_deadline - time.monotonic()
            if remaining <= 0.0:
                break
            try:
                _spin_until(
                    fixture,
                    lambda: fixture.input_cycles > cycles_after_error,
                    remaining,
                    "next fresh input cycle for Snapshot readiness",
                )
            except AssertionError as exc:
                raise AssertionError(
                    f"Snapshot readiness timed out after transient error "
                    f"{last_snapshot_error}; "
                    f"startup_values={fixture.startup_values}; "
                    f"local_costmaps={len(fixture.local_costmaps)}; "
                    f"global_costmaps={len(fixture.global_costmaps)}; "
                    f"launch_log={log_path.read_text(encoding='utf-8')[-12000:]}"
                ) from exc
        if snapshot is None or not snapshot.ok:
            raise AssertionError(
                f"Snapshot readiness timed out; last_error={last_snapshot_error!r}; "
                f"startup_values={fixture.startup_values}; "
                f"local_costmaps={len(fixture.local_costmaps)}; "
                f"global_costmaps={len(fixture.global_costmaps)}; "
                f"launch_log={log_path.read_text(encoding='utf-8')[-12000:]}"
            )
        assert snapshot.ok
        assert snapshot.mime == "image/png"
        assert snapshot.width > 0 and snapshot.height > 0
        assert bytes(snapshot.image_png).startswith(b"\x89PNG\r\n\x1a\n")
        assert snapshot.layers.local_costmap
        assert fixture.count_publishers("/clock") == 0
        assert fixture.count_publishers("/cmd_vel_safe") == 1
        assert fixture.count_publishers("/cmd_vel_final") == 1
        route_state = _call(
            fixture,
            fixture.create_client(
                GetRouteMissionState, "/route_executor/get_route_mission_state"),
            GetRouteMissionState.Request(),
        )
        patrol_state = _call(
            fixture,
            fixture.create_client(
                GetPatrolMissionState, "/route_executor/get_patrol_mission_state"),
            GetPatrolMissionState.Request(),
        )
        assert route_state.ok and not route_state.active and route_state.status == "IDLE"
        assert patrol_state.ok and not patrol_state.active
        assert patrol_state.phase == "idle" and patrol_state.status == "IDLE"
        assert all(
            math.isclose(message.twist.linear.x, 0.0, abs_tol=1e-6)
            and math.isclose(message.twist.angular.z, 0.0, abs_tol=1e-6)
            for message in fixture.final
        )

        planner = ActionClient(fixture, ComputePathToPose, "/compute_path_to_pose")
        _spin_until(fixture, planner.server_is_ready, 20.0, "ComputePathToPose action")
        goal = ComputePathToPose.Goal()
        goal.use_start = True
        goal.planner_id = "GridBased"
        for pose, x in ((goal.start, 0.0), (goal.goal, 8.0)):
            pose.header.stamp = fixture.get_clock().now().to_msg()
            pose.header.frame_id = "map"
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
        send_future = planner.send_goal_async(goal)
        _spin_until(fixture, send_future.done, 15.0, "ComputePathToPose goal response")
        handle = send_future.result()
        assert handle is not None and handle.accepted
        result_future = handle.get_result_async()
        _spin_until(fixture, result_future.done, 20.0, "ComputePathToPose result")
        result = result_future.result().result
        assert result is not None
        if hasattr(result, "error_code"):
            assert result.error_code == ComputePathToPose.Result.NONE, getattr(
                result, "error_msg", "planner returned an error"
            )
        assert result.path.header.frame_id == "map"
        assert result.path.poses
        for pose in result.path.poses:
            assert all(
                math.isfinite(value)
                for value in (
                    pose.pose.position.x,
                    pose.pose.position.y,
                    pose.pose.orientation.x,
                    pose.pose.orientation.y,
                    pose.pose.orientation.z,
                    pose.pose.orientation.w,
                )
            )

        fixture.command_enabled = True
        fixture.safe.clear()
        fixture.final.clear()
        fixture.final_times.clear()
        _spin_until(
            fixture,
            lambda: any(m.linear.x == 1.0 for m in fixture.safe) and any(
                m.source == CmdVelFinal.SOURCE_SAFETY and m.brake_pct == 100
                for m in fixture.final),
            5.0,
            "stationary rover held below breakaway speed",
        )
        assert not any(m.twist.linear.x > 0.0 for m in fixture.final)
        fixture.command_speed = 1.2
        fixture.final.clear()
        fixture.final_times.clear()
        _spin_until(
            fixture,
            lambda: any(
                message.source == CmdVelFinal.SOURCE_AUTO
                and message.twist.linear.x > 0.5
                for message in fixture.final
            ),
            10.0,
            "forward command through /cmd_vel_final",
        )

        # A live publisher with expired source stamps must not refresh safety.
        # Keep commands and TF flowing, and verify the monitor actually rejects
        # the source while the final arbiter holds a zero command.
        fixture.scan_age_s = 2.0
        fixture.final.clear()
        fixture.final_times.clear()
        expired_started = time.monotonic()
        _spin_until(
            fixture,
            lambda: time.monotonic() - expired_started > 1.8,
            3.0,
            "continuously received scans with expired source stamps",
        )
        expired_outputs = [
            message for message, timestamp in zip(fixture.final, fixture.final_times)
            if timestamp >= expired_started + 1.1
        ]
        assert expired_outputs, "expired source must produce explicit stop output"
        positive = [m.twist.linear.x for m in expired_outputs if m.twist.linear.x > 0.0]
        assert not positive, f"expired source allowed positive commands: {positive}"
        assert all(
            message.source == CmdVelFinal.SOURCE_SAFETY
            and message.twist.linear.x == 0.0
            and message.twist.angular.z == 0.0
            for message in expired_outputs
        ), "receiving expired scans must not authorize automatic motion"
        assert "Ignoring the source" in log_path.read_text()
        fixture.scan_age_s = 0.0
        fixture.final.clear()
        _spin_until(
            fixture,
            lambda: any(
                message.source == CmdVelFinal.SOURCE_AUTO
                and message.twist.linear.x > 0.5
                for message in fixture.final
            ),
            5.0,
            "automatic command recovers after fresh source stamps return",
        )

        # Let the safety owner observe the cluster before asserting the final
        # command boundary, avoiding an in-flight clear-scan command.
        fixture.obstacle_range = 0.5
        fixture.safe.clear()
        _spin_until(
            fixture,
            lambda: any(
                message.linear.x == 0.0 and message.angular.z == 0.0
                for message in fixture.safe
            ),
            5.0,
            "collision monitor safe stop for footprint obstacle",
        )
        fixture.final.clear()
        fixture.final_times.clear()
        obstacle_started = time.monotonic()
        _spin_until(
            fixture,
            lambda: any(
                message.twist.linear.x == 0.0
                and message.twist.angular.z == 0.0
                for message in fixture.final
            ),
            10.0,
            "safe stop for obstacle inside footprint",
        )
        assert not any(
            message.source == CmdVelFinal.SOURCE_AUTO
            and message.twist.linear.x > 0.0
            and timestamp >= obstacle_started
            for message, timestamp in zip(fixture.final, fixture.final_times[-len(fixture.final):])
        )

        fixture.final.clear()
        fixture.final_times.clear()
        fixture.obstacle_range = None
        fixture.scan_enabled = False
        stale_started = time.monotonic()
        timeout_boundary = stale_started + 1.1
        _spin_until(
            fixture,
            lambda: time.monotonic() - stale_started > 1.8,
            3.0,
            "source timeout after stopping /scan_clean",
        )
        assert not any(
            message.twist.linear.x > 0.0
            for message, timestamp in zip(fixture.final, fixture.final_times)
            if message.source == CmdVelFinal.SOURCE_AUTO and timestamp >= timeout_boundary
        )
        assert launch_process.poll() is None
    finally:
        _stop_launch(launch_process)
        executor.shutdown(timeout_sec=5.0)
        spinner.join(timeout=5.0)
        fixture.destroy_node()
        rclpy.shutdown()


def test_navigation_real_pc_runtime_without_clock() -> None:
    """Exercise startup, planning and safety with only synthetic PC inputs."""
    with tempfile.TemporaryDirectory(prefix="salus-navigation-real-", dir="/tmp") as temp:
        root = Path(temp)
        _run_navigation_real_runtime(root / "navigation_real.log", root / "empty-zones")


class ZonesFromLLFixture(Node):
    """Minimal local datum converter for the isolated zones contract test."""

    def __init__(self) -> None:
        super().__init__("zones_real_fromll_fixture")
        self.create_service(FromLL, "/fromLL", self._from_ll)
        projected_qos = QoSProfile(depth=1)
        projected_qos.reliability = ReliabilityPolicy.RELIABLE
        projected_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.projected: list[ProjectedKeepoutState] = []
        self.create_subscription(
            ProjectedKeepoutState,
            "/zones_manager/projected_keepouts",
            self.projected.append,
            projected_qos,
        )

    @staticmethod
    def _from_ll(request: FromLL.Request, response: FromLL.Response):
        response.map_point = Point()
        response.map_point.x = request.ll_point.longitude
        response.map_point.y = request.ll_point.latitude
        response.map_point.z = request.ll_point.altitude
        return response


def test_navigation_zones_real_projects_one_small_polygon() -> None:
    """Keepout projection is covered independently from the Nav2 long-range smoke."""
    rclpy.init(domain_id=int(_DOMAIN_ID))
    fixture = ZonesFromLLFixture()
    with tempfile.TemporaryDirectory(prefix="salus-zones-real-", dir="/tmp") as temp:
        root = Path(temp)
        process = _launch(
            PACKAGE_LAUNCH
            + [
                "navigation_zones_real.launch.py",
                "use_keepout:=true",
                f"runtime_dir:={root / 'empty-zones'}",
            ],
            root / "zones_real.log",
        )
        try:
            setter = fixture.create_client(SetZonesGeoJson, "/zones_manager/set_geojson")
            getter = fixture.create_client(GetZonesState, "/zones_manager/get_state")
            _spin_until(fixture, setter.service_is_ready, 20.0, "SetZonesGeoJson service")
            _spin_until(fixture, getter.service_is_ready, 20.0, "GetZonesState service")
            document = {
                "type": "FeatureCollection",
                "features": [{
                    "type": "Feature",
                    "properties": {"id": "small", "enabled": True},
                    "geometry": {
                        "type": "Polygon",
                        "coordinates": [[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]]],
                    },
                }],
            }
            response = _call(
                fixture,
                setter,
                SetZonesGeoJson.Request(geojson=json.dumps(document)),
            )
            assert response.ok
            _spin_until(
                fixture,
                lambda: bool(fixture.projected)
                and fixture.projected[-1].header.frame_id == "map"
                and len(fixture.projected[-1].polygons) == 1,
                10.0,
                "one projected map-frame polygon",
            )
            state = _call(fixture, getter, GetZonesState.Request())
            assert state.ok and state.mask_ready
            assert state.frame_id == "map"
            assert len(fixture.projected[-1].polygons) == 1
        finally:
            _stop_launch(process)
            fixture.destroy_node()
            rclpy.shutdown()
