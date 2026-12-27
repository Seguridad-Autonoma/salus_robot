"""Independent ROS subscriber with a bounded, asynchronous SQLite writer."""
import fcntl
import json
import math
import os
import subprocess
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Lock, RLock, Thread
from collections import Counter
from copy import deepcopy
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos_event import SubscriptionEventCallbacks
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

from diagnostic_msgs.msg import KeyValue
from std_msgs.msg import Bool
from nav2_msgs.srv import GetCostmap
from salus_interfaces.msg import CmdVelFinal, NavEvent, PlannerSnapshot, PlannerTrace

from .archive import Archive
from .contention import attempt, sqlite_busy
from .costmaps import FULL_COSTMAPS, PATCHES, MapBase
from .losses import Losses
from .native import NativeReceiver, PASSIVE
from .policy import NS, SteeringJump, navigation_reason


TOPICS = frozenset("""
/plan /route_executor/active_chunk_path /route_executor/mission_path
/lookahead_point /lookahead_collision_arc /path_health /tf /tf_static
/odometry/global /odometry/local /odometry/gps /imu/data /imu/data_global
/salus/gps/fix /salus/imu/data /gps/filtered /gps/rtk_status /gps/course_heading
/localization/orientation /localization/gnss_guard/status /localization/gnss_guarded
/localization/heading_guarded /salus/hardware/gnss_primary/rtk_status /odometry/local_global
/scan /scan_clean /local_costmap/costmap
/local_costmap/costmap_updates /global_costmap/costmap /global_costmap/costmap_updates
/collision_monitor_state /nav_command_server/events /nav_command_server/telemetry
/cmd_vel /cmd_vel_safe /cmd_vel_final /controller/drive_telemetry /rosout
/controller_server/path_events /controller_server/waypoint_arrival /planner_server/trace
/navigate_to_pose/_action/status /navigate_through_poses/_action/status
/follow_path/_action/status /diagnostics
""".split())
IMU_TOPICS = frozenset({"/imu/data", "/imu/data_global", "/salus/imu/data"})
BASELINES = frozenset({
    "/tf_static", "/plan", "/route_executor/active_chunk_path",
})
# Nav2 can publish the global grid only once before discovery. Request
# its last sample, never historical patches from a different grid.
GLOBAL_GRID = "/global_costmap/costmap"
DURABLE_TOPICS = frozenset({
    "/tf_static", "/route_executor/mission_path", "/route_executor/active_chunk_path", GLOBAL_GRID,
})
RELIABLE_TRACE_TOPICS = frozenset({"/planner_server/trace", "/controller_server/path_events"})
SNAPSHOT = "/salus/incident/planner_snapshot"
REQUIRED_TOPICS = frozenset({"/plan", "/tf", "/odometry/global", "/scan", "/cmd_vel_final"})


CONFIG_PARAMETERS = {
    "/planner_server": ("planner_plugins", "GridBased.plugin", "GridBased.minimum_turning_radius"),
    "/controller_server": (
        "controller_frequency", "controller_plugins", "FollowPath.plugin",
        "FollowPath.lookahead_dist", "FollowPath.min_lookahead_dist",
        "FollowPath.max_lookahead_dist", "FollowPath.lookahead_time",
        "FollowPath.use_velocity_scaled_lookahead_dist", "FollowPath.desired_linear_vel",
        "FollowPath.min_approach_linear_velocity", "FollowPath.use_collision_detection",
        "FollowPath.max_allowed_time_to_collision_up_to_carrot",
    ),
    "/local_costmap/local_costmap": ("resolution", "footprint", "robot_radius", "plugins"),
    "/global_costmap/global_costmap": ("resolution", "footprint", "robot_radius", "plugins"),
    "/navsat_transform": ("datum", "yaw_offset", "magnetic_declination_radians"),
    "/map_gps_absolute_measurement": ("datum_lat", "datum_lon", "datum_yaw_deg"),
    "/salus_from_ll": ("datum_lat", "datum_lon", "datum_yaw_deg"),
}


def source_version():
    if os.getenv("SOURCE_SHA"):
        return os.environ["SOURCE_SHA"]
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL, timeout=2,
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def history_depth(topic):
    if topic in DURABLE_TOPICS:
        return 1 if topic == GLOBAL_GRID else 100
    # Buffer extra IMU samples only in the recorder, independently of the writer queue.
    return 64 if topic in IMU_TOPICS else 10


def metadata(topic, type_name):
    qos = ""
    if topic in DURABLE_TOPICS:
        depth = history_depth(topic)
        qos = (f"- history: 1\n  depth: {depth}\n  reliability: 1\n  durability: 1\n"
               "  deadline: {sec: 9223372036, nsec: 854775807}\n"
               "  lifespan: {sec: 9223372036, nsec: 854775807}\n"
               "  liveliness: 1\n  liveliness_lease_duration: {sec: 9223372036, nsec: 854775807}\n"
               "  avoid_ros_namespace_conventions: false\n")
    return rosbag2_py.TopicMetadata(
        name=topic, type=type_name, serialization_format="cdr", offered_qos_profiles=qos,
    )


class WriteBusy(Exception):
    """The current segment can no longer accept this record."""


class Recorder(Node):
    def __init__(self):
        super().__init__("incident_recorder")
        self.root = Path(self.declare_parameter("root", "runtime/incidents").value)
        self.segment_ns = self.positive("segment_s", 30) * NS
        self.pre = self.positive("pre_s", 900)
        self.post = self.positive("post_s", 120)
        self.ring_bytes = self.positive("ring_bytes", 2 << 30)
        self.archive_bytes = self.positive("archive_bytes", 10 << 30)
        self.free_bytes = self.positive("minimum_free_bytes", 10 << 30)
        rate = self.declare_parameter("costmap_max_hz", 0.5).value
        if not math.isfinite(rate) or rate < 0:
            raise ValueError("costmap_max_hz must be finite and non-negative")
        self.costmap_period = NS / rate if rate else 0
        self.config_snapshot = self.declare_parameter("context_json", "").value
        threshold = self.declare_parameter("steering_jump_per_m", 0.18).value
        if not math.isfinite(threshold) or threshold <= 0:
            raise ValueError("steering_jump_per_m must be finite and positive")
        self.jump = SteeringJump(threshold)
        self.version = source_version()
        self.operator_context = {}
        if self.config_snapshot:
            raw_context = json.loads(Path(self.config_snapshot).read_text())
            for key in ("profile", "datum"):
                if key in raw_context and (
                    key == "profile" and raw_context[key] in {"sim", "real"}
                    or key == "datum" and isinstance(raw_context[key], list)
                    and len(raw_context[key]) == 3
                    and all(isinstance(value, (int, float)) and math.isfinite(value)
                            for value in raw_context[key])
                ):
                    self.operator_context[key] = raw_context[key]
        self.effective = {}
        self.active_queries = self.declare_parameter("active_queries", False).value
        self.parameter_clients = {
            name: self.create_client(GetParameters, name + "/get_parameters")
            for name in CONFIG_PARAMETERS
        } if self.active_queries else {}
        self.parameter_requests = {}
        self.planner_maps = (self.create_client(GetCostmap, "/global_costmap/get_costmap")
                             if self.active_queries else None)
        self.planner_requests = {}
        self.planner_goals = {}

        if self.active_queries:
            self.create_timer(30., self.read_config)
        self.queue = Queue(maxsize=2048)
        self.trigger_queue = Queue(maxsize=32)
        self.byte_lock = Lock()
        self.queued_bytes = 0
        self.losses = Losses()
        self.stopping = Event()
        self.subscriptions_by_topic = {}
        self.publisher = self.create_publisher(
            NavEvent, "/salus/incident/events", QoSProfile(
                depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.mission = ""
        self.mission_context = {}
        self.create_timer(1., self.discover)
        if self.active_queries:
            self.read_config()
        self.progress = self.create_publisher(Bool, "/salus/incident/write_progress", 1)
        self.last_progress = None
        # Do not start either worker until configuration and native loading succeed.
        self.arrival = RLock()
        hybrid = self.declare_parameter(
            "hybrid_dispatch", True, ParameterDescriptor(read_only=True),
        ).value
        self.receiver = NativeReceiver(self.reception_failed) if hybrid else None
        self.worker = Thread(target=self.run_guarded, name="incident-sqlite-writer")
        self.worker.start()
        if self.receiver:
            try:
                self.receiver.thread.start()
            except BaseException:
                self.stopping.set()
                self.worker.join()
                raise

    def reception_failed(self):
        with self.arrival, self.byte_lock:
            self.losses.add("incident_receiver", "native_failure")
            self.stopping.set()

    def close(self):
        # Stop all producers before signalling the writer to drain the queues.
        try:
            if self.receiver:
                self.receiver.close()
        finally:
            self.expire_planning_maps(shutdown=True)
            self.stopping.set()
            self.worker.join()
            if self.receiver and self.receiver.failure:
                self.report_write(False)

    def positive(self, name, default):
        value = self.declare_parameter(name, default).value
        if value <= 0:
            raise ValueError(f"{name} must be positive")
        return value

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def discover(self):
        self.expire_planning_maps()
        advertised = dict(self.get_topic_names_and_types())
        for topic in TOPICS - self.subscriptions_by_topic.keys():
            types = advertised.get(topic)
            if not types or len(types) != 1:
                continue
            type_name = types[0]
            message_type = get_message(type_name)
            durable = topic in DURABLE_TOPICS
            reliable = durable or topic in RELIABLE_TRACE_TOPICS
            qos = QoSProfile(
                depth=history_depth(topic),
                reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL if durable else DurabilityPolicy.VOLATILE,
            )

            def callback(raw, name=topic, kind=type_name, cls=message_type):
                self.receive(name, kind, cls, raw)

            if self.receiver and topic in PASSIVE:
                self.receiver.subscribe(topic, self.resolve_topic_name(topic), type_name, qos, callback)
                self.subscriptions_by_topic[topic] = self.receiver
                continue
            self.subscriptions_by_topic[topic] = self.create_subscription(
                message_type, topic, callback, qos, raw=True,
                # Humble adds one incompatible-QoS waitable per subscription.
                # Volatile best-effort readers accept both durability and
                # reliability offers. Keep warnings for stricter readers.
                event_callbacks=SubscriptionEventCallbacks(use_default_callbacks=reliable),
            )

    def read_config(self):
        for node, client in self.parameter_clients.items():
            pending = self.parameter_requests.get(node)
            if pending and pending.done():
                result = pending.result() if pending.exception() is None else None
                if result:
                    values = {}
                    for name, value in zip(CONFIG_PARAMETERS[node], result.values):
                        if value.type:
                            values[name] = parameter_value_to_python(value)
                    self.effective = {**self.effective, node: values}
            if client.service_is_ready() and (pending is None or pending.done()):
                self.parameter_requests[node] = client.call_async(
                    GetParameters.Request(names=list(CONFIG_PARAMETERS[node])),
                )

    def snapshot_loss(self, reason, phase):
        with self.byte_lock:
            self.losses.add(SNAPSHOT, f"{reason}:{phase}")

    def expire_planning_maps(self, *, shutdown=False):
        now = time.monotonic()
        for request, (started, phase) in tuple(self.planner_requests.items()):
            if shutdown or (now - started > 2.0 and not request.done()):
                self.planner_requests.pop(request)
                self.planner_maps.remove_pending_request(request)
                self.snapshot_loss("shutdown" if shutdown else "timeout", phase)

    def capture_planning_map(self, trace):
        self.expire_planning_maps()
        phase = {PlannerTrace.REQUESTED: "requested", PlannerTrace.FINISHED: "finished",
                 PlannerTrace.ADOPTED: "adopted"}.get(trace.phase, "unknown")
        if not self.planner_maps.service_is_ready():
            return self.snapshot_loss("service_unavailable", phase)
        if len(self.planner_requests) >= 3:
            return self.snapshot_loss("inflight_limit", phase)
        try:
            future = self.planner_maps.call_async(GetCostmap.Request())
        except RuntimeError:
            return self.snapshot_loss("request_error", phase)
        self.planner_requests[future] = (time.monotonic(), phase)

        def save(response):
            pending = self.planner_requests.pop(response, None)
            if pending is None:
                return  # The watchdog already accounted for this request.
            if response.cancelled() or response.exception() is not None or response.result() is None:
                return self.snapshot_loss("response_error", phase)
            with self.arrival:
                received = self.get_clock().now()
                snapshot = PlannerSnapshot(
                    trace=trace, received_at=received.to_msg(), costmap=response.result().map)
                raw = serialize_message(snapshot)
                self.enqueue(received.nanoseconds, SNAPSHOT, "salus_interfaces/msg/PlannerSnapshot",
                             raw, SNAPSHOT, None)

        future.add_done_callback(save)

    def receive(self, topic, kind, cls, raw):
        # A stamp inversion would reset the ring. Include service replies in this order.
        with self.arrival:
            self._receive(topic, kind, cls, raw)

    def _receive(self, topic, kind, cls, raw):
        stamp = self.now_ns()
        if stamp <= 0 or self.stopping.is_set():
            return
        reason = None
        baseline_key = topic
        if topic == "/tf_static":
            message = deserialize_message(raw, cls)
            baseline_key = (topic, tuple(sorted(tf.child_frame_id for tf in message.transforms)))
        elif topic == "/cmd_vel_final":
            message = deserialize_message(raw, CmdVelFinal)
            if self.jump.observe(stamp, message.source, message.twist.linear.x, message.twist.angular.z):
                reason = "STEERING_CURVATURE_JUMP"
        elif topic == "/nav_command_server/events":
            message = deserialize_message(raw, NavEvent)
            details = {item.key: item.value for item in message.details}
            if message.code in {"PATROL_MISSION_STARTED", "ROUTE_LOOP_STARTED"}:
                self.mission = details.get("mission_id", "")
                self.mission_context = {"mission_start": details}
            reason = navigation_reason(message.code, details)
        elif topic == "/path_health":
            message = deserialize_message(raw, cls)
            if message.state == message.STOP_AND_WAIT and message.reason.endswith(":PLANNER_U_TURN"):
                reason = "PLANNER_U_TURN"
        elif topic == "/planner_server/trace" and self.active_queries:
            trace = deserialize_message(raw, PlannerTrace)
            if trace.phase == PlannerTrace.FINISHED and trace.succeeded:
                header = trace.path_header.stamp
                key = (header.sec, header.nanosec)
                self.planner_goals[key] = trace
                if len(self.planner_goals) > 32:
                    self.planner_goals.pop(next(iter(self.planner_goals)))
            self.capture_planning_map(trace)
        elif topic == "/controller_server/path_events":
            message = deserialize_message(raw, cls)
            if self.active_queries and message.kind == message.PLAN_RECEIVED:
                stamp_key = message.path_header.stamp
                trace = deepcopy(self.planner_goals.get((stamp_key.sec, stamp_key.nanosec),
                                                        PlannerTrace(path_header=message.path_header)))
                trace.phase = PlannerTrace.ADOPTED
                trace.stamp = message.stamp
                trace.succeeded = True
                self.capture_planning_map(trace)
            if message.kind == message.COLLISION_PREDICTED:
                reason = "PREDICTED_COLLISION"
        elif topic == "/rosout":
            message = deserialize_message(raw, cls)
            if message.name == self.get_name():
                return
            if "RegulatedPurePursuitController detected collision ahead" in message.msg:
                reason = "PREDICTED_COLLISION"
            elif message.level < 30:
                return
        self.enqueue(stamp, topic, kind, raw, baseline_key, reason)

    def enqueue(self, stamp, topic, kind, raw, baseline_key, reason):
        with self.byte_lock:
            try:
                over_budget = self.queued_bytes + len(raw) > 32 << 20
                if over_budget:
                    raise Full
                self.queue.put_nowait((stamp, topic, kind, raw, baseline_key, reason,
                                       self.mission, self.mission_context, self.losses.epochs))
                self.queued_bytes += len(raw)
            except Full:
                self.losses.add(topic, "queue_bytes" if over_budget else "queue_items")
                if reason:
                    try:
                        self.trigger_queue.put_nowait((stamp, reason, self.mission, self.mission_context))
                    except Full:
                        self.losses.add("incident_trigger", "trigger_queue_full")

    def capture_context(self):
        return {"source_version": self.version, "config": self.effective,
                "hybrid_dispatch": self.receiver is not None,
                "operator_context": self.operator_context, "active_queries": self.active_queries,
                "costmap_max_hz": NS / self.costmap_period if self.costmap_period else 0,
                "wall_time_ns": time.time_ns(), "ros_time_ns": self.now_ns()}

    def notify(self, info):
        message = NavEvent()
        message.stamp = self.get_clock().now().to_msg()
        message.component = "incident_recorder"
        message.code = "NAVIGATION_INCIDENT"
        message.severity = 1
        message.details = [KeyValue(key=key, value=str(info.get(key, ""))) for key in
                           ("id", "status", "mission_id", "trigger_ns")]
        if rclpy.ok():
            self.publisher.publish(message)

    def report_write(self, ok):
        now = time.monotonic()
        if ok and self.last_progress is not None and now - self.last_progress < 1.:
            return
        self.last_progress = now if ok else None
        if not rclpy.ok():
            return
        try:
            self.progress.publish(Bool(data=ok))
        except RuntimeError as error:
            # A reporting failure must not terminate SQLite recording.
            self.get_logger().warning(f"Write progress unavailable: {error}", throttle_duration_sec=10.)

    def run_guarded(self):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            with (self.root / ".writer.lock").open("a") as lease:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.run()
        except (OSError, RuntimeError, ValueError) as error:
            self.get_logger().error(f"Incident recorder unavailable: {error}")
        finally:
            self.stopping.set()

    def run(self):
        archive = Archive(self.root, self.notify, pre=self.pre, post=self.post,
                          ring_bytes=self.ring_bytes, archive_bytes=self.archive_bytes, required_topics=REQUIRED_TOPICS,
                          free_bytes=self.free_bytes, context=self.capture_context)
        writer = folder = None
        end = start = None
        previous_stamp = archive.latest_stamp()
        segment_bytes = 0
        registered, topics, baselines = set(), {}, {}

        maps = {}
        epochs = dict.fromkeys(FULL_COSTMAPS, 0)
        map_bases, map_issues = {}, {}

        def close():
            nonlocal writer
            if writer is None:
                return
            writer = None  # Humble finalizes SQLite and metadata in the destructor.
            with self.byte_lock:
                drops, drop_reasons = self.losses.drain()
            archive.add(folder, dict(start_ns=start, end_ns=end, topics=topics, drops=drops,
                                     drop_reasons=drop_reasons, map_bases=map_bases,
                                     map_issues=map_issues))

        def write(stamp, topic, kind, raw):
            nonlocal segment_bytes
            if topic not in registered:
                try:
                    writer.create_topic(metadata(topic, kind))
                except RuntimeError as error:
                    if not sqlite_busy(error):
                        raise
                    # Humble remembers the topic before SQLite inserts it.
                    # Repeating create_topic on this writer silently does nothing.
                    self.report_write(False)
                    raise WriteBusy() from error
                registered.add(topic)

            if not attempt(lambda: writer.write(topic, raw, stamp),
                           self.stopping.wait, lambda: self.report_write(False)):
                raise WriteBusy()
            segment_bytes += len(raw)
            stats = topics.get(topic)
            if stats is None:
                stats = topics[topic] = dict(first_ns=stamp, count=0)
            stats["last_ns"] = stamp
            stats["count"] += 1

        def write_base(stamp, name, base):
            write(stamp, name, "nav_msgs/msg/OccupancyGrid", base.payload())
            base.pending = False
            map_bases.setdefault(name, []).append(dict(written_ns=stamp, **base.provenance()))

        try:
            while not self.stopping.is_set() or not self.queue.empty() or not self.trigger_queue.empty():
                if not self.trigger_queue.empty():
                    archive.trigger(*self.trigger_queue.get_nowait())
                try:
                    item = self.queue.get(timeout=.25)
                except Empty:
                    if writer and (self.now_ns() >= start + self.segment_ns
                                   or (archive.pending and self.now_ns() >= archive.pending[1]["end_ns"])):
                        close()
                    archive.advance(self.now_ns())
                    continue
                stamp, topic, kind, raw, key, reason, mission, context, generation = item
                with self.byte_lock:
                    self.queued_bytes -= len(raw)
                if generation is not epochs:
                    for name in FULL_COSTMAPS:
                        if epochs[name] != generation[name]:
                            maps.pop(name, None)
                    epochs = generation
                if stamp <= 0:
                    continue
                if previous_stamp is not None and stamp < previous_stamp:
                    close()
                    archive.reset_clock()
                    baselines.clear()
                    maps.clear()
                previous_stamp = stamp
                if writer and (stamp >= start + self.segment_ns
                               or segment_bytes >= 64 << 20
                               or (archive.pending and stamp > archive.pending[1]["end_ns"])):
                    close()
                if archive.pending and stamp > archive.pending[1]["end_ns"]:
                    archive.advance(stamp)
                if reason:
                    archive.trigger(stamp, reason, mission, context)
                try:
                    if writer is None:
                        archive.prune()
                        if not archive.has_space():
                            archive.trim_ring(stamp)
                        if not archive.has_space():
                            with self.byte_lock:
                                self.losses.add(topic, "disk_floor")
                            maps.pop(PATCHES.get(topic, topic), None)
                            continue
                        start = end = stamp
                        folder = archive.active / f"{stamp:020d}-{time.time_ns()}"
                        writer = rosbag2_py.SequentialWriter()
                        writer.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id="sqlite3"),
                                    rosbag2_py.ConverterOptions("", ""))
                        registered, topics = set(), {}
                        segment_bytes = 0
                        map_bases, map_issues = {}, {}
                        for name, base in maps.items():
                            if name != topic:  # A new full grid supersedes the seed.
                                write_base(stamp, name, base)
                        for name, type_name, payload in baselines.values():
                            write(stamp, name, type_name, payload)
                    if topic in BASELINES:
                        baselines[key] = (topic, kind, raw)
                    if topic in FULL_COSTMAPS:
                        limited = (topic in topics and
                                   stamp - topics[topic]["last_ns"] < self.costmap_period)
                        maps[topic] = MapBase(raw, stamp, pending=limited)
                        if limited:
                            continue
                    elif topic in PATCHES:
                        name = PATCHES[topic]
                        base = maps.get(name)
                        if base and base.pending:
                            # A patch may refer to a different rolling origin. Emit
                            # the exact deferred grid before applying that patch.
                            write_base(stamp, name, base)
                        problem = base.apply(raw) if base else "missing_base"
                        if problem:
                            maps.pop(name, None)
                            map_issues.setdefault(topic, Counter())[problem] += 1
                    write(stamp, topic, kind, raw)
                    end = stamp
                    self.report_write(True)
                except WriteBusy:
                    pass
                except RuntimeError as error:
                    # Opening a storage plugin may also encounter contention.
                    if not sqlite_busy(error):
                        raise
                    self.report_write(False)
                    writer = None
                else:
                    continue
                # Leave the exception scope before destroying the C++ writer.
                # Preserve the pending incident and only the confirmed prefix.
                with self.byte_lock:
                    self.losses.add(topic, "sqlite_busy")
                maps.clear()
                self.get_logger().warning("SQLite busy, rotating incident segment")
                close()
                self.stopping.wait(.25)
        except (RuntimeError, OSError) as error:
            self.get_logger().error(f"Incident recording interrupted: {error}")
            self.stopping.set()
        finally:
            try:
                close()
                archive.finish("recorder_stopped")
            except (RuntimeError, OSError) as error:
                self.get_logger().error(f"Could not finalize incident: {error}")


def main():
    os.nice(10)
    rclpy.init()
    try:
        node = Recorder()
        try:
            executor = rclpy.get_global_executor()
            executor.add_node(node)
            while rclpy.ok() and not node.stopping.is_set():
                executor.spin_once(timeout_sec=.25)
            if rclpy.ok() and node.stopping.is_set():
                raise RuntimeError("Incident recording stopped unexpectedly")
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            try:
                node.close()
            finally:
                node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
