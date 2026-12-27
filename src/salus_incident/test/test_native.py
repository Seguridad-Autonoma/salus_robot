"""Receiver selection, dispatch contract and observed worker failures."""
import sys
from threading import Event
from unittest.mock import Mock

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from salus_incident.native import NativeReceiver, PASSIVE
from salus_incident.recorder import DURABLE_TOPICS, Recorder, RELIABLE_TRACE_TOPICS, TOPICS


@pytest.fixture
def context(tmp_path, request):
    rclpy.init(args=["--ros-args", "-p", f"root:={tmp_path}", "-p", "minimum_free_bytes:=1",
                     *getattr(request, "param", [])])
    yield
    rclpy.shutdown()


def test_hybrid_is_default_and_stops_with_writer(context):
    node = Recorder()
    try:
        assert isinstance(node.receiver, NativeReceiver)
        assert node.receiver.thread.is_alive()
        assert node.capture_context()["hybrid_dispatch"] is True
    finally:
        node.close()
        node.destroy_node()
    assert not node.receiver.thread.is_alive() and not node.worker.is_alive()


@pytest.mark.parametrize("context", [["-p", "hybrid_dispatch:=false"]], indirect=True)
def test_python_does_not_load_cpp_or_switch_while_recording(context, monkeypatch):
    monkeypatch.setitem(sys.modules, "salus_navigation_dispatch", None)
    node = Recorder()
    try:
        assert node.receiver is None
        assert node.capture_context()["hybrid_dispatch"] is False
        result, = node.set_parameters([Parameter("hybrid_dispatch", value=True)])
        assert not result.successful
    finally:
        node.close()
        node.destroy_node()


HYBRID = ["-p", "hybrid_dispatch:=true"]


@pytest.mark.parametrize("hybrid", [False, True])
def test_discovery_reserves_extra_history_only_for_imu(hybrid):
    # Inspect both registration paths without creating publishers or starting workers.
    node = Mock()
    node.subscriptions_by_topic = {}
    node.receiver = Mock() if hybrid else None
    node.resolve_topic_name.side_effect = lambda topic: topic
    imu = {"/imu/data", "/salus/imu/data", "/imu/data_global"}
    graph = {topic: ["sensor_msgs/msg/Imu"] for topic in imu}
    graph.update({"/odometry/local": ["nav_msgs/msg/Odometry"],
                  "/tf": ["tf2_msgs/msg/TFMessage"], "/scan": ["sensor_msgs/msg/LaserScan"]})
    node.get_topic_names_and_types.return_value = graph.items()

    Recorder.discover(node)
    if hybrid:
        node.create_subscription.assert_not_called()
        calls = node.receiver.subscribe.call_args_list
        qos_by_topic = {call.args[0]: call.args[3] for call in calls}
    else:
        calls = node.create_subscription.call_args_list
        qos_by_topic = {call.args[1]: call.args[3] for call in calls}
    assert qos_by_topic.keys() == graph.keys()
    for topic, qos in qos_by_topic.items():
        assert qos.depth == (64 if topic in imu else 10)
        assert qos.history == HistoryPolicy.KEEP_LAST
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
        assert qos.durability == DurabilityPolicy.VOLATILE


@pytest.mark.parametrize("context", [[], HYBRID], indirect=True)
def test_missing_extension_fails_before_starting_writer(context, monkeypatch):
    start = Mock()
    monkeypatch.setattr("salus_incident.recorder.Thread.start", start)
    monkeypatch.setitem(sys.modules, "salus_navigation_dispatch", None)
    with pytest.raises(ImportError):
        Recorder()
    start.assert_not_called()


@pytest.mark.parametrize("context", [HYBRID], indirect=True)
def test_receiver_error_is_reported_and_joins_both_workers(context, monkeypatch):
    reader = Mock()
    reader.next.side_effect = RuntimeError("synthetic reader failure")
    monkeypatch.setattr("salus_navigation_dispatch.raw_dispatcher", lambda name: reader)
    node = Recorder()
    node.report_write = Mock()
    try:
        assert node.stopping.wait(2)
        with pytest.raises(RuntimeError, match="Native reception failed") as failure:
            node.close()
        assert str(failure.value.__cause__) == "synthetic reader failure"
        node.report_write.assert_called_with(False)
        assert not node.receiver.thread.is_alive() and not node.worker.is_alive()
        assert node.losses.counts["incident_receiver", "native_failure"] == 1
    finally:
        node.destroy_node()


def test_only_opaque_best_effort_volatile_topics_are_eligible(monkeypatch):
    assert PASSIVE <= TOPICS - DURABLE_TOPICS - RELIABLE_TRACE_TOPICS
    monkeypatch.setattr("salus_navigation_dispatch.raw_dispatcher", lambda name: Mock())
    receiver = NativeReceiver(Mock())
    qos = QoSProfile(depth=10)
    with pytest.raises(ValueError):
        receiver.subscribe("/scan", "/scan", "sensor_msgs/msg/LaserScan", qos, Mock())
    qos.reliability = ReliabilityPolicy.BEST_EFFORT
    with pytest.raises(ValueError):
        receiver.subscribe("/cmd_vel_final", "/x", "salus_interfaces/msg/CmdVelFinal", qos, Mock())
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    with pytest.raises(ValueError):
        receiver.subscribe("/scan", "/scan", "sensor_msgs/msg/LaserScan", qos, Mock())
    assert receiver.pending.empty()


@pytest.mark.parametrize("context", [[*HYBRID, "-r", "/scan:=/private_scan",
                                      "-p", "active_queries:=true"]], indirect=True)
def test_late_discovery_preserves_remaps_and_does_not_duplicate(context, monkeypatch):
    reader, ready = Mock(), Event()
    reader.next.side_effect = lambda: Event().wait(.01)
    reader.listen.side_effect = lambda *args: ready.set()
    monkeypatch.setattr("salus_navigation_dispatch.raw_dispatcher", lambda name: reader)
    node = Recorder()
    try:
        assert node.planner_maps is not None
        graph = [("/tf_static", ["tf2_msgs/msg/TFMessage"])]
        monkeypatch.setattr(node, "get_topic_names_and_types", lambda: graph)
        node.discover()
        assert node.subscriptions_by_topic["/tf_static"].raw
        graph.append(("/scan", ["sensor_msgs/msg/LaserScan"]))
        node.discover()
        node.discover()
        assert ready.wait(2)
    finally:
        node.close()
        node.destroy_node()
    reader.listen.assert_called_once()
    assert reader.listen.call_args.args[:4] == ("/private_scan", "sensor_msgs/msg/LaserScan", 10, False)
    assert node.receiver.registered == {"/scan"}


@pytest.mark.parametrize("context", [[*HYBRID, "-p", "active_queries:=true"]], indirect=True)
def test_opaque_input_cannot_overtake_planning_snapshot(context, monkeypatch):
    from concurrent.futures import Future
    from threading import Thread

    from nav2_msgs.srv import GetCostmap
    from rclpy.serialization import serialize_message
    from salus_incident.recorder import SNAPSHOT
    from salus_interfaces.msg import PlannerTrace

    node = Recorder()
    future = Future()
    node.planner_maps = Mock()
    node.planner_maps.call_async.return_value = future
    received = []
    monkeypatch.setattr(node, "enqueue", lambda *args: received.append(args[:2]))
    started = Event()

    def raw_input():
        started.set()
        node.receive("/scan", "sensor_msgs/msg/LaserScan", None, b"opaque")

    worker = Thread(target=raw_input)

    def pack(snapshot):
        # A second thread tries to enqueue after the snapshot stamp is assigned.
        worker.start()
        assert started.wait(2)
        return serialize_message(snapshot)

    monkeypatch.setattr("salus_incident.recorder.serialize_message", pack)
    try:
        node.capture_planning_map(PlannerTrace(phase=PlannerTrace.REQUESTED))
        future.set_result(GetCostmap.Response())
        worker.join(timeout=2)
        assert [item[1] for item in received] == [SNAPSHOT, "/scan"]
        assert received[0][0] <= received[1][0]
    finally:
        node.close()
        node.destroy_node()
