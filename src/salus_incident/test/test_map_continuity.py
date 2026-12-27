"""SQLite boundary tests without a live ROS graph."""
import json

import pytest
import rclpy
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message, serialize_message

from salus_incident.policy import NS
from salus_incident.recorder import Recorder
from salus_incident.replay import records


@pytest.fixture
def recorder(tmp_path, request):
    rclpy.init(args=["--ros-args", "-p", f"root:={tmp_path}", "-p", "minimum_free_bytes:=1",
                      *getattr(request, "param", [])])
    node = Recorder()
    try:
        yield node
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


def full(sec, origin=0.0):
    grid = OccupancyGrid()
    grid.info.width, grid.info.height = 3, 2
    grid.info.origin.position.x = origin
    grid.info.resolution = .25
    grid.header.frame_id = "map"
    grid.header.stamp.sec = sec
    grid.data = [0] * 6
    return grid


def patch(sec, x=1):
    update = OccupancyGridUpdate()
    update.header.frame_id = "map"
    update.header.stamp.sec = sec
    update.width, update.height = 2, 2
    update.x = x
    update.data = [100, -1, 50, 10]
    return update


def send(node, topic, stamp, msg):
    node.now_ns = lambda: int(stamp * NS)
    if isinstance(msg, OccupancyGridUpdate):
        topic += "_updates"
        kind = "map_msgs/msg/OccupancyGridUpdate"
    else:
        kind = "nav_msgs/msg/OccupancyGrid"
    node.receive(topic, kind, type(msg), serialize_message(msg))


def finish(node):
    node.stopping.set()
    node.worker.join(timeout=5)
    assert not node.worker.is_alive()
    return sorted((node.root / "ring").glob("*/segment.json"))


@pytest.mark.parametrize("topic", ["/global_costmap/costmap", "/local_costmap/costmap"])
def test_rotation_preserves_last_patch_and_original_stamps(recorder, topic):
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 129, patch(129))
    send(recorder, topic, 131, patch(131, 0))
    send(recorder, topic, 162, patch(162))
    first, second, third = finish(recorder)
    for path, stamp, data in [
        (second, 129, [0, 100, -1, 0, 50, 10]),
        (third, 131, [100, -1, -1, 50, 10, 10]),
    ]:
        rows = list(records(path.parent))
        assert [row[1] for row in rows] == [topic, topic + "_updates"]
        grid = deserialize_message(rows[0][-1], OccupancyGrid)
        assert list(grid.data) == data
        assert grid.header.stamp.sec == stamp
        assert grid.header.frame_id == "map"
        assert json.loads(path.read_text())["map_bases"][topic][0]["derived"]


def test_new_full_grid_at_boundary_wins_over_seed(recorder):
    topic = "/global_costmap/costmap"
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 130, full(130, 10.0))
    _, second = finish(recorder)
    row, = records(second.parent)
    assert deserialize_message(row[-1], OccupancyGrid).info.origin.position.x == 10.0


def test_deferred_rolling_grid_is_written_before_its_patch(recorder):
    topic = "/global_costmap/costmap"
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 100.5, full(100, 1.0))
    send(recorder, topic, 101, full(101, 2.0))
    send(recorder, topic, 102, patch(102))
    send(recorder, topic, 130, patch(130))
    first, second = finish(recorder)
    rows = list(records(first.parent))
    assert [r[1] for r in rows] == [topic, topic, topic + "_updates"]
    assert deserialize_message(rows[1][-1], OccupancyGrid).info.origin.position.x == 2.0
    seed = deserialize_message(next(records(second.parent))[-1], OccupancyGrid)
    assert seed.info.origin.position.x == 2.0
    assert list(seed.data) == [0, 100, -1, 0, 50, 10]


@pytest.mark.parametrize("reason", ["older_patch", "invalid_bounds", "frame_mismatch"])
def test_invalid_patch_is_retained_but_cannot_seed_the_next_segment(recorder, reason):
    topic = "/global_costmap/costmap"
    send(recorder, topic, 100, full(100))
    msg = patch(101)
    if reason == "older_patch":
        msg.header.stamp.sec = 99
    elif reason == "invalid_bounds":
        msg.x = 2
    else:
        msg.header.frame_id = "odom"
    send(recorder, topic, 101, msg)
    send(recorder, topic, 130, patch(130))
    send(recorder, topic, 131, full(131))
    send(recorder, topic, 160, patch(160))
    first, second, third = finish(recorder)
    assert deserialize_message(list(records(first.parent))[-1][-1], OccupancyGridUpdate) == msg
    for path, issue in [(first, reason), (second, "missing_base")]:
        assert json.loads(path.read_text())["map_issues"] == {topic + "_updates": {issue: 1}}
    assert next(records(second.parent))[1] == topic + "_updates"
    assert json.loads(third.read_text())["map_issues"] == {}
    assert next(records(third.parent))[1] == topic


@pytest.mark.parametrize("recorder", [[], ["-p", "hybrid_dispatch:=false"]], indirect=True)
def test_clock_reset_forgets_prior_map(recorder):
    topic = "/local_costmap/costmap"
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 50, patch(50))
    segment, = finish(recorder)
    assert next(records(segment.parent))[1] == topic + "_updates"
    assert json.loads(segment.read_text())["map_issues"][topic + "_updates"] == {"missing_base": 1}


@pytest.mark.parametrize("recorder", [[], ["-p", "hybrid_dispatch:=false"]], indirect=True)
def test_queue_loss_invalidates_only_the_affected_base(recorder):
    local, glob = "/local_costmap/costmap", "/global_costmap/costmap"
    send(recorder, local, 100, full(100))
    send(recorder, glob, 101, full(101))
    with recorder.byte_lock:
        recorder.losses.add(glob + "_updates", "queue_items")
    send(recorder, glob, 131, patch(131))
    first, second = finish(recorder)
    assert [r[1] for r in records(second.parent)] == [local, glob + "_updates"]
    info = json.loads(first.read_text())
    assert info["drops"] == {glob + "_updates": 1}
    assert info["drop_reasons"] == {glob + "_updates": {"queue_items": 1}}
    assert json.loads(second.read_text())["map_issues"] == {glob + "_updates": {"missing_base": 1}}


def test_assembled_incident_keeps_patch_across_rotation(recorder, tmp_path):
    from salus_incident.replay import assemble

    topic = "/global_costmap/costmap"
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 129, patch(129))
    send(recorder, topic, 130, patch(130, 0))
    finish(recorder)
    ring = tmp_path / "ring"
    (ring / "manifest.json").write_text(json.dumps({"status": "partial", "end_ns": 131 * NS}))
    assemble(ring, tmp_path / "assembled")
    rows = list(records(tmp_path / "assembled"))
    assert [r[1] for r in rows] == [topic, topic + "_updates"] * 2
    assert list(deserialize_message(rows[2][-1], OccupancyGrid).data) == [0, 100, -1, 0, 50, 10]


@pytest.mark.parametrize("recorder", [["-p", "hybrid_dispatch:=false"]], indirect=True)
def test_discovery_keeps_strict_qos_warnings_and_raw_subscriptions(recorder, monkeypatch):
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
    from salus_incident.recorder import DURABLE_TOPICS, RELIABLE_TRACE_TOPICS, TOPICS

    # Exercise the actual Humble subscription factory, including its defaults.
    from rclpy.qos_event import SubscriptionEventCallbacks

    callbacks = {}
    create = recorder.create_subscription

    def capture(cls, name, *args, **kwargs):
        callbacks[name] = kwargs.get("event_callbacks", SubscriptionEventCallbacks())
        return create(cls, name, *args, **kwargs)

    advertised = [(name, ["rcl_interfaces/msg/Log" if name == "/rosout"
                          else "nav_msgs/msg/OccupancyGrid"]) for name in TOPICS]
    monkeypatch.setattr(recorder, "create_subscription", capture)
    monkeypatch.setattr(recorder, "get_topic_names_and_types", lambda: advertised)
    recorder.discover()
    subscriptions = recorder.subscriptions_by_topic.copy()
    recorder.discover()
    assert subscriptions == recorder.subscriptions_by_topic
    assert subscriptions.keys() == TOPICS
    for name, sub in subscriptions.items():
        strict = name in DURABLE_TOPICS or name in RELIABLE_TRACE_TOPICS
        assert callbacks[name].use_default_callbacks == strict
        assert sub.raw
        assert (sub.qos_profile.reliability == ReliabilityPolicy.RELIABLE) == strict
        assert (sub.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL) == (name in DURABLE_TOPICS)
        if not strict:
            assert not sub.event_handlers


def test_passive_recorder_preserves_events_without_nav_clients(recorder, monkeypatch):
    from unittest.mock import Mock
    from salus_interfaces.msg import ControllerPathEvent, PlannerTrace

    assert recorder.capture_context()["active_queries"] is False
    assert not list(recorder.clients)
    enqueue = Mock()
    monkeypatch.setattr(recorder, "enqueue", enqueue)
    for topic, msg in [
        ("/planner_server/trace", PlannerTrace(phase=PlannerTrace.FINISHED, succeeded=True)),
        ("/controller_server/path_events", ControllerPathEvent(kind=ControllerPathEvent.PLAN_RECEIVED)),
        ("/controller_server/path_events", ControllerPathEvent(kind=ControllerPathEvent.COLLISION_PREDICTED)),
    ]:
        raw = serialize_message(msg)
        recorder.receive(topic, type(msg).__name__, type(msg), raw)
        assert enqueue.call_args.args[1:4] == (topic, type(msg).__name__, raw)
    assert enqueue.call_count == 3
    assert enqueue.call_args.args[-1] == "PREDICTED_COLLISION"
    assert not recorder.planner_requests
    assert not recorder.planner_goals


@pytest.mark.parametrize("recorder", [["-p", "active_queries:=true"]], indirect=True)
def test_explicit_queries_enable_diagnostic_clients(recorder):
    assert recorder.capture_context()["active_queries"] is True
    assert recorder.planner_maps is not None
    assert recorder.parameter_clients


def test_stalled_writer_drops_recording_but_independent_reader_receives_commands(tmp_path, monkeypatch):
    import time
    from rclpy.qos import ReliabilityPolicy
    from salus_interfaces.msg import CmdVelFinal

    # Isolate the test from any operational topic even outside the CI container.
    topic = "/incident_test/synthetic_command"
    rclpy.init(args=["--ros-args", "-p", f"root:={tmp_path}"])
    monkeypatch.setattr(Recorder, "run_guarded", lambda self: self.stopping.wait())
    monkeypatch.setattr("salus_incident.recorder.TOPICS", {topic})
    recorder = Recorder()
    peer = rclpy.create_node("incident_test_peer")
    try:
        received = []
        publisher = peer.create_publisher(CmdVelFinal, topic, 10)
        peer.create_subscription(CmdVelFinal, topic, received.append, 10)
        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() < 2 and time.monotonic() < deadline:
            recorder.discover()
            time.sleep(.01)
        assert publisher.get_subscription_count() == 2
        sub = recorder.subscriptions_by_topic[topic]
        assert sub.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
        for _ in range(recorder.queue.maxsize):
            recorder.enqueue(NS, topic, "", b"x", topic, None)
        publisher.publish(CmdVelFinal(source=CmdVelFinal.SOURCE_AUTO))
        deadline = time.monotonic() + 3
        overflow = False
        while time.monotonic() < deadline:
            rclpy.spin_once(recorder, timeout_sec=.02)
            rclpy.spin_once(peer, timeout_sec=.02)
            overflow |= bool(recorder.losses.drain()[0].get(topic))
            if overflow and received:
                break
        else:
            pytest.fail("missing overflow or independent delivery")
        assert [msg.source for msg in received] == [CmdVelFinal.SOURCE_AUTO]
    finally:
        recorder.close()
        recorder.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


def test_unstamped_nav2_patch_keeps_last_known_stamp_and_original_bytes(recorder):
    topic = "/global_costmap/costmap"
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 101, patch(101))
    send(recorder, topic, 102, patch(0, 0))
    send(recorder, topic, 132, patch(100))
    first, second = finish(recorder)
    assert not json.loads(first.read_text())["map_issues"]
    assert list(records(first.parent))[-1][-1] == serialize_message(patch(0, 0))
    seed = deserialize_message(next(records(second.parent))[-1], OccupancyGrid)
    assert seed.header.stamp.sec == 101
    assert list(seed.data) == [100, -1, -1, 50, 10, 10]
    assert json.loads(second.read_text())["map_issues"] == {topic + "_updates": {"older_patch": 1}}


def test_late_global_grid_reader_gets_retained_base_only(recorder, monkeypatch):
    import time
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from salus_incident.recorder import metadata

    topic = "/global_costmap/costmap"
    updates = topic + "_updates"
    monkeypatch.setattr("salus_incident.recorder.TOPICS", {topic, updates})
    publisher = rclpy.create_node("test_retained_grid", namespace="/incident_test")
    # Keep even transient samples off the operational topics.
    isolated = "/incident_test" + topic
    create = recorder.create_subscription
    monkeypatch.setattr(recorder, "create_subscription",
                        lambda cls, name, *a, **kw: create(cls, "/incident_test" + name, *a, **kw))
    monkeypatch.setattr(recorder, "get_topic_names_and_types", lambda: [
        (topic, ["nav_msgs/msg/OccupancyGrid"]), (updates, ["map_msgs/msg/OccupancyGridUpdate"])])
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    try:
        grids = publisher.create_publisher(OccupancyGrid, isolated, qos)
        patches = publisher.create_publisher(OccupancyGridUpdate, isolated + "_updates", qos)
        grids.publish(full(100))
        patches.publish(patch(0))
        recorder.discover()
        sub = recorder.subscriptions_by_topic[topic]
        assert sub.qos_profile.depth == 1
        assert "depth: 1\n" in metadata(topic, "nav_msgs/msg/OccupancyGrid").offered_qos_profiles
        assert recorder.subscriptions_by_topic[updates].qos_profile.durability == DurabilityPolicy.VOLATILE
        deadline = time.monotonic() + 4
        received = []
        monkeypatch.setattr(recorder, "enqueue", lambda *args: received.append(args[1:4]))
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(recorder, timeout_sec=.05)
        assert len(received) == 1
        assert received[0][:2] == (topic, "nav_msgs/msg/OccupancyGrid")
        # The DDS transport may align the CDR payload with trailing padding.
        assert deserialize_message(received[0][2], OccupancyGrid) == full(100)
    finally:
        publisher.destroy_node()


def wait_until(condition):
    import time
    deadline = time.monotonic() + 5
    while not condition():
        if time.monotonic() >= deadline:
            pytest.fail("recorder did not reach expected state")
        time.sleep(.01)


@pytest.mark.parametrize("recorder", [
    ["-p", "costmap_max_hz:=0.0"],
    ["-p", "costmap_max_hz:=0.0", "-p", "hybrid_dispatch:=false"],
], indirect=True)
@pytest.mark.parametrize("hold", [False, True])
def test_real_sqlite_reader_does_not_kill_writer(recorder, monkeypatch, hold):
    import sqlite3
    from contextlib import closing

    # Use the actual Humble SQLite plugin. Never do this to a live recording.
    reports = []
    monkeypatch.setattr(recorder, "report_write", reports.append)
    topic = "/local_costmap/costmap"
    send(recorder, topic, 100, full(100))
    send(recorder, topic, 101, full(101))
    wait_until(lambda: reports == [True, True])
    db, = (recorder.root / "active").glob("*/*.db3")
    assert not list((recorder.root / "ring").glob("*/*.db3"))
    recorder.trigger_queue.put((101 * NS, "TEST", "", {}))
    with closing(sqlite3.connect(f"file:{db}?mode=ro", uri=True)) as reader:
        cursor = reader.execute("SELECT timestamp FROM messages ORDER BY rowid")
        assert cursor.fetchone() == (100 * NS,)
        send(recorder, topic, 102, full(102))
        wait_until(lambda: False in reports)
        if hold:
            send(recorder, topic, 103, full(103))
            wait_until(lambda: reports[-1] is True)
        cursor.close()
    if not hold:
        wait_until(lambda: reports[-1] is True)
    assert recorder.worker.is_alive() and not recorder.stopping.is_set()
    send(recorder, topic, 104, full(104))
    segments = finish(recorder)
    assert len(segments) == 1 + int(hold)
    rows = [t // NS for path in segments for t, *_ in records(path.parent)]
    assert rows == ([100, 101, 103, 104] if hold else [100, 101, 102, 104])
    first = json.loads(segments[0].read_text())
    assert first["topics"][topic]["count"] == (2 if hold else 4)
    assert first["drop_reasons"] == ({topic: {"sqlite_busy": 1}} if hold else {})
    manifest, = (recorder.root / "incidents").glob("*/manifest.json")
    assert json.loads(manifest.read_text())["actual_end_ns"] == 104 * NS


def test_locked_topic_registration_rotates_before_next_message(recorder, monkeypatch):
    from contextlib import closing
    import sqlite3

    reports = []
    monkeypatch.setattr(recorder, "report_write", reports.append)
    local, other = "/local_costmap/costmap", "/global_costmap/costmap"
    send(recorder, local, 100, full(100))
    send(recorder, local, 103, full(103))
    wait_until(lambda: reports == [True, True])
    db, = (recorder.root / "active").glob("*/*.db3")
    with closing(sqlite3.connect(f"file:{db}?mode=ro", uri=True)) as reader:
        cursor = reader.execute("SELECT timestamp FROM messages ORDER BY rowid")
        assert cursor.fetchone() == (100 * NS,)
        send(recorder, other, 104, full(104))
        wait_until(lambda: False in reports)
        send(recorder, other, 105, full(105))
        wait_until(lambda: reports[-1] is True)
        cursor.close()
    first, second = finish(recorder)
    assert json.loads(first.read_text())["drops"] == {other: 1}
    assert [r[:2] for r in records(second.parent)] == [(105 * NS, other)]


def test_reporting_failure_does_not_break_recording(recorder, monkeypatch):
    from unittest.mock import Mock

    progress = Mock()
    progress.publish.side_effect = RuntimeError("publisher unavailable")
    monkeypatch.setattr(recorder, "progress", progress)
    send(recorder, "/local_costmap/costmap", 100, full(100))
    send(recorder, "/local_costmap/costmap", 103, full(103))
    segment, = finish(recorder)
    assert progress.publish.called
    assert [r[0] for r in records(segment.parent)] == [100 * NS, 103 * NS]
