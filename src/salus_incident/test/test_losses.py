import json
from concurrent.futures import Future
from queue import Queue
from threading import Lock
from unittest.mock import Mock

from salus_interfaces.msg import PlannerTrace

from salus_incident.archive import Archive
from salus_incident.losses import Losses
from salus_incident.policy import NS
from salus_incident.recorder import Recorder, SNAPSHOT


def bare_recorder():
    node = Recorder.__new__(Recorder)
    node.byte_lock = Lock()
    node.losses = Losses()
    node.queue = Queue(1)
    node.trigger_queue = Queue(1)
    node.queued_bytes = 0
    node.mission = ""
    node.mission_context = {}
    node.planner_requests = {}
    node.planner_maps = Mock()
    return node


def test_planner_failures_are_attributed_once_to_the_correct_phase():
    node = bare_recorder()
    client = node.planner_maps
    client.service_is_ready.return_value = False
    node.capture_planning_map(PlannerTrace(phase=PlannerTrace.REQUESTED))
    client.service_is_ready.return_value = True
    requests = [Future() for _ in range(3)]
    client.call_async.side_effect = [*requests, RuntimeError("request")]
    for phase in (PlannerTrace.REQUESTED, PlannerTrace.FINISHED, PlannerTrace.ADOPTED):
        node.capture_planning_map(PlannerTrace(phase=phase))
    node.capture_planning_map(PlannerTrace(phase=PlannerTrace.FINISHED))
    requests[0].set_exception(RuntimeError("response"))
    node.planner_requests[requests[1]] = (-10, "finished")
    node.expire_planning_maps()
    requests[1].set_result(None)  # Callback after removal cannot count twice.
    node.capture_planning_map(PlannerTrace(phase=PlannerTrace.ADOPTED))
    node.expire_planning_maps(shutdown=True)
    assert not node.planner_requests
    totals, reasons = node.losses.drain()
    assert totals == {SNAPSHOT: 6}
    assert reasons[SNAPSHOT] == {
        "service_unavailable:requested": 1, "inflight_limit:finished": 1,
        "response_error:requested": 1, "timeout:finished": 1,
        "request_error:adopted": 1, "shutdown:adopted": 1,
    }


def test_queue_limits_and_ordered_map_invalidation():
    node = bare_recorder()
    topic = "/global_costmap/costmap"
    node.enqueue(NS, topic, "", b"x", topic, None)
    node.enqueue(NS, topic + "_updates", "", b"x", topic, "TRIGGER")
    node.queued_bytes = 32 << 20
    node.enqueue(NS, "/scan", "", b"x", "/scan", "TRIGGER")
    assert node.queue.get_nowait()[-1][topic] == 0
    assert node.losses.epochs[topic] == 1
    totals, reasons = node.losses.drain()
    assert sum(totals.values()) == 3
    assert reasons == {
        topic + "_updates": {"queue_items": 1}, "/scan": {"queue_bytes": 1},
        "incident_trigger": {"trigger_queue_full": 1},
    }
    assert node.losses.drain() == ({}, {})


def test_mixed_archive_preserves_legacy_totals_and_aggregates_causes(tmp_path):
    a = Archive(tmp_path, lambda _: None, pre=30, post=30, free_bytes=0)
    a.trigger(31 * NS, "TEST", "")
    dest, _ = a.pending
    for i in range(3):
        folder = a.ring / str(i)
        folder.mkdir()
        info = dict(start_ns=(1+20*i)*NS, end_ns=(21+20*i)*NS, topics={}, drops={"/scan": 2})
        if i:
            info.update(drop_reasons={"/scan": {"queue_bytes": 2}},
                        map_issues={"/map_updates": {"missing_base": 1}})
        a.add(folder, info)
    a.advance(61 * NS)
    m = json.loads((dest / "manifest.json").read_text())
    assert m["status"] == "partial"
    assert m["drops"] == {"/scan": 6}
    assert m["drop_reasons"] == {"/scan": {"unspecified": 2, "queue_bytes": 4}}
    assert m["map_issues"] == {"/map_updates": {"missing_base": 2}}


def test_unusable_patch_alone_marks_partial_without_claiming_a_dropped_message(tmp_path):
    archive = Archive(tmp_path, lambda _: None, pre=1, post=1, free_bytes=0)
    archive.trigger(2 * NS, "TEST", "")
    dest, _ = archive.pending
    folder = archive.ring / "1"
    folder.mkdir()
    archive.add(folder, dict(start_ns=NS, end_ns=3*NS, topics={}, drops={},
                             map_issues={"/global_costmap/costmap_updates": {"invalid_bounds": 1}}))
    archive.advance(3 * NS)
    info = json.loads((dest / "manifest.json").read_text())
    assert info["status"] == "partial"
    assert info["drops"] == {}
    assert info["map_issues"]["/global_costmap/costmap_updates"]["invalid_bounds"] == 1
