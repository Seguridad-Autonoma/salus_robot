from datetime import datetime
from unittest.mock import Mock

import pytest

from salus_web import operational_history as module
from salus_web.operational_history import OperationalHistory
from salus_web.protocol import is_controlled_operation, parse_request, validate_request


def test_patrol_durations_and_observed_stop_are_independent(tmp_path, monkeypatch):
    tick = 100.0
    monkeypatch.setattr(module, "monotonic", lambda: tick)
    logger = Mock()
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", logger)
    source = "patrol_mission_coordinator"
    try:
        history.nav_event("nav", "MANUAL_MODE_CHANGED", 0, {"enabled": True})
        history.nav_event(source, "PATROL_MISSION_STARTED", 0,
                          {"mission_id": "m1", "phase": "DEPART_HOME"})
        tick = 110.0
        history.nav_event(source, "PATROL_LOOP_JOINED", 0, {"mission_id": "m1", "phase": "PATROL"})
        tick = 130.0
        history.observe("moving", True, "controller", {False: ("VEHICLE_STOP_OBSERVED", "stop", 0)})
        history.observe("moving", False, "controller", {False: ("VEHICLE_STOP_OBSERVED", "stop", 0)})
        history.nav_event(source, "PATROL_ROUTE_PAUSED", 1, {
            "mission_id": "m1", "route_status": "ABORTED", "reason_code": "NO_VALID_PATH",
            "private_detail": "discard this",
        })
        tick = 160.0
        history.nav_event(source, "PATROL_MISSION_CANCELLED", 1, {"mission_id": "m1"})
        history.observe("lidar", True, "lidar", {True: ("CAPABILITY_FAILED", "fault", 2)}, initial=True)
    finally:
        history.close()
    patrol, = history.query("history_list", {"view": "patrols"})["items"]
    assert patrol["duration_s"] == 60
    assert patrol["circuit_s"] == 20
    assert patrol["status"] == "cancelled"
    detail = history.query("history_patrol", {"patrol_id": patrol["id"]})
    assert [event["code"] for event in detail["items"]] == [
        "PATROL_MISSION_STARTED", "PATROL_LOOP_JOINED", "VEHICLE_STOP_OBSERVED",
        "PATROL_ROUTE_PAUSED", "PATROL_MISSION_CANCELLED"
    ]
    assert detail["items"][2]["details"] == {}
    assert detail["items"][3]["details"] == {"route_status": "ABORTED", "reason_code": "NO_VALID_PATH"}
    incident, = history.query("history_list", {"category": "fault"})["items"]
    assert incident["patrol_id"] is None
    assert datetime.fromisoformat(incident["timestamp"]).utcoffset().total_seconds() == 0
    logger.assert_not_called()


def test_restart_keeps_checkpointed_time_and_marks_gap(tmp_path, monkeypatch):
    tick = 0.0
    monkeypatch.setattr(module, "monotonic", lambda: tick)
    path = tmp_path / "history.sqlite"
    history = OperationalHistory(path, "rover", Mock())
    history.nav_event("patrol_mission_coordinator", "PATROL_MISSION_STARTED", 0, {"mission_id": "m1"})
    tick = 5.0
    history.checkpoint()
    history.close()

    recovered = OperationalHistory(path, "rover", Mock())
    recovered.close()
    summary, = recovered.query("history_list", {"view": "patrols"})["items"]
    assert summary["status"] == "interrupted"
    assert summary["ended_at"] is None
    assert summary["duration_s"] == 5
    assert summary["incomplete"]
    assert recovered.query("history_list", {"view": "activity", "start": "2099-01-01T00:00:00Z"})["items"] == []


def test_read_pages_have_stable_cursors_and_history_needs_no_lease(tmp_path):
    history = OperationalHistory(tmp_path / "history.sqlite", "test", Mock())
    try:
        history.nav_event("patrol_mission_coordinator", "PATROL_MISSION_STARTED", 0, {"mission_id": "m1"})
        for _ in range(105):
            history.record("controller", "BRAKE_REQUESTED", "stop")
    finally:
        history.close()
    activity = history.query("history_list", {"category": "stop"})
    second = history.query("history_list", {"category": "stop", "before": activity["next"]})
    assert len(activity["items"]) == len(second["items"]) == 50
    assert activity["items"][-1]["sequence"] > second["items"][0]["sequence"]
    patrol_id = activity["items"][0]["patrol_id"]
    first = history.query("history_patrol", {"patrol_id": patrol_id})
    second = history.query("history_patrol", {
        "patrol_id": patrol_id, "through": first["through"], "after": first["next"],
    })
    assert len(first["items"]) == 100
    assert len(second["items"]) == 6
    assert second["next"] is None
    with pytest.raises(ValueError):
        history.query("history_list", {"before": 2**80})
    for op in ("history_list", "history_patrol"):
        assert not is_controlled_operation(validate_request(parse_request({"op": op})))


def test_database_failure_leaves_robot_callbacks_usable(tmp_path):
    path = tmp_path / "directory-instead-of-database"
    path.mkdir()
    logger = Mock()
    history = OperationalHistory(path, "rover", logger)
    history.record("controller", "BRAKE_REQUESTED", "stop")
    history.close()
    logger.assert_called_once()
    with pytest.raises(OSError, match="Historial no disponible"):
        history.query("history_list", {})


def test_standalone_loop_route_has_a_patrol_record(tmp_path, monkeypatch):
    tick = 0.0
    monkeypatch.setattr(module, "monotonic", lambda: tick)
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        history.nav_event("route_executor", "ROUTE_PREPARATION_COMPLETED", 0, {})
        history.nav_event("route_executor", "ROUTE_LOOP_STARTED", 0,
                          {"mission_id": "loop", "phase": "PATROL"})
        tick = 18.0
        history.nav_event("route_executor", "ROUTE_LOOP_PAUSED", 1,
                          {"mission_id": "loop", "reason_code": "MANUAL_TAKEOVER"})
        tick = 20.0
        history.nav_event("route_executor", "ROUTE_LOOP_CANCELLED", 1,
                          {"mission_id": "loop"})
    finally:
        history.close()
    patrol, = history.query("history_list", {"view": "patrols"})["items"]
    detail = history.query("history_patrol", {"patrol_id": patrol["id"]})
    assert patrol["status"] == "cancelled"
    assert patrol["duration_s"] == 20
    assert patrol["circuit_s"] == 18
    assert [event["code"] for event in detail["items"]] == [
        "ROUTE_LOOP_STARTED", "ROUTE_LOOP_PAUSED", "ROUTE_LOOP_CANCELLED",
    ]


def test_path_wait_records_reason_once_and_requires_healthy_path_to_recover(tmp_path):
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        history.nav_event("nav_observer", "PATH_STOP_AND_WAIT", 2, {"reason": "tf_unavailable"})
        for stamp in (1, 2, 3):
            history.observe_path_health(blocked=True, healthy=False, reason="tf_unavailable:LookupException",
                                        ros_stamp_ns=stamp)
        history.observe_path_health(blocked=False, healthy=False, reason="progress_stalled", ros_stamp_ns=4)
        history.observe_path_health(blocked=True, healthy=False, reason="costmap_stale", ros_stamp_ns=5)
        history.observe_path_health(blocked=False, healthy=True, reason="path_healthy", ros_stamp_ns=6)
        history.observe_path_health(blocked=False, healthy=True, reason="path_healthy", ros_stamp_ns=7)
    finally:
        history.close()
    items = list(reversed(history.query("history_list", {"category": "stop"})["items"]))
    assert [e["code"] for e in items] == ["PATH_STOP_AND_WAIT", "PATH_STOP_AND_WAIT", "PATH_HEALTH_RECOVERED"]
    assert [e["details"]["reason_code"] for e in items] == [
        "tf_unavailable:LookupException", "costmap_stale", "costmap_stale",
    ]


def test_controller_flag_with_brake_is_reported_together_without_estop_claim(tmp_path):
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        for brake, stop in [(0, False), (100, True), (100, True), (0, False), (0, True), (0, False)]:
            history.observe_drive_stop(brake_pct=brake, stop_signal=stop)
    finally:
        history.close()
    items = list(reversed(history.query("history_list", {})["items"]))
    assert [e["code"] for e in items] == [
        "BRAKE_APPLIED", "BRAKE_RELEASED", "SAFETY_STOP_SIGNAL_ACTIVE", "SAFETY_STOP_SIGNAL_CHANGED",
    ]
    assert items[0]["details"] == {"brake_pct": "100", "stop_signal": "True"}
    assert items[2]["severity"] == 2


def test_checkpoint_history_links_parent_and_keeps_only_recent_gps(tmp_path, monkeypatch):
    tick = 10.0
    monkeypatch.setattr(module, "monotonic", lambda: tick)
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        history.nav_event("patrol_mission_coordinator", "PATROL_MISSION_STARTED", 0,
                          {"mission_id": "parent", "phase": "PATROL"})
        history.observe_gps(valid=True, lat=-31, lon=-64, stamp_ns=10_000_000_000)
        details = {"mission_id": "leg", "parent_patrol_id": "parent", "input_index": "0"}
        tick = 11.0
        history.nav_event("route_executor", "ROUTE_CHECKPOINT_REACHED", 0, {
            **details, "loop_iteration": "0", "ros_stamp_ns": 11_000_000_000,
        })
        tick = 13.0
        history.nav_event("route_executor", "ROUTE_CHECKPOINT_REACHED", 0, {
            **details, "loop_iteration": "1", "ros_stamp_ns": 13_000_000_000,
        })
        history.observe_gps(valid=False, lat=-31, lon=-64, stamp_ns=13_000_000_000)
        history.nav_event("route_executor", "ROUTE_CHECKPOINT_REACHED", 0, {
            **details, "mission_id": "unrelated", "parent_patrol_id": "", "loop_iteration": "0",
        })
    finally:
        history.close()
    activity = history.query("history_list", {})["items"]
    assert [event["code"] for event in activity] == ["PATROL_MISSION_STARTED"]
    patrol_id = activity[0]["patrol_id"]
    detail = history.query("history_patrol", {"patrol_id": patrol_id})
    first, second = detail["items"][1:]
    assert first["details"]["gps_lat"] == "-31"
    assert first["details"]["gps_lon"] == "-64"
    assert first["details"]["gps_age_s"] == "1.0"
    assert first["details"]["gps_received_at"]
    assert first["details"]["route_mission_id"] == "leg"
    assert second["details"]["loop_iteration"] == "1" and "gps_lat" not in second["details"]
    unrelated = history.query("history_list", {"category": "waypoint"})["items"][0]
    assert unrelated["patrol_id"] is None and "gps_lat" not in unrelated["details"]


def test_long_patrol_summarizes_repeated_visits_without_hiding_operational_events(tmp_path):
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        history.nav_event("route_executor", "ROUTE_LOOP_STARTED", 0,
                          {"mission_id": "loop", "phase": "PATROL"})
        for lap in range(125):
            history.nav_event("route_executor", "ROUTE_CHECKPOINT_REACHED", 0,
                              {"mission_id": "loop", "input_index": "4", "loop_iteration": str(lap)})
        history.record("controller", "BRAKE_APPLIED", "stop")
    finally:
        history.close()
    patrol_id = history.query("history_list", {"view": "patrols"})["items"][0]["id"]
    detail = history.query("history_patrol", {"patrol_id": patrol_id, "stream": "operations"})
    assert [e["code"] for e in detail["items"]] == ["ROUTE_LOOP_STARTED", "BRAKE_APPLIED"]
    point, = detail["waypoints"]
    assert point["visit_count"] == 125 and point["details"]["input_index"] == "4"
    fields = {"patrol_id": patrol_id, "stream": "visits", "through": detail["through"],
              "route_mission_id": "loop", "input_index": "4"}
    first = history.query("history_patrol", fields)
    more = history.query("history_patrol", {**fields, "after": first["next"]})
    assert len(first["items"]) == 100 and len(more["items"]) == 25
    export = history.query("history_patrol", {"patrol_id": patrol_id})
    assert len(export["items"]) == 100 and export["next"]


def test_skipped_waypoint_is_linked_to_patrol_without_visit_credit(tmp_path):
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        history.nav_event("route_executor", "ROUTE_LOOP_STARTED", 0, {"mission_id": "route"})
        history.nav_event("route_executor", "ROUTE_CHECKPOINT_SKIPPED", 1, {
            "mission_id": "route", "input_index": 36, "next_input_index": 37,
            "loop_iteration": 1, "reason_code": "WAYPOINT_OCCUPIED",
        })
    finally:
        history.close()
    patrol, = history.query("history_list", {"view": "patrols"})["items"]
    detail = history.query("history_patrol", {"patrol_id": patrol["id"]})
    skipped, = [item for item in detail["items"] if item["code"] == "ROUTE_CHECKPOINT_SKIPPED"]
    assert skipped["category"] == "navigation"
    assert str(skipped["details"]["input_index"]) == "36"
    assert str(skipped["details"]["next_input_index"]) == "37"
    assert all(item["code"] != "ROUTE_CHECKPOINT_REACHED" for item in detail["items"])


def test_route_recovery_records_attempt_and_reason_in_parent_patrol(tmp_path):
    history = OperationalHistory(tmp_path / "history.sqlite", "rover", Mock())
    try:
        history.nav_event("patrol_mission_coordinator", "PATROL_MISSION_STARTED", 0,
                          {"mission_id": "patrol"})
        recovery = {"mission_id": "route", "parent_patrol_id": "patrol", "attempt": 1}
        history.nav_event("route_executor", "ROUTE_BLOCKED_WAITING_DATA", 1,
                          {**recovery, "reason": "COSTMAP_STALE"})
        history.nav_event("route_executor", "ROUTE_BLOCKED_RETRYING", 1,
                          {**recovery, "reason": "candidate_invalid:clearance_degraded"})
        history.nav_event("route_executor", "ROUTE_BLOCKED_CLEARED", 0, recovery)
    finally:
        history.close()
    patrol, = history.query("history_list", {"view": "patrols"})["items"]
    _, waiting, retry, cleared = history.query("history_patrol", {"patrol_id": patrol["id"]})["items"]
    assert waiting["details"]["reason_code"] == "COSTMAP_STALE"
    assert retry["details"] == {
        "attempt": "1", "reason_code": "candidate_invalid:clearance_degraded", "route_mission_id": "route",
    }
    assert cleared["details"] == {"attempt": "1", "route_mission_id": "route"}


def test_float_events_survive_restart_with_patrol_and_without_private_fields(tmp_path):
    path = tmp_path / "history.sqlite"
    history = OperationalHistory(path, "rover", Mock())
    try:
        history.nav_event("route_executor", "ROUTE_LOOP_STARTED", 0, {"mission_id": "r"})
        for index, event in enumerate(("START", "ELIGIBLE", "POSITION", "PAUSE", "END", "TRACKING", "bogus")):
            history.observe_float({
                "float_event": event, "episode_ns": "100", "reason": "dead_reckoning_limit",
                "float_positions": str(index), "gps_lat": "private", "source_id": "private",
                "route_ready": "False", "pause_latched": "True",
            }, index + 100)
    finally:
        history.close()
    history = OperationalHistory(path, "rover", Mock())
    try:
        patrol, = history.query("history_list", {"view": "patrols"})["items"]
        rows = history.query("history_patrol", {"patrol_id": patrol["id"]})["items"]
        events = [r for r in rows if r["component"] == "gnss_guard"]
        assert [r["code"] for r in events] == [
            "GNSS_FLOAT_" + e for e in ("START", "ELIGIBLE", "POSITION", "PAUSE", "END", "TRACKING")]
        assert events[3]["severity"] == 1
        assert events[3]["details"]["reason_code"] == "dead_reckoning_limit"
        assert events[3]["details"]["episode_ns"] == "100"
        assert events[3]["details"]["float_positions"] == "3"
        assert "private" not in str(events)
    finally:
        history.close()
