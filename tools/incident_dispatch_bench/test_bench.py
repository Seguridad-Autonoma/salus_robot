"""Fault checks run on disposable copies of a successful synthetic trial."""

import json
import os
from pathlib import Path
import shutil
import sqlite3

import pytest

from isolation import require_isolation
from verify import validate


def test_isolation_guard(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "0")
    with pytest.raises(RuntimeError, match="isolated"):
        require_isolation()


@pytest.fixture
def copy_of_trial(tmp_path):
    if "INCIDENT_VERIFIED_TRIAL" not in os.environ:
        pytest.skip("Supply the directory of a verified trial")
    source = Path(os.environ["INCIDENT_VERIFIED_TRIAL"])
    return shutil.copytree(source, tmp_path / "copy")


def test_receipt_timestamp_corruption(copy_of_trial):
    path = copy_of_trial / "queue.jsonl"
    lines = path.read_text().splitlines()
    first = json.loads(lines[0])
    first[0] -= 1
    lines[0] = json.dumps(first)
    path.write_text("\n".join(lines))
    with pytest.raises(AssertionError, match="SQLite order"):
        validate(copy_of_trial)


def test_payload_corruption(copy_of_trial):
    db = sorted(copy_of_trial.glob("incidents/*/*/*.db3"))[0]
    with sqlite3.connect(db) as conn:
        ids = [row[0] for row in conn.execute(
            "SELECT messages.id FROM messages JOIN topics ON topics.id=topic_id "
            "WHERE name='/odometry/local' ORDER BY messages.id LIMIT 2")]
        conn.execute("UPDATE messages SET data=(SELECT data FROM messages WHERE id=?) WHERE id=?", ids)
    with pytest.raises(AssertionError, match="/odometry/local"):
        validate(copy_of_trial)


def test_missing_row(copy_of_trial):
    db = sorted(copy_of_trial.glob("ring/*/*.db3"))[-1]
    with sqlite3.connect(db) as conn:
        conn.execute("DELETE FROM messages WHERE id=1")
    with pytest.raises(AssertionError):
        validate(copy_of_trial)


@pytest.mark.parametrize("hybrid", [True, False])
def test_installed_recorder_terminates_during_incident(tmp_path, hybrid):
    """Check late DDS discovery, shutdown, persisted partial incident and restart."""
    import signal
    import subprocess
    import time

    from ament_index_python.packages import get_package_prefix
    from nav_msgs.msg import Odometry
    import rclpy
    from salus_interfaces.msg import ControllerPathEvent

    require_isolation()
    script = Path(get_package_prefix("salus_incident")) / "lib/salus_incident/incident_recorder"
    rclpy.init(args=[])
    peer = rclpy.create_node("late_peer", enable_rosout=False)
    args = [str(script), "--ros-args", "-p", f"root:={tmp_path}", "-p",
            "minimum_free_bytes:=1"]
    if not hybrid:
        args.extend(["-p", "hybrid_dispatch:=false"])

    def wait_for(predicate):
        end = time.monotonic() + 8
        while not predicate():
            assert time.monotonic() < end and child.poll() is None
            time.sleep(.02)

    child = None
    try:
        child = subprocess.Popen(args)
        wait_for(lambda: (tmp_path / "active").is_dir())
        odom = peer.create_publisher(Odometry, "/odometry/global", 10)
        event = peer.create_publisher(ControllerPathEvent, "/controller_server/path_events", 10)
        wait_for(lambda: odom.get_subscription_count() == event.get_subscription_count() == 1)
        odom.publish(Odometry(child_frame_id="test"))
        wait_for(lambda: any(tmp_path.glob("active/*/*.db3")))
        event.publish(ControllerPathEvent(kind=ControllerPathEvent.COLLISION_PREDICTED))
        wait_for(lambda: any(tmp_path.glob("incidents/*/manifest.json")))
        child.send_signal(signal.SIGTERM)
        assert child.wait(timeout=5) == 0
        manifest, = tmp_path.glob("incidents/*/manifest.json")
        info = json.loads(manifest.read_text())
        assert info["context"]["hybrid_dispatch"] is hybrid
        assert info["status"] == "partial" and info["issue"] == "recorder_stopped"
        assert info["coverage"]["/odometry/global"]["count"] == 1
        assert info["coverage"]["/controller_server/path_events"]["count"] == 1
        assert not list((tmp_path / "active").iterdir())
        wait_for_disconnect = time.monotonic() + 4
        while odom.get_subscription_count() and time.monotonic() < wait_for_disconnect:
            time.sleep(.02)
        assert not odom.get_subscription_count()
        child = subprocess.Popen(args)
        wait_for(lambda: odom.get_subscription_count() == 1)
        child.send_signal(signal.SIGINT)
        assert child.wait(timeout=5) == 0
        assert json.loads(manifest.read_text()) == info
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            child.wait(timeout=5)
        peer.destroy_node()
        rclpy.shutdown()


def test_stress_workload_increases_both_imu_rates_and_seals_the_incident():
    from collections import Counter
    from traffic import WINDOWS, schedule

    segment, pre, post = WINDOWS[600]
    events = schedule(600)
    counts = Counter(name for _, name, _ in events)
    assert len(counts) == 25 and len(events) == 373807
    assert counts["/salus/imu/data"] == 600 * 200
    assert counts["/imu/data"] == 600 * 100
    assert counts["/odometry/local"] == 600 * 50
    trigger, = [ms for ms, topic, _ in events if topic == "/controller_server/path_events"]
    assert 0 < trigger - 1000 * pre < segment * 1000
    assert trigger + post * 1000 < events[-1][0] < 600000


def test_loss_before_writer_is_attributed_even_with_equal_totals(copy_of_trial):
    path = copy_of_trial / "queue.jsonl"
    lines = path.read_text().splitlines()
    first = json.loads(lines[0])
    missing = first[1]
    first[1] = "/unexpected"
    lines[0] = json.dumps(first)
    path.write_text("\n".join(lines))
    with pytest.raises(AssertionError, match="Before SQLite") as failure:
        validate(copy_of_trial)
    assert missing in str(failure.value) and "/unexpected" in str(failure.value)
