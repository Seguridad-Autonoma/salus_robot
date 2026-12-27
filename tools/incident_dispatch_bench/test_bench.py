"""Fault checks run on disposable copies of a successful synthetic trial."""

import json
import os
from pathlib import Path
import shutil
import sqlite3

import pytest

from hybrid import require_isolation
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


def test_native_failure_surfaces_and_joins(monkeypatch, tmp_path):
    import _salus_nav_dispatch
    import rclpy
    from hybrid import HybridRecorder

    require_isolation()

    class FailingReader:
        def __init__(self, runtime, name):
            pass

        def next(self):
            raise RuntimeError("synthetic reader failure")

    monkeypatch.setattr(_salus_nav_dispatch, "Dispatcher", FailingReader)
    rclpy.init(args=["--ros-args", "-p", f"root:={tmp_path}"])
    node = HybridRecorder()
    try:
        assert node.done.wait(2)
        with pytest.raises(RuntimeError, match="Native reception failed") as failure:
            node.close_receiver()
        assert str(failure.value.__cause__) == "synthetic reader failure"
        assert not node.receiver.is_alive()
    finally:
        node.stopping.set()
        node.worker.join(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
    assert not node.worker.is_alive()
