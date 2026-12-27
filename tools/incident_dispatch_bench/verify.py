"""Offline checks of input, SQLite rows, segment rotations and archived incident."""

from collections import Counter, defaultdict, deque
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import sys
import tempfile

from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message, serialize_message
from salus_incident.recorder import BASELINES, FULL_COSTMAPS, PATCHES
from salus_incident.replay import assemble, records

from isolation import require_isolation
from traffic import schedule


def digest(raw):
    return sha256(raw).hexdigest()


def sql_rows(segment):
    db, = segment.glob("*.db3")
    with closing(sqlite3.connect(f"{db.as_uri()}?mode=ro", uri=True)) as conn:
        assert conn.execute("PRAGMA integrity_check").fetchall() == [("ok",)]
        rows = conn.execute(
            "SELECT timestamp,name,type,data FROM messages JOIN topics "
            "ON topic_id=topics.id ORDER BY messages.id"
        ).fetchall()
        assert conn.execute("SELECT count(*) FROM messages").fetchone()[0] == len(rows)
    return rows


def validate(root):
    require_isolation()
    reference = defaultdict(deque)
    timing = json.loads((root / "timing.json").read_text())
    for _, topic, msg in schedule(timing["input_s"]):
        reference[topic].append(msg)
    ingress = [json.loads(line) for line in (root / "queue.jsonl").read_text().splitlines()]
    expected_counts = Counter({topic: len(messages) for topic, messages in reference.items()})
    received_counts = Counter(row[1] for row in ingress)
    assert len(ingress) == timing["received"], "Incomplete queue trace"
    assert sum(expected_counts.values()) == timing["sent"], "Unexpected publication schedule"
    assert received_counts == expected_counts, (
        f"Before SQLite: missing={dict(expected_counts - received_counts)}, "
        f"extra={dict(received_counts - expected_counts)}"
    )
    assert all(a[0] <= b[0] for a, b in zip(ingress, ingress[1:]))
    marker, = root.glob("incidents/*/manifest.json")
    info = json.loads(marker.read_text())
    assert info["context"]["hybrid_dispatch"] == (timing["mode"] == "hybrid")
    assert info["status"] == "available" and info["mission_id"] == "bench", info
    assert all(not info[k] for k in ("missing_topics", "drops", "gaps_ns", "map_issues"))
    assert [e["reason"] for e in info["triggers"]] == ["PREDICTED_COLLISION", "NO_VALID_PATH"]
    assert not list((root / "active").iterdir())
    # Rotation can evict the first bag from the ring. Archive links must not count twice.
    segments = {p.parent.name: p for p in root.glob("ring/*/segment.json")}
    segments.update({p.parent.name: p for p in marker.parent.glob("*/segment.json")})
    assert len(segments) >= 4, segments
    grids, baselines, coverage = {}, {}, {}
    patch_count = Counter()
    original, replay, seeds = [], [], 0
    for path in sorted(segments.values()):
        meta = json.loads(path.read_text())
        assert not meta["drops"] and not meta["map_issues"]
        rows = sql_rows(path.parent)
        assert Counter(r[1] for r in rows) == {k: v["count"] for k, v in meta["topics"].items()}
        if path.parent.parent == marker.parent:
            for stamp, topic, kind, raw in rows:
                stats = coverage.setdefault(topic, dict(first_ns=stamp, count=0))
                stats["count"] += 1
                stats["last_ns"] = stamp
                if stamp <= info["end_ns"]:
                    name = "/incident_replay" + topic if topic.startswith("/cmd_vel") else topic
                    replay.append((stamp, name, kind, digest(raw)))
        if original:
            # Every rotation prepends two rebuilt grids plus three retained baselines.
            required = set(FULL_COSTMAPS) | BASELINES
            prefix = rows[:len(required)]
            assert {row[1] for row in prefix} == required
            for stamp, topic, _, raw in prefix:
                assert stamp == meta["start_ns"]
                if topic in grids:
                    assert deserialize_message(raw, OccupancyGrid) == grids[topic]
                    provenance, = meta["map_bases"][topic]
                    assert provenance["applied_patches"] == patch_count[topic] > 0
                    assert provenance["derived"] and provenance["written_ns"] == stamp
                else:
                    assert raw == baselines[topic]
            seeds += len(prefix)
            rows = rows[len(prefix):]
        for stamp, topic, kind, raw in rows:
            original.append([stamp, topic, kind, digest(raw)])
            expected = reference[topic].popleft()
            cls = type(expected)
            actual = deserialize_message(raw, cls)
            # Compare fields after ROS conversion, including float32 rounding.
            assert actual == deserialize_message(serialize_message(expected), cls), topic
            if topic in BASELINES:
                baselines[topic] = raw
            elif topic in FULL_COSTMAPS:
                grids[topic] = actual
            elif topic in PATCHES:
                name = PATCHES[topic]
                grid = grids[name]
                for i, value in enumerate(actual.data):
                    row, col = divmod(i, actual.width)
                    grid.data[(actual.y + row) * grid.info.width + actual.x + col] = value
                grid.header.stamp = actual.header.stamp
                patch_count[name] += 1
    assert coverage == info["coverage"]
    assert not any(reference.values())
    assert original == ingress, "SQLite order, receipt stamp, topic, type or payload mismatch"
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        target = Path(tmp) / "assembled"
        assemble(marker.parent, target)
        restored = [(t, name, kind, digest(raw)) for t, name, kind, raw in records(target)]
        assert restored == replay and replay, "Offline replay mismatch"
    return dict(**timing, segments=len(segments), seeds=seeds, patches=dict(patch_count),
                replay_rows=len(replay), status=info["status"], originals=len(original))


if __name__ == "__main__":
    directory = Path(sys.argv[1]).resolve()
    result = validate(directory)
    (directory / "verified.json").write_text(json.dumps(result, indent=2))
    print("PASS", json.dumps(result), flush=True)
