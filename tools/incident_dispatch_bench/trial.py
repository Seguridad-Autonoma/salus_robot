"""Run one isolated recorder and capture the exact input to the SQLite queue."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from salus_incident.recorder import Recorder

from hybrid import HybridRecorder, PASSIVE, require_isolation
from traffic import SECONDS, schedule


def record(mode, root):
    require_isolation()
    base = {"python": Recorder, "hybrid": HybridRecorder}[mode]
    events = schedule()
    topics = {topic for _, topic, _ in events}
    sent = len(events)
    del events
    received = []

    class Observed(base):
        def enqueue(self, stamp, topic, kind, raw, baseline_key, reason):
            # Same instrumentation for both modes. No deserialization here.
            received.append((stamp, topic, kind, raw))
            if len(received) > sent + 100:
                raise RuntimeError("Unexpected traffic in isolated domain")
            super().enqueue(stamp, topic, kind, raw, baseline_key, reason)

    root.mkdir()
    # Start the load generator before lowering priority. All recorder threads,
    # including DDS, native reception and SQLite, inherit the production nice.
    child = subprocess.Popen([sys.executable, str(Path(__file__).with_name("traffic.py")), str(root)])
    priority = os.nice(10)
    try:
        run(mode, root, Observed, child, topics, sent, received, priority)
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=3)


def run(mode, root, recorder, child, topics, sent, received, priority):
    rclpy.init(args=["--ros-args", "-p", f"root:={root}", "-p", "segment_s:=3",
                     "-p", "pre_s:=6", "-p", "post_s:=2"])
    node = recorder()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    start = cpu = None
    try:
        deadline = time.monotonic() + 25
        while not (root / "ready").exists():
            if child.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Discovery failed")
            executor.spin_once(timeout_sec=.02)
        if mode == "hybrid":
            assert node.registered == PASSIVE & topics, node.registered
        priorities = {os.getpriority(os.PRIO_PROCESS, int(t.name)) for t in Path("/proc/self/task").iterdir()}
        assert priorities == {priority}, priorities
        start, cpu = time.monotonic(), time.process_time()
        (root / "go").touch()
        while True:
            if node.stopping.is_set() or getattr(node, "failure", None):
                raise RuntimeError("Recording worker stopped") from getattr(node, "failure", None)
            elapsed = time.monotonic() - start
            if elapsed >= SECONDS and (len(received) >= sent or elapsed > SECONDS + 1):
                break
            executor.spin_once(timeout_sec=.025)
        if child.wait(timeout=4):
            raise RuntimeError("Publisher failed")
    finally:
        try:
            if mode == "hybrid":
                node.close_receiver()
        finally:
            node.expire_planning_maps(shutdown=True)
            node.stopping.set()
            node.worker.join(timeout=8)
            used = time.process_time() - cpu if cpu is not None else None
            elapsed = time.monotonic() - start if start is not None else None
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()
    assert not node.worker.is_alive() and node.queue.empty() and node.queued_bytes == 0
    assert not node.losses.counts and node.trigger_queue.empty()
    result = dict(mode=mode, nice=priority, input_s=SECONDS, elapsed_s=elapsed, cpu_s=used,
                  core_pct=100 * used / elapsed, sent=sent, received=len(received),
                  topics=len(topics), native_topics=len(getattr(node, "registered", set())))
    (root / "timing.json").write_text(json.dumps(result, indent=2))
    # Save only the reference digests, after the CPU window has closed.
    from hashlib import sha256
    with (root / "queue.jsonl").open("w") as stream:
        for stamp, topic, kind, raw in received:
            print(json.dumps([stamp, topic, kind, sha256(raw).hexdigest()]), file=stream)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    record(sys.argv[1], Path(sys.argv[2]))
