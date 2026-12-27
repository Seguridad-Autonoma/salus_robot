"""Compare process CPU and audit unfiltered callbacks from an ABBA benchmark."""

import itertools
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


def percentile(values, p):
    return sorted(values)[math.ceil(len(values) * p) - 1]


def report(folders):
    cpu, delays, gaps = defaultdict(list), defaultdict(list), defaultdict(list)
    for folder in folders:
        group = folder.name[0]
        if group not in ("A", "B"):
            raise ValueError(folder)
        meta = json.loads((folder / "meta.json").read_text())
        start, end = meta["windows"][0], meta["windows"][-1]
        left, right = start["stamp"], end["stamp"]
        elapsed = right - left
        cost = end["cpu"]["full"][0] - start["cpu"]["full"][0]
        cpu[group].append(100 * cost / elapsed)
        rows = defaultdict(list)
        for line in (folder / "full.dat").read_text().splitlines():
            kind, stamp, *values = line.split()
            rows[kind].append(
                (int(stamp), *(int(v) if v.lstrip("-").isdigit() else float(v) for v in values))
            )
        for topic in ("odom", "scan", "gps", "safe"):
            expected = [stamp for k, _, stamp in meta["sent"] if k == topic]
            actual = [value for _, _, value in rows[topic]]
            assert actual == ([1600] * len(expected) if topic == "safe" else expected), topic
        delays[group].extend(d / 1e6 for t, d, _ in rows["odom"] if left <= t < right)
        ticks = [t for t, *_ in rows["tick"] if left <= t < right]
        assert abs(len(ticks) - 500) <= 2, (folder, len(ticks))
        gaps[group].extend((b - a) / 1e6 for a, b in itertools.pairwise(ticks))
        stable = [r[1:] for r in rows["out"] if left <= r[0] < right]
        assert stable == [(1, 0, 1.6, 0)] * sum(
            k == "safe" and left <= t < right for k, t, _ in meta["sent"]
        )
        fault, age, _ = rows["fault"][0]
        assert fault >= meta["loss"] and age > 250_000_000
        after = [r[1:] for r in rows["out"] if r[0] >= meta["loss"]]
        assert after and all(r == (3, 100, 0, 0) for r in after)
        assert "ROLLING_ODOM_STOP" in (folder / "full.err").read_text()
        print(
            folder.name,
            f"process={cpu[group][-1]:.3f}% outputs={len(stable)}",
            f"watchdog={len(ticks) * 1e9 / elapsed:.2f}Hz stop_age={age / 1e6:.3f}ms",
        )
    for key in ("A", "B"):
        print(
            key,
            f"CPU={statistics.mean(cpu[key]):.3f}%",
            f"odom_p99={percentile(delays[key], 0.99):.3f}ms",
            f"tick_p99={percentile(gaps[key], 0.99):.3f}ms",
            f"tick_max={max(gaps[key]):.3f}ms",
        )
    print(f"reduction={100 * (1 - statistics.mean(cpu['B']) / statistics.mean(cpu['A'])):.2f}%")


if __name__ == "__main__":
    report(map(Path, sys.argv[1:]))
