"""Summarize verified paired trials without combining partial recordings."""

from collections import defaultdict
import json
from pathlib import Path
from statistics import mean
import sys


def streams(directory):
    data = defaultdict(list)
    for line in (directory / "queue.jsonl").read_text().splitlines():
        _, topic, kind, checksum = json.loads(line)
        data[topic].append((kind, checksum))
    return data


def compare(roots):
    runs = []
    reference = None
    wire_differences = set()
    for root in roots:
        for path in sorted(root.glob("[0-9]*-*")):
            row = json.loads((path / "verified.json").read_text())
            if row["status"] != "available" or row["originals"] != row["sent"]:
                raise ValueError(f"Incomplete recording in {path}")
            data = streams(path)
            if reference is None:
                reference = data
            if data.keys() != reference.keys():
                raise ValueError(f"Different topics in {path}")
            wire_differences.update(t for t in data if data[t] != reference[t])
            runs.append(row)
    groups = {}
    for mode in ("python", "hybrid"):
        rows = [r for r in runs if r["mode"] == mode]
        groups[mode] = {
            "count": len(rows),
            "cpu_s": mean(r["cpu_s"] for r in rows),
            "core_pct": mean(r["core_pct"] for r in rows),
            "originals": sum(r["originals"] for r in rows),
            "cpu_each_s": [r["cpu_s"] for r in rows],
            "replay_rows": [r["replay_rows"] for r in rows],
        }
    if groups["python"]["count"] != groups["hybrid"]["count"]:
        raise ValueError("Unpaired trials")
    saving = 1 - groups["hybrid"]["cpu_s"] / groups["python"]["cpu_s"]
    return dict(groups, saving_pct=100*saving, wire_differences=sorted(wire_differences))


if __name__ == "__main__":
    print(json.dumps(compare([Path(arg) for arg in sys.argv[1:]]), indent=2))
