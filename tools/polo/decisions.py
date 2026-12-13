"""Summarize the planner choices from a single Polo simulation."""
from collections import Counter
from pathlib import Path
import re
import sys


def summarize(lines):
    counts = Counter()
    reasons = Counter()
    for line in lines:
        match = re.search(r"SALUS_PLAN request=(\d+) planner=(\w+) event=(\w+) reason=(.*)", line)
        if not match:
            continue
        _, planner, event, reason = match.groups()
        counts[planner, event] += 1
        if event in ("failed", "probe_rejected", "rejected"):
            reasons[planner, event, reason] += 1
    return counts, reasons


if __name__ == "__main__":
    with Path(sys.argv[1]).open() as stream:
        counts, reasons = summarize(stream)
    for planner in ("DirectCandidate", "GridBased"):
        print(planner, "intentos", counts[planner, "started"],
              "aceptados", counts[planner, "accepted"],
              "rechazados", counts[planner, "probe_rejected"] + counts[planner, "rejected"],
              "fallos de cálculo", counts[planner, "failed"])
    for key, count in reasons.items():
        print(*key, count)
