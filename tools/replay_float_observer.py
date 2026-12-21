"""Replay private JSONL via the observer callbacks without a ROS graph."""

import json
import sys
from collections import Counter
from types import SimpleNamespace

from salus_localization.float_observer import INPUTS, Observation


def main():
    state = Observation()
    seen = set()
    outcomes = Counter()
    gps_count = candidates = 0
    for line in sys.stdin:
        now, topic, msg = json.loads(line, object_hook=lambda data: SimpleNamespace(**data))
        if topic == "/imu/data":
            topic = "/salus/imu/data"
        if topic not in INPUTS:
            continue
        kind = INPUTS[topic][1]
        stamp = msg.stamp if kind == "drive" else msg.header.stamp
        key = (kind, stamp.sec, stamp.nanosec)
        if key in seen:
            continue
        seen.add(key)
        gps_count += kind == "gps"
        result = state.receive(kind, msg, now)
        if result is not None:
            outcomes[result.reason] += 1
            candidates += result.accepted
    if not gps_count:
        raise SystemExit("No GPS positions")
    print(json.dumps({"gps": gps_count, "candidates": candidates, "reasons": outcomes}, sort_keys=True))


if __name__ == "__main__":
    main()
