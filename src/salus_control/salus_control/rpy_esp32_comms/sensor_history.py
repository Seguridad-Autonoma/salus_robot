"""Passive health receiver. Caller serializes access and supplies both clocks."""
from collections import deque
import struct

from .protocol import HEALTH_HEADER, HEALTH_SIZE, crc8_maxim

BLOCK_REASONS = {1: "hall_invalid", 2: "pulses_lost_in_motion",
                 3: "stall_timeout", 4: "assist_interrupted"}
FAULTS = (
    "hall_unavailable", "hall_invalid_state", "hall_invalid_jump",
    "traction_feedback_lockout", "steering_angle_unavailable",
    "steering_sensor_hold_or_trip", "steering_stale", "both_limits_active",
)


def names(mask):
    return [label for i, label in enumerate(FAULTS) if mask & (1 << i)]


def decode_health(frame):
    if (len(frame) != HEALTH_SIZE or frame[0] != HEALTH_HEADER
            or any(b >> 4 != 6 for b in frame[1:])):
        raise ValueError("health framing")
    data = bytes((a & 15) << 4 | (b & 15) for a, b in zip(frame[1::2], frame[2::2]))
    if crc8_maxim(data[:-1]) != data[-1]:
        raise ValueError("health CRC")
    return struct.unpack("<IIIIBBBB", data[:-1])


class History:
    def __init__(self):
        self.events = deque(maxlen=64)
        self.pending = deque(maxlen=64)
        self.boot = self.received = self.mask = None
        self.latest = 0

    def receive(self, packet, now, unix):
        boot, uptime, sequence, stamp, mask, before, after, hall = packet
        if boot != self.boot:
            self.latest = 0
        self.boot, self.received, self.mask = boot, now, mask
        self.latest = max(self.latest, sequence)
        if not sequence or any(e["boot"] == boot and e["seq"] == sequence for e in self.events):
            return
        age_ms = (uptime - stamp) & 0xffffffff
        event = dict(
            boot=boot, seq=sequence, uptime_ms=stamp,
            estimated_unix_s=round(unix - age_ms / 1000, 3),
            raised=names(after & ~before), cleared=names(before & ~after), hall_mask=hall & 7,
            traction_reason=BLOCK_REASONS.get(hall >> 4),
        )
        self.events.append(event)
        self.pending.append(event)

    def snapshot(self, now, detail=False):
        age = None if self.received is None else now - self.received
        fresh = age is not None and 0 <= age <= 2.0
        result = dict(fresh=fresh, active=names(self.mask) if fresh else None,
                      boot=self.boot, latest_seen=self.latest)
        if detail:
            result["events"] = sorted(self.events, key=lambda e: e["estimated_unix_s"])
            seen = {e["seq"] for e in self.events if e["boot"] == self.boot}
            result["missing_in_window"] = [
                i for i in range(max(1, self.latest - 31), self.latest + 1) if i not in seen
            ]
        return result
