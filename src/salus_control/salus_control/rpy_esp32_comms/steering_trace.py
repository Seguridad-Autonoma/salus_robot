"""Passive AS5600 observations. Never update control telemetry from this channel."""
import struct
from collections import deque

from .protocol import STEER_SENTINEL, STEERING_HEADER, STEERING_SIZE, crc8_maxim

_FIELDS = struct.Struct('<BIHIQIIIIh')
_RX_TTL = 1.0


def decode_steering(frame: bytes, unix: float):
    if (len(frame) != STEERING_SIZE or frame[0] != STEERING_HEADER
            or any(b >> 4 != 6 for b in frame[1:])):
        raise ValueError('steering diagnostic framing')
    data = bytes((a & 15) << 4 | (b & 15) for a, b in zip(frame[1::2], frame[2::2]))
    if crc8_maxim(data[:-1]) != data[-1]:
        raise ValueError('steering diagnostic CRC')
    version, boot, seq, tx, end, age, duration, attempts, faults, angle = _FIELDS.unpack(data[:-1])
    if version != 1:
        return None
    return dict(boot=boot, seq=seq, tx=tx, end_us=end, rx_unix_s=unix,
                age_us=None if age == 0xffffffff else age, read_us=duration,
                attempts=attempts, faults=faults,
                angle_cdeg=None if angle == STEER_SENTINEL else angle)


class SteeringHistory:
    """Caller holds the history lock. RX freshness says nothing about I2C age."""

    def __init__(self):
        self.latest = None
        self.received = None
        self.pending = deque(maxlen=16)
        self.overruns = 0

    def receive(self, row, now):
        prev = self.latest
        if prev and prev['boot'] != row['boot']:
            self.pending.clear()
            prev = None
        row.update(missing=None, new_attempts=None, new_faults=None)
        if prev:
            step = (row['seq'] - prev['seq']) & 0xffff
            if not step or (step >= 0x8000 and now - self.received <= _RX_TTL):
                return
            if 0 <= now - self.received <= _RX_TTL:
                row.update(missing=step - 1,
                           new_attempts=(row['attempts'] - prev['attempts']) & 0xffffffff,
                           new_faults=(row['faults'] - prev['faults']) & 0xffffffff)
        self.latest = row
        self.received = now
        if len(self.pending) == self.pending.maxlen:
            self.overruns += 1
        self.pending.append((now, row))

    def take(self, now):
        rows = []
        while self.pending and len(rows) < 4:
            received, row = self.pending.popleft()
            if 0 <= now - received <= _RX_TTL:
                rows.append(row)
            else:
                self.overruns += 1
        return rows

    def snapshot(self, now):
        fresh = self.received is not None and 0 <= now - self.received <= _RX_TTL
        return dict(rx_fresh=fresh, latest=self.latest if fresh else None, overruns=self.overruns)
