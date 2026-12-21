"""Passive ESP32 F4 samples. Only the telemetry task formats persistent logs."""
import struct
from collections import deque

from .protocol import TRACE_HEADER, TRACE_SIZE, crc8_maxim

FIELDS = struct.Struct('<II6HBHH4h6sBBb6B')
COUNTERS = ('ok', 'repeat', 'zero', 'seven', 'jump')
FLAGS = ('inhibited', 'switching', 'reverse_relay', 'saturated', 'i_clamped',
         'feedback', 'launch', 'stall')


def decode_trace(frame, unix):
    if (len(frame) != TRACE_SIZE or frame[0] != TRACE_HEADER
            or any(b >> 4 != 6 for b in frame[1:])):
        raise ValueError('traction framing')
    raw = bytes((a & 15) << 4 | (b & 15) for a, b in zip(frame[1::2], frame[2::2]))
    if crc8_maxim(raw[:-1]) != raw[-1]:
        raise ValueError('traction CRC')
    (boot, ms, seq, ok, repeat, zero, seven, jump, edge, age, period, target, ramp,
     speed, filtered, terms, pwm, brake, steer, flags, status, mode, epoch,
     drive_age, mask) = FIELDS.unpack(raw[:-1])

    def scale(value, factor=1, invalid=-128):
        return None if value == invalid else value / factor

    def term(k):
        value = (int.from_bytes(terms, 'little') >> (12*k)) & 4095
        return scale(value - 4096 if value >= 2048 else value, 10, -2048)

    return dict(
        boot=boot, ms=ms, seq=seq, epoch=epoch, rx_unix_s=round(unix, 4),
        counts=dict(zip(COUNTERS, (ok, repeat, zero, seven, jump))), mask=mask,
        last_edge=[edge >> 3, edge & 7], last_age_ms=age if age < 65535 else None,
        period_us=period, drive_age_ms=drive_age,
        target=scale(target, 1000, -32768), ramp=scale(ramp, 1000, -32768),
        speed=scale(speed, 100, -32768), filtered=scale(filtered, 100, -32768),
        p=term(0), i=term(1), d=term(2), base=term(3), duty=pwm, brake=brake,
        steer_deg=scale(steer), flags=[v for k, v in enumerate(FLAGS) if flags & (1 << k)],
        status=status, mode=mode, source=('none', 'pi', 'rc', 'bench')[(status >> 4) & 3])


class TraceHistory:
    def __init__(self):
        self.pending = deque(maxlen=16)
        self.events = deque(maxlen=32)
        self.previous = None
        self.last_rx = None
        self.overruns = 0

    def receive(self, row, now):
        prev = self.previous
        same = prev and (row['boot'], row['epoch']) == (prev['boot'], prev['epoch'])
        gap = (row['seq'] - prev['seq']) & 65535 if same else None
        if gap == 0:
            return
        row['missing'] = gap - 1 if same else None
        row['delta'] = None
        if same and 0 <= now - self.last_rx <= 3 and gap == 1:
            row['delta'] = {k: (row['counts'][k] - prev['counts'][k]) & 65535
                            for k in COUNTERS}
            if any(row['delta'][k] for k in COUNTERS[1:]):
                self.events.append(row)
        self.previous = row
        self.last_rx = now
        if len(self.pending) == self.pending.maxlen:
            self.overruns += 1
        self.pending.append((now, row))

    def take(self, now):
        rows = []
        while self.pending and len(rows) < 4:
            received, row = self.pending.popleft()
            if 0 <= now - received <= 1:
                rows.append(row)
            else:
                self.overruns += 1
        return rows

    def snapshot(self, now):
        fresh = self.last_rx is not None and 0 <= now - self.last_rx <= 3
        return dict(fresh=fresh, latest=self.previous if fresh else None,
                    overruns=self.overruns, anomalies=list(self.events))
