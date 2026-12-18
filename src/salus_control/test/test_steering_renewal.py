"""Run the real UART scheduler with a deterministic clock and serial buffer."""
import struct
from types import SimpleNamespace

import pytest

from salus_control.rpy_esp32_comms import transport


@pytest.fixture
def bench(monkeypatch):
    client = transport.CommsClient()
    client._running = client.steering_maintenance_enabled = client._steering_compatible = True
    client._observer_token, client._observer_version = 42, 4
    b = SimpleNamespace(t=0., busy=0.001, delay=0., writes=[], drive=[], client=client)
    monkeypatch.setattr(transport, 'time', SimpleNamespace(monotonic=lambda: b.t))

    class Port:
        is_open = True

        def fileno(self):
            return 3

        @property
        def out_waiting(self):
            return int(b.t - b.drive[-1] < b.busy)

    def wait(seconds):
        assert not client._serial_lock.locked() and not client._steering_lock.locked()
        b.t += seconds + b.delay
        b.delay = 0
        return b.t >= .101

    def write(fd, frame):
        b.writes.append((b.t, frame))
        return len(frame)

    client._serial = Port()
    client._stop_event = SimpleNamespace(wait=wait, is_set=lambda: b.t >= .101)
    client._write_current_frame = lambda: b.drive.append(b.t)
    monkeypatch.setattr(transport, 'os', SimpleNamespace(write=write))
    b.payload = struct.pack('<IHBB', 42, 8, 4, 128)
    b.ticket, _ = client.steering_transaction(0, 14, b.payload)
    return b


def test_busy_after_motion_frame(bench):
    b = bench
    b.client._tx_loop()
    assert b.drive == pytest.approx([i*.02 for i in range(6)])
    assert len(b.writes) == 1
    when, frame = b.writes[0]
    assert .001 <= when <= .012
    assert frame == transport.encode_request(b.ticket, 14, b.payload)


def test_persistently_busy_never_sends_stale_command(bench):
    b = bench
    b.busy = .020
    b.client._tx_loop()
    assert not b.writes
    with pytest.raises(ValueError, match='not sent'):
        b.client.steering_transaction(b.ticket, 14, b.payload)


def test_late_wakeup_preserves_motion_priority(bench):
    b = bench
    b.delay = .015
    b.client._tx_loop()
    assert b.writes and b.writes[0][0] >= .020
    assert b.drive == pytest.approx([i*.02 for i in range(6)])


@pytest.mark.parametrize('n', [0, 3, None])
def test_failed_write_is_not_sent_or_replayed(bench, n):
    b = bench
    b.busy = 0

    def fail(fd, frame):
        b.writes.append(frame)
        if n is None:
            raise OSError('lost link')
        return n

    transport.os.write = fail
    b.client._tx_loop()
    assert len(b.writes) == 1
    assert not b.client._steering_transaction.sent
    with pytest.raises(ValueError, match='write failed'):
        b.client.steering_transaction(b.ticket, 14, b.payload)


def test_lost_ack_does_not_retransmit(bench):
    b = bench
    b.busy = 0
    b.client._tx_loop()
    b.t = .381
    assert len(b.writes) == 1
    with pytest.raises(ValueError, match='no acknowledgement'):
        b.client.steering_transaction(b.ticket, 14, b.payload)


def test_queue_inspection_cannot_consume_motion_reserve(bench):
    b = bench

    class Delayed:
        is_open = True

        @property
        def out_waiting(self):
            b.t += .014
            return 0

        def fileno(self):
            return 3

    b.client._serial = Delayed()
    b.client._tx_loop()
    assert not b.writes
    assert b.drive == pytest.approx([i*.02 for i in range(6)])


def test_ack_after_deadline_is_not_a_success(bench):
    b = bench
    b.busy = 0
    b.client._tx_loop()
    b.t = .381
    reply = struct.pack('<BBBIB', 0, 5, 1, 42, 4)
    b.client._read_steering_response(
        b'\xf2' + transport.encode_request(b.ticket, 14, reply)[2:])
    with pytest.raises(ValueError, match='no acknowledgement'):
        b.client.steering_transaction(b.ticket, 14, b.payload)


def test_slow_drain_uses_remaining_slot_once(bench):
    bench.busy = .007
    bench.client._tx_loop()
    assert bench.drive == pytest.approx([i*.02 for i in range(6)])
    assert len(bench.writes) == 1
    assert .007 <= bench.writes[0][0] <= .012


@pytest.mark.parametrize('block', ['none', 'stop', 'brake', 'reverse', 'expired', 'short'])
def test_single_motion_first_write(bench, monkeypatch, block):
    b = bench
    c = b.client
    c._steering_transaction = None
    payload = struct.pack('<IHBB', 42, 2, 5, 128)
    ticket, _ = c.steering_transaction(0, 14, payload)
    c.apply_drive_command(drive_enabled=True, estop=block == 'stop',
                          speed_mps=-1 if block == 'reverse' else 1,
                          steer_pct=12, brake_pct=20 if block == 'brake' else 0)
    motion = transport.encode_pi_frame(c._state_snapshot())
    c._serial = SimpleNamespace(is_open=True, fileno=lambda: 3, out_waiting=0)
    packets = []

    def write(fd, data):
        packets.append(data)
        return 9 if block == 'short' else len(data)

    monkeypatch.setattr(transport.os, 'write', write)
    c._serial_write = packets.append
    if block == 'expired':
        b.t = .081
    for _ in range(2):
        transport.CommsClient._write_current_frame(c)
        c._send_steering_request(b.t + .02)
    extra = transport.encode_request(ticket, 14, payload) if block in ('none', 'short') else b''
    assert packets == [motion + extra, motion]
    if block == 'short':
        with pytest.raises(ValueError, match='write failed'):
            c.steering_transaction(ticket, 14, payload)
