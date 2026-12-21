"""Exercise the actual reader without opening a device or starting TX."""
from collections import deque

from salus_control.rpy_esp32_comms.protocol import crc8_maxim
from salus_control.rpy_esp32_comms.steering_wire import encode_request
from salus_control.rpy_esp32_comms.transport import CommsClient


def frame(flags=0x27, header=0x55):
    body = bytes([header, flags, 0, 0, 0, 0, 100])
    return body + bytes([crc8_maxim(body)])


class Port:
    is_open = True

    def __init__(self, client, chunks):
        self.client = client
        self.chunks = deque(chunks)
        self.requests = []

    @property
    def in_waiting(self):
        return len(self.chunks[0])

    def read(self, size):
        self.requests.append(size)
        data = self.chunks.popleft()
        if len(data) > size:
            self.chunks.appendleft(data[size:])
        if not self.chunks:
            self.client._stop_event.set()
        return data[:size]


def receive(client, *chunks):
    client._stop_event.clear()
    port = Port(client, chunks)
    client._serial = port
    client._rx_loop()
    return port.requests


def test_idle_blocks_for_one_and_bursts_stay_bounded():
    client = CommsClient()
    assert receive(client, b'', frame(), 17 * frame()) == [1, 8, 128, 8]
    assert client.get_stats().rx_control_frames_ok == 18


def test_corruption_partial_and_silence_cannot_refresh_or_clear_safety_flags():
    client = CommsClient()
    receive(client, frame())
    previous = client.get_latest_telemetry()
    assert previous.estop_active and previous.failsafe_active
    assert previous.control_source.name == 'RC' and previous.brake_applied_pct == 100
    corrupt = frame(1)[:-1] + bytes([frame(1)[-1] ^ 1])
    receive(client, b'', corrupt, frame(1)[:7], b'')
    assert client.get_latest_telemetry() is previous
    assert client.get_stats().rx_crc_errors == 1


def test_mixed_fragmented_records_and_resynchronization():
    client = CommsClient()
    client.steering_maintenance_enabled = True
    replies = []
    client._read_steering_response = replies.append
    reply = bytes([0xF2]) + encode_request(1, 0, b'')[2:]
    data = frame(1) + reply + frame(header=0x56) + bytes(72) + frame()
    receive(client, *(bytes([b]) for b in data))
    stats = client.get_stats()
    assert replies == [reply]
    assert stats.rx_control_frames_ok == 2 and stats.rx_battery_frames_ok == 1
    assert stats.rx_crc_errors == 0 and stats.rx_parse_drops == 72
    assert client.get_latest_telemetry().estop_active


def health(sequence=1, stamp=250, before=0, after=3):
    import struct
    raw = struct.pack("<IIIIBBBB", 123, 500, sequence, stamp, after, before, after, 0)
    return bytes([0xF3]) + bytes(
        0x60 | nibble for b in raw + bytes([crc8_maxim(raw)]) for nibble in (b >> 4, b & 15)
    )


def test_health_interleaved_fragmented_and_legacy():
    client = CommsClient()
    receive(client, frame(), health()[:13], health()[13:], frame(flags=0xa7), health())
    result = client.sensor_history(True)
    assert result["fresh"] and result["active"] == ["hall_unavailable", "hall_invalid_state"]
    assert len(result["events"]) == 1
    assert client.get_stats().rx_control_frames_ok == 2
    assert client.get_latest_telemetry().status_flags == 0xa7
    assert client.get_stats().rx_parse_drops == 0


def test_corrupt_health_never_counts_as_feedback_or_eats_next_command():
    bad = bytearray(health())
    bad[-1] ^= 1
    for i in range(len(bad)+1):
        client = CommsClient()
        receive(client, bad[:i] + frame())
        assert not client.sensor_history()["fresh"]
        assert client.get_stats().rx_control_frames_ok == 1
        assert client.get_latest_telemetry().status_flags == 0x27


def test_firmware_vector_and_mixed_steering():
    # Output of ESP32_SALUS tools/tests/traction_health_regression.py.
    sample = bytes.fromhex(
        'f3676b6060606060606f6460616060606060616060606060606f6a60606060606060636060606360606d60')
    assert health() == sample
    c = CommsClient()
    c.steering_maintenance_enabled = True
    first = frame(flags=0xa7)
    extra = bytes([0xf2]) + encode_request(77, 0, b'')[2:]
    receive(c, first + sample + extra + first)
    assert c.get_stats().rx_control_frames_ok == 2
    assert c.get_latest_telemetry().as_dict()['sensor_alert']
    assert c.get_stats().rx_parse_drops == 0
    assert c.next_sensor_event()['hall_mask'] == 0
