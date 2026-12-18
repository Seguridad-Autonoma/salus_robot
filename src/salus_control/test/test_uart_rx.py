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
