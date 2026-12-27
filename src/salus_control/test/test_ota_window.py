import pytest
from salus_control.rpy_esp32_comms.steering_wire import decode_response, encode_request
from salus_control.rpy_esp32_comms.protocol import EspFrameParser, crc8_maxim


@pytest.mark.parametrize("op", [32, 33, 34])
def test_radio_isolated_from_steering_and_control(op):
    payload = b'\x00\x02\x03\x00\xaa\x55\xf1\xf2'
    request = encode_request(7, op, payload)
    assert request[:4] == bytes([0xaa, 0xf1, 0x62, 0x60 | (op & 15)])
    assert len(request) == 26 and set(request[2:]) <= set(range(0x60, 0x70))
    reply = b'\xf2' + request[2:]
    control = bytes.fromhex('55000000000064')
    control += bytes([crc8_maxim(control)])
    parser = EspFrameParser(maintenance=True)
    assert parser.feed(control + reply[:7]) == [control]
    assert parser.feed(reply[7:] + control) == [reply, control]
    assert decode_response(reply) == (7, op, payload)
    with pytest.raises(ValueError):
        decode_response(reply[:-1]+bytes([reply[-1]^1]))


@pytest.mark.parametrize('op', [-1, 16, 31, 35, 255])
def test_unknown_family_rejected(op):
    with pytest.raises(ValueError):
        encode_request(1, op, b'')


def test_confirm_open_without_reissuing(monkeypatch):
    from salus_control.ota_window import exchange
    monkeypatch.setattr('salus_control.ota_window.time.sleep', lambda _: None)
    calls = []
    states = iter((0, 0, 1, 1, 2))

    def request(operation, payload=b''):
        calls.append((operation, payload))
        return bytes([0, next(states), 3, 0]) + b'ABCD'

    assert exchange(request, 'open')[1] == 2
    assert calls == [(11, b''), (32, b''), (33, b'ABCD'), (32, b''), (32, b'')]


def test_status_only_and_reject_bad_reply():
    from salus_control.ota_window import exchange
    calls = []

    def request(operation, payload=b''):
        calls.append(operation)
        return bytes(8)

    assert exchange(request, 'status') == bytes(8)
    assert calls == [11, 32]
    with pytest.raises(RuntimeError):
        exchange(request, 'open')
    with pytest.raises(RuntimeError):
        exchange(lambda *a: bytes([1])*8, 'close')


def test_actual_transport_requires_revision_and_matches_ticket():
    from salus_control.rpy_esp32_comms.transport import CommsClient

    client = CommsClient()
    client.steering_maintenance_enabled = True
    client.steering_firmware_revision = b'1234abcd'
    client._running = True  # No thread, socket or serial port.

    def transaction(op, data, result):
        ticket, pending = client.steering_transaction(0, op, data)
        assert pending is None
        tx = client._steering_transaction
        tx.sent = True
        wrong = encode_request(ticket+1, op, result)
        client._read_steering_response(b'\xf2'+wrong[2:])
        assert tx.result is None
        reply = encode_request(ticket, op, result)
        client._read_steering_response(b'\xf2'+reply[2:])
        assert client.steering_transaction(ticket, op, data) == (ticket, result)

    transaction(11, b'', b'bad00000')
    with pytest.raises(ValueError, match='compatibility'):
        client.steering_transaction(0, 33, b'abcd')
    transaction(11, b'', b'1234abcd')
    transaction(32, b'', bytes(4)+b'abcd')
    transaction(33, b'abcd', bytes([0, 1])+bytes(6))
    transaction(34, b'abcd', bytes([0, 3])+bytes(6))
    client._running = False


@pytest.mark.parametrize('trial, upload', [(1, 'blocked'), (0, 'unverified')])
def test_ready_ap_never_claims_upload_available(trial, upload):
    from salus_control.ota_window import describe
    status = bytes([0, 2, 3, trial]) + bytes(4)
    assert describe(status) == f'AP=ready reset_reason=3 upload={upload}'
