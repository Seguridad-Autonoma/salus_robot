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
        decode_response(reply[:-1] + bytes([reply[-1] ^ 1]))


@pytest.mark.parametrize('op', [-1, 16, 31, 35, 255])
def test_unknown_family_rejected(op):
    with pytest.raises(ValueError):
        encode_request(1, op, b'')


def test_confirm_open_without_reissuing(monkeypatch):
    from salus_control.ota_window import exchange
    monkeypatch.setattr('salus_control.ota_window.time.sleep', lambda _: None)
    calls = []
    states = iter((0, 1, 1, 2))

    def request(operation, payload=b''):
        calls.append((operation, payload))
        if operation == 11:
            return b'74f5e235'
        return bytes([0, next(states), 3, 0]) + b'ABCD'

    assert exchange(request, 'open')[1] == 2
    assert calls == [(11, b''), (32, b''), (33, b'ABCD'), (32, b''), (32, b'')]


def test_status_only_and_reject_bad_reply():
    from salus_control.ota_window import exchange
    calls = []

    def request(operation, payload=b''):
        calls.append(operation)
        return b'74f5e235' if operation == 11 else bytes(8)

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
    client.steering_firmware_revision = b'f16f7d09'
    client.ota_revisions = (b'74f5e235',)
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
    # A known steering revision must not authorize any radio operations.
    transaction(11, b'', b'f16f7d09')
    transaction(5, b'', bytes(8))
    for op in (32, 33, 34):
        with pytest.raises(ValueError, match='compatibility'):
            client.steering_transaction(0, op, b'')
    transaction(11, b'', b'74f5e235')
    with pytest.raises(ValueError, match='compatibility'):
        client.steering_transaction(0, 5, b'')
    transaction(32, b'', bytes(4)+b'abcd')
    transaction(33, b'abcd', bytes([0, 1])+bytes(6))
    transaction(34, b'abcd', bytes([0, 3])+bytes(6))
    # Same UART owner, ESP32 rolled back to the field image.
    transaction(11, b'', b'bdb10b82')
    transaction(0, b'', bytes.fromhex('000000006e9d0300'))
    for op in (5, 32, 33, 34):
        with pytest.raises(ValueError, match='compatibility'):
            client.steering_transaction(0, op, b'')
        assert client._steering_transaction is None
    client._running = False


@pytest.mark.parametrize('trial, upload', [(1, 'blocked'), (0, 'unverified')])
def test_ready_ap_never_claims_upload_available(trial, upload):
    from salus_control.ota_window import describe
    status = bytes([0, 2, 3, trial]) + bytes(4)
    assert describe(status) == f'AP=ready reset_reason=3 upload={upload}'


def test_probe_uses_only_legacy_revision():
    from salus_control.ota_window import exchange
    calls = []

    def legacy(op):
        calls.append(op)
        return b'bdb10b82'

    assert exchange(legacy, 'probe') == b'bdb10b82'
    assert calls == [11]
    with pytest.raises(RuntimeError, match='revision'):
        exchange(lambda op: b'bad', 'open')


def test_radio_disabled_by_default_and_expires(monkeypatch):
    from salus_control.rpy_esp32_comms import transport

    now = 100
    monkeypatch.setattr(transport.time, 'monotonic', lambda: now)
    client = transport.CommsClient()
    client._running = client.steering_maintenance_enabled = True
    client.steering_firmware_revision = b'bdb10b82'

    def revision(value):
        ticket, _ = client.steering_transaction(0, 11, b'')
        client._steering_transaction.sent = True
        frame = b'\xf2' + encode_request(ticket, 11, value)[2:]
        client._read_steering_response(frame)
        assert client.steering_transaction(ticket, 11, b'')[1] == value

    revision(b'bdb10b82')
    with pytest.raises(ValueError, match='compatibility'):
        client.steering_transaction(0, 32, b'')
    client.ota_revisions = (b'74f5e235',)
    revision(b'74f5e235')
    now += 10
    with pytest.raises(ValueError, match='compatibility'):
        client.steering_transaction(0, 33, b'abcd')
    revision(b'74f5e235')
    client.steering_transaction(0, 32, b'')
    now += 1  # Lost reply, abandoned ticket.
    with pytest.raises(ValueError, match='compatibility'):
        client.steering_transaction(0, 34, b'abcd')


def test_managed_pair_is_strict_and_reloadable(tmp_path):
    from salus_control.transport_backends import ota_revisions

    path = tmp_path / 'ota-revisions'
    assert ota_revisions('') == ()
    assert ota_revisions('1111abcd') == (b'1111abcd',)
    assert ota_revisions(path) == ()
    for bad in ('', '*', 'aaaaaaaa', '12345678 12345678 12345678\n',
                'aaaaaaaa\ncccccccc\n', 'aaaaaaaa bbbbbbbb\nX', '1234567X\n'):
        path.write_text(bad)
        assert ota_revisions(path) == ()
    path.write_text('abcdef01\n')
    assert ota_revisions(path) == (b'abcdef01',)
    path.write_text('abcdef01 01234567\n')
    assert ota_revisions(path) == (b'abcdef01', b'01234567')
