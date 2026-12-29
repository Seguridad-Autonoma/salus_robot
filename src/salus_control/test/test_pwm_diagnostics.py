"""UART v1 diagnostic access with a different production firmware SHA."""
import struct

import pytest

from salus_control.rpy_esp32_comms.steering_wire import encode_request
from salus_control.rpy_esp32_comms.transport import CommsClient


PROFILE = struct.pack('<BHHHB', 0, 840, 840, 0, ord('N'))


def board():
    client = CommsClient()
    client.steering_maintenance_enabled = client._running = True
    client.steering_firmware_revision = b'f16f7d09'
    return client


def exchange(c, op, data=b'', reply=bytes(8)):
    ticket, pending = c.steering_transaction(0, op, data)
    assert pending is None
    c._steering_transaction.sent = True
    c._read_steering_response(b'\xf2' + encode_request(ticket, op, reply)[2:])
    assert c.steering_transaction(ticket, op, data) == (ticket, reply)


def denied(c, op, payload=b''):
    with pytest.raises(ValueError, match='compatibility'):
        c.steering_transaction(0, op, payload)
    assert c._steering_transaction is None


def test_previous_field_configuration():
    c = board()
    exchange(c, 11, reply=b'b4b86cb3')
    denied(c, 1, b'\0')
    exchange(c, 5, b'NV', PROFILE)
    for op, payload in [(5, b''), (13, b''), (1, b'\0'), (2, b''), (10, b''),
                        (3, b'\x7f'), (3, b'\xffDT'), (4, b'')]:
        exchange(c, op, payload)
    assert not c._steering_compatible and not c.path_brake_compatible
    for op in (6, 7, 8, 9, 12, 14, 15, 32, 33, 34):
        denied(c, op)


@pytest.mark.parametrize('rev', [b'XXXXXXXX', b'00000000', bytes(8)])
def test_revision_must_identify_an_image(rev):
    c = board()
    exchange(c, 11, reply=rev)
    denied(c, 5, b'NV')


@pytest.mark.parametrize('response', [bytes(8), b'\x03' + PROFILE[1:]])
def test_legacy_active_profile_or_nak_is_not_an_extension(response):
    c = board()
    denied(c, 5, b'NV')
    exchange(c, 11, reply=b'1234abcd')
    exchange(c, 5, b'NV', response)
    denied(c, 5)
    denied(c, 1, b'\0')


def test_recheck_for_download_and_revocation():
    c = board()
    c._observe_boot(13)
    exchange(c, 11, reply=b'abc12345')
    exchange(c, 5, b'NV', PROFILE)
    exchange(c, 11, reply=b'abc12345')
    exchange(c, 3, b'\x80DT')
    exchange(c, 11, reply=b'abc12346')
    denied(c, 3, b'\x80DT')
    exchange(c, 5, b'NV', PROFILE)
    c._observe_boot(14)
    denied(c, 3, b'\x80DT')
    denied(c, 5, b'NV')


def test_only_canonical_recorder_requests():
    c = board()
    exchange(c, 11, reply=b'abc12345')
    exchange(c, 5, b'NV', PROFILE)
    for op, payload in [(1, b'\4'), (1, b'\0\0'), (2, b'X'), (3, b'\x80'),
                        (3, b'\x01DT'), (4, b'X'), (5, b'N'), (10, b'X'), (13, b'X')]:
        denied(c, op, payload)
    exchange(c, 13, reply=struct.pack('<BBBIB', 0, 0, 0, 42, 4))
    denied(c, 14, struct.pack('<IHBB', 42, 1, 1, 0))
    denied(c, 15)
    exchange(c, 11, reply=c.steering_firmware_revision)
    exchange(c, 7)


def test_wrong_ticket_and_timeout_cannot_authorize():
    c = board()
    exchange(c, 11, reply=b'1234abcd')
    ticket, _ = c.steering_transaction(0, 5, b'NV')
    tx = c._steering_transaction
    tx.sent = True
    c._read_steering_response(b'\xf2' + encode_request(ticket % 65535 + 1, 5, PROFILE)[2:])
    assert tx.result is None
    tx.deadline = 0
    with pytest.raises(ValueError, match='timeout'):
        c.steering_transaction(ticket, 5, b'NV')
    denied(c, 5, b'NV')
    denied(c, 1, b'\0')


def test_preflight_only_reads():
    from salus_control.steering_maintenance_cli import check_pwm

    class Device:
        def __init__(self):
            self.ops = []

        def request(self, op, data=b''):
            self.ops.append((op, data))
            if op == 13:
                return struct.pack('<BBBIB', 0, 0, 0, 42, 4)
            return PROFILE if data == b'NV' else PROFILE[:-1] + b'\0'

    d = Device()
    initial = dict(capture='off', temporary=False, firmware_revision='abc12345')
    assert check_pwm(d, initial)['gains']['kp'] == 8.4
    assert d.ops == [(5, b'NV'), (5, b''), (13, b'')]
    with pytest.raises(RuntimeError, match='occupied'):
        check_pwm(d, dict(initial, capture='frozen'))


def test_detailed_download_across_sha_mismatch(tmp_path):
    import json

    from salus_control.steering_maintenance_cli import (
        arm_capture, check_pwm, checked, download, status)

    c = board()

    class Recorder:
        commands = []
        final = []
        state = 0

        def request(self, op, data=b''):
            reply = bytes(8)
            if op == 11:
                reply = b'b4b86cb3'
            elif op == 5 and data == b'NV':
                reply = PROFILE
            elif op in (5, 10):
                reply = PROFILE[:-1] + b'\0'
            elif op == 13:
                reply = struct.pack('<BBBIB', 0, 0, 0, 42, 4)
            elif op == 0:
                reply = struct.pack('<BBBBHBB', 0, self.state, 128, 64, 128, 0, 0)
            elif op == 1:
                self.state = 1
            elif op == 2:
                self.state = 3
            elif op == 3:
                i = data[0] % 128
                if data[0] < 128:
                    reply = struct.pack('<HHHbB', i, 23400, 23300, 7, 3)
                else:
                    reply = struct.pack('<HIh', i, i * 30000, 750)
            else:
                pytest.fail(f'unexpected operation {op}')
            exchange(c, op, data, reply)
            return reply

    o = Recorder()
    o.request(11)
    check_pwm(o, status(o.request(0)))
    arm_capture(o, 'manual')
    checked(o.request(2))
    output = tmp_path / 'pwm.json'
    download(o, output, detail=True)
    data = json.loads(output.read_text())
    assert data['firmware_revision'] == 'b4b86cb3'
    assert len(data['samples']) == 128
    assert data['samples'][-1]['elapsed_us'] == 127 * 30000
    assert data['samples'][-1]['requested_pwm_percent'] == 7.5
    denied(c, 6)
