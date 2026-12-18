import pytest

from salus_control.rpy_esp32_comms.protocol import EspFrameParser, crc8_maxim
from salus_control.rpy_esp32_comms.steering_wire import decode_response, encode_request


def response(ticket=0x55AA):
    return bytes([0xF2]) + encode_request(ticket, 0, b"\x55\xaa")[2:]


def legacy():
    raw = bytes.fromhex("55 01 f2 00 00 00 00")
    return raw + bytes([crc8_maxim(raw)])


def test_fragmented_maintenance_and_legacy_share_one_parser():
    original = legacy()
    extra = response()
    parser = EspFrameParser(maintenance=True)
    assert parser.feed(original + extra[:11]) == [original]
    assert parser.feed(extra[11:] + original) == [extra, original]
    assert decode_response(extra) == (0x55AA, 0, b"\x55\xaa" + b"\0" * 6)
    assert parser.dropped_partial_frames == parser.crc_error_frames == 0


def test_bad_extension_does_not_consume_following_control():
    extra = bytearray(response())
    extra[-1] ^= 1
    with pytest.raises(ValueError, match="CRC"):
        decode_response(extra)
    parser = EspFrameParser(maintenance=True)
    original = legacy()
    assert parser.feed(extra[:13] + original) == [original]


def test_extension_has_no_legacy_markers():
    request = encode_request(0x55AA, 6, b"\xaa\x55\x56" * 2)
    assert len(request) == 26
    assert request[:2] == b"\xaa\xf1"
    assert set(request[2:]) <= set(range(0x60, 0x70))
    assert EspFrameParser().feed(response() + legacy()) == [legacy()]


def test_pair_trial_uses_signed_deltas_in_one_legacy_frame():
    from salus_control.rpy_esp32_comms.steering_wire import pair_trial
    payload = pair_trial(10, -10, 60)
    assert payload == b"\x02\x0a\x3c\xf6PI\0\0"
    assert len(encode_request(1, 6, payload)) == 26
    for args in [(11, 1, 20), (5, -11, 10), (0, 5, 1), (5, 0, 2), (5, 5, 61), (5, 5, 0)]:
        with pytest.raises(ValueError):
            pair_trial(*args)
