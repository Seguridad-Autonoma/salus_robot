"""Fixed-length maintenance frames whose body cannot mimic a legacy header."""
from .protocol import crc8_maxim

REQUEST_HEADER = 0xF1
RESPONSE_HEADER = 0xF2
WIRE_SIZE = 25
VERSION = 0x10
# Separate family on the same transport. Legacy steering IDs remain 0..15.
OTA_STATUS, OTA_OPEN, OTA_CLOSE = 0x20, 0x21, 0x22
OTA_OPS = (OTA_STATUS, OTA_OPEN, OTA_CLOSE)


def encode_request(ticket: int, operation: int, payload: bytes) -> bytes:
    if (not 0 < ticket <= 0xFFFF or not (0 <= operation <= 15 or operation in OTA_OPS)
            or len(payload) > 8):
        raise ValueError("invalid steering maintenance request")
    tag = operation if operation in OTA_OPS else VERSION | operation
    raw = bytes([tag]) + ticket.to_bytes(2, "little") + payload.ljust(8, b"\0")
    encoded = bytearray([0xAA, REQUEST_HEADER])
    for byte in raw + bytes([crc8_maxim(raw)]):
        encoded.extend((0x60 | (byte >> 4), 0x60 | (byte & 15)))
    return bytes(encoded)


def decode_response(frame: bytes) -> tuple[int, int, bytes]:
    if len(frame) != WIRE_SIZE or frame[0] != RESPONSE_HEADER or any(
        byte >> 4 != 6 for byte in frame[1:]
    ):
        raise ValueError("invalid steering maintenance framing")
    raw = bytes((hi & 15) << 4 | lo & 15 for hi, lo in zip(frame[1::2], frame[2::2]))
    if (raw[0] & 0xF0 != VERSION and raw[0] not in OTA_OPS) or crc8_maxim(raw[:-1]) != raw[-1]:
        raise ValueError("invalid steering maintenance version or CRC")
    operation = raw[0] if raw[0] in OTA_OPS else raw[0] & 15
    return int.from_bytes(raw[1:3], "little"), operation, raw[3:-1]


def pair_trial(kp_percent: int, ki_percent: int, seconds: int) -> bytes:
    """Trial selector 2. Firmware without this extension rejects it as invalid."""
    import struct
    if not (1 <= abs(kp_percent) <= 10 and 1 <= abs(ki_percent) <= 10 and 1 <= seconds <= 60):
        raise ValueError("pair trial requires two nonzero deltas within 10% and 1-60 s")
    return struct.pack("<BbBb2sxx", 2, kp_percent, seconds, ki_percent, b"PI")


def centi_gain(value: str) -> int:
    import re
    if not re.fullmatch(r"[0-9]{1,2}([.,][0-9]{1,2})?", value):
        raise ValueError("use a nonnegative decimal with at most two decimal places")
    whole, _, fraction = value.replace(",", ".").partition(".")
    return int(whole) * 100 + int(fraction.ljust(2, "0"))


def absolute_pi(selector: int, kp: int, ki: int, seconds: int = 0) -> bytes:
    """Absolute PI in hundredths. Older firmware rejects these selectors."""
    import struct
    if (selector not in (3, 4, 5) or not 540 <= kp <= 1000 or not 0 <= ki <= 1000
            or (selector == 5 and (kp, ki) != (600, 600))
            or not (1 <= seconds <= 60 if selector == 3 else seconds == 0)):
        raise ValueError("invalid absolute PI, duration or factory profile")
    return struct.pack("<BHHB2s", selector, kp, ki, seconds, b"PA")


def pwm_diagnostic_request(operation: int, payload: bytes) -> bool:
    """Only the v1 RAM recorder and the reads needed to interpret a capture."""
    if operation == 1:
        return len(payload) == 1 and payload[0] <= 3
    if operation == 3:
        return ((len(payload) == 1 and payload[0] < 128)
                or (len(payload) == 3 and payload[0] >= 128 and payload[1:] == b'DT'))
    return operation in (2, 4, 5, 10, 13) and not payload
