"""Fixed-length maintenance frames whose body cannot mimic a legacy header."""
from .protocol import crc8_maxim

REQUEST_HEADER = 0xF1
RESPONSE_HEADER = 0xF2
WIRE_SIZE = 25
VERSION = 0x10


def encode_request(ticket: int, operation: int, payload: bytes) -> bytes:
    if not 0 < ticket <= 0xFFFF or not 0 <= operation <= 12 or len(payload) > 8:
        raise ValueError("invalid steering maintenance request")
    raw = bytes([VERSION | operation]) + ticket.to_bytes(2, "little") + payload.ljust(8, b"\0")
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
    if raw[0] & 0xF0 != VERSION or crc8_maxim(raw[:-1]) != raw[-1]:
        raise ValueError("invalid steering maintenance version or CRC")
    return int.from_bytes(raw[1:3], "little"), raw[0] & 15, raw[3:-1]
