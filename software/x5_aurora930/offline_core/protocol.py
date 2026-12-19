"""Proposed direct X5/F407 protocol v2; incompatible with legacy v1."""

from dataclasses import dataclass
from enum import IntEnum
import struct

MAGIC = b"RXV2"
VERSION = 2
HEADER = struct.Struct("<4sBBHQIQH")
CRC = struct.Struct("<H")
MIN_FRAME = HEADER.size + CRC.size
MAX_FRAME = 192
MAX_LEASE_MS = 150


class Kind(IntEnum):
    HELLO = 1
    CAPABILITIES = 2
    SYNC_REQUEST = 3
    SYNC_REPLY = 4
    SYNC_COMMIT = 5
    ARM = 6
    STOP = 7
    WHEELS = 8
    STATUS = 9


PAYLOADS = {
    Kind.HELLO: struct.Struct("<QI"),       # host boot ID, interface contract ID
    Kind.CAPABILITIES: struct.Struct("<QII"),  # MCU boot ID, contract, capability bits
    Kind.SYNC_REQUEST: struct.Struct(""),
    Kind.SYNC_REPLY: struct.Struct("<IQQQ"),  # request sequence, t1, t2, t3
    Kind.SYNC_COMMIT: struct.Struct("<IQ"),   # request sequence, host t4
    Kind.ARM: struct.Struct(""),
    Kind.STOP: struct.Struct("<H"),          # reason code
    Kind.WHEELS: struct.Struct("<hh"),       # left/right mm/s, positive forward
    Kind.STATUS: struct.Struct("<QBBIhhQ"),  # boot, state, ack valid, ack seq, outputs, deadline
}


def uint(value: int, bits: int, name: str) -> None:
    if type(value) is not int or not 0 <= value < (1 << bits):
        raise ValueError(f"{name} must be uint{bits}")


def crc16(data: bytes) -> int:
    """CCITT-FALSE: poly 0x1021, init FFFF, no reflection, xorout 0."""
    value = 0xFFFF
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x1021 if value & 0x8000 else 0)) & 0xFFFF
    return value


def newer(candidate: int, previous: int) -> bool:
    uint(candidate, 32, "sequence")
    uint(previous, 32, "sequence")
    return 0 < ((candidate - previous) & 0xFFFFFFFF) < 0x80000000


@dataclass(frozen=True)
class Frame:
    kind: Kind
    session: int
    sequence: int
    sent_ms: int
    lease_ms: int = 0
    payload: bytes = b""

    def __post_init__(self) -> None:
        if not isinstance(self.kind, Kind):
            raise ValueError("unknown message kind")
        uint(self.session, 64, "session")
        uint(self.sequence, 32, "sequence")
        uint(self.sent_ms, 64, "sent_ms")
        uint(self.lease_ms, 16, "lease_ms")
        if self.session == 0:
            raise ValueError("session must be nonzero")
        if not isinstance(self.payload, bytes) or len(self.payload) != PAYLOADS[self.kind].size:
            raise ValueError("wrong payload size")
        if self.kind == Kind.WHEELS:
            if not 1 <= self.lease_ms <= MAX_LEASE_MS:
                raise ValueError("wheel lease outside 1..150 ms")
        elif self.lease_ms != 0:
            raise ValueError("lease is only defined for WHEELS")

    def values(self) -> tuple:
        return PAYLOADS[self.kind].unpack(self.payload)


def message(kind: Kind, session: int, sequence: int, sent_ms: int,
            *values: int, lease_ms: int = 0) -> Frame:
    return Frame(kind, session, sequence, sent_ms, lease_ms, PAYLOADS[kind].pack(*values))


def encode(frame: Frame) -> bytes:
    prefix = HEADER.pack(MAGIC, VERSION, frame.kind, MIN_FRAME + len(frame.payload),
                         frame.session, frame.sequence, frame.sent_ms, frame.lease_ms) + frame.payload
    return prefix + CRC.pack(crc16(prefix))


class Decoder:
    """Bounded incremental stream parser; accepts fragmented/coalesced bytes.

    Expected length is checked against message kind before awaiting a body, so
    an invalid oversized length cannot stall resynchronization. CRC is integrity,
    not authentication; the transport is assumed to be the direct wired link.
    """

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.rejected = 0

    def feed(self, data: bytes) -> list[Frame]:
        result = []
        # Consume bounded slices rather than retaining an arbitrarily large input.
        for offset in range(0, len(data), MAX_FRAME):
            self.buffer.extend(data[offset:offset + MAX_FRAME])
            while True:
                start = self.buffer.find(MAGIC)
                if start < 0:
                    self.buffer[:] = self.buffer[-3:]
                    break
                del self.buffer[:start]
                if len(self.buffer) < HEADER.size:
                    break
                _, version, kind_value, length, session, seq, sent, lease = HEADER.unpack_from(self.buffer)
                try:
                    kind = Kind(kind_value)
                    if version != VERSION or length != MIN_FRAME + PAYLOADS[kind].size or length > MAX_FRAME:
                        raise ValueError("header")
                except ValueError:
                    self.rejected += 1
                    del self.buffer[0]
                    continue
                if len(self.buffer) < length:
                    break
                raw = bytes(self.buffer[:length])
                try:
                    if crc16(raw[:-2]) != CRC.unpack(raw[-2:])[0]:
                        raise ValueError("CRC")
                    frame = Frame(kind, session, seq, sent, lease, raw[HEADER.size:-2])
                except ValueError:
                    self.rejected += 1
                    del self.buffer[0]
                    continue
                result.append(frame)
                del self.buffer[:length]
        return result
