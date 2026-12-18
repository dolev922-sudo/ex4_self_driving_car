"""UDP control packet codec for the FPV car.

Source: instructor repo naomital/my-car-control@e1d820c, beginner_car_control.py
(see docs/HARDWARE_FACTS.md §4). Only byte positions and the checksum rule are
VERIFIED-CODE; meanings of the header/marker bytes are UNKNOWN/ASSUMPTION.

This module knows nothing about "centre" or "limits": those are calibration values
(racelab.calibration). It only converts raw bytes <-> packets.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

PACKET_LEN = 16
TEMPLATE = bytes.fromhex("ca47d500000000006680808000008099")  # VERIFIED-CODE

IDX_START = 8        # 0x66 (ASSUMPTION: start marker)
IDX_STEER = 9        # VERIFIED-CODE
IDX_THROTTLE = 10    # VERIFIED-CODE
IDX_AUX = 11         # ASSUMPTION: unused third channel, part of the checksum
IDX_FLAGS = (12, 13)  # ASSUMPTION: flags
IDX_CHECKSUM = 14    # VERIFIED-CODE
IDX_END = 15         # 0x99 (ASSUMPTION: end marker)

THROTTLE_STOP_RAW = 0x80  # VERIFIED-CODE: 0x80 = stop


class ChecksumMode(str, Enum):
    """Checksum variants for the differential UDP test (hypothesis H4)."""

    INSTRUCTOR = "b9_11"   # XOR(bytes 9..11) — instructor code (VERIFIED-CODE)
    WITH_FLAGS = "b9_13"   # XOR(bytes 9..13) — common 0x66..0x99 frame (ASSUMPTION)


class ProtocolError(ValueError):
    pass


@dataclass(frozen=True)
class RawControl:
    steering: int
    throttle: int
    aux: int = 0x80
    flag1: int = 0x00
    flag2: int = 0x00


def _byte(name: str, value: int) -> int:
    if not isinstance(value, int) or not 0 <= value <= 255:
        raise ProtocolError(f"{name} must be an int in 0..255, got {value!r}")
    return value


def checksum(packet: bytes | bytearray, mode: ChecksumMode = ChecksumMode.INSTRUCTOR) -> int:
    end = 11 if mode == ChecksumMode.INSTRUCTOR else 13
    c = 0
    for i in range(IDX_STEER, end + 1):
        c ^= packet[i]
    return c


def encode(raw: RawControl, mode: ChecksumMode = ChecksumMode.INSTRUCTOR,
           template: bytes = TEMPLATE) -> bytes:
    if len(template) != PACKET_LEN:
        raise ProtocolError("template must be 16 bytes")
    p = bytearray(template)
    p[IDX_STEER] = _byte("steering", raw.steering)
    p[IDX_THROTTLE] = _byte("throttle", raw.throttle)
    p[IDX_AUX] = _byte("aux", raw.aux)
    p[IDX_FLAGS[0]] = _byte("flag1", raw.flag1)
    p[IDX_FLAGS[1]] = _byte("flag2", raw.flag2)
    p[IDX_CHECKSUM] = checksum(p, mode)
    return bytes(p)


def decode(packet: bytes, mode: ChecksumMode = ChecksumMode.INSTRUCTOR,
           template: bytes = TEMPLATE) -> RawControl:
    """Parse and validate a packet (used by the mock car and log analysis)."""
    if len(packet) != PACKET_LEN:
        raise ProtocolError(f"expected {PACKET_LEN} bytes, got {len(packet)}")
    if packet[:IDX_START + 1] != template[:IDX_START + 1] or packet[IDX_END] != template[IDX_END]:
        raise ProtocolError("header/marker bytes do not match the template")
    if packet[IDX_CHECKSUM] != checksum(packet, mode):
        raise ProtocolError("checksum mismatch")
    return RawControl(packet[IDX_STEER], packet[IDX_THROTTLE], packet[IDX_AUX],
                      packet[IDX_FLAGS[0]], packet[IDX_FLAGS[1]])
