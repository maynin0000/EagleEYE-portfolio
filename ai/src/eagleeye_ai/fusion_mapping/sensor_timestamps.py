"""Decode acquisition timestamps embedded in MORAI sensor payloads."""

from __future__ import annotations

import struct


NANOSECONDS_PER_SECOND = 1_000_000_000
NANOSECONDS_PER_HOUR = 3_600 * NANOSECONDS_PER_SECOND
MICROSECONDS_PER_HOUR = 3_600_000_000
VLP16_PACKET_SIZE = 1_206
VLP16_TIMESTAMP_OFFSET = 1_200


def decode_morai_camera_timestamp_ns(timestamp: bytes) -> int:
    """Decode MORAI's little-endian seconds/nanoseconds camera timestamp."""

    if len(timestamp) != 8:
        raise ValueError("MORAI camera timestamp must be exactly 8 bytes")
    seconds, nanoseconds = struct.unpack("<II", timestamp)
    if nanoseconds >= NANOSECONDS_PER_SECOND:
        raise ValueError("MORAI camera nanoseconds must be below one second")
    return seconds * NANOSECONDS_PER_SECOND + nanoseconds


def decode_vlp16_timestamp_ns(payload: bytes, received_at_ns: int) -> int:
    """Restore a VLP-16 acquisition timestamp to the nearest epoch hour.

    The four bytes at payload offset 1200 contain microseconds since the top
    of the hour. The host receive timestamp selects the nearest matching hour,
    including packets received immediately before or after an hour boundary.
    """

    if received_at_ns < 0:
        raise ValueError("received_at_ns must be non-negative")
    if len(payload) != VLP16_PACKET_SIZE:
        raise ValueError("VLP-16 payload must be exactly 1206 bytes")
    micros_since_hour = struct.unpack_from("<I", payload, VLP16_TIMESTAMP_OFFSET)[0]
    if micros_since_hour >= MICROSECONDS_PER_HOUR:
        raise ValueError("VLP-16 timestamp must be below one hour")

    hour_start_ns = received_at_ns - received_at_ns % NANOSECONDS_PER_HOUR
    within_hour_ns = micros_since_hour * 1_000
    candidates = (
        hour_start_ns - NANOSECONDS_PER_HOUR + within_hour_ns,
        hour_start_ns + within_hour_ns,
        hour_start_ns + NANOSECONDS_PER_HOUR + within_hour_ns,
    )
    return min(candidates, key=lambda timestamp_ns: abs(timestamp_ns - received_at_ns))
