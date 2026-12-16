import struct

import pytest

from eagleeye_ai.fusion_mapping import (
    decode_morai_camera_timestamp_ns,
    decode_vlp16_timestamp_ns,
)


HOUR_NS = 3_600_000_000_000


def vlp16_payload(micros_since_hour: int) -> bytes:
    payload = bytearray(1_206)
    struct.pack_into("<I", payload, 1_200, micros_since_hour)
    return bytes(payload)


def test_decodes_camera_seconds_and_nanoseconds_without_float_rounding():
    timestamp = struct.pack("<II", 1_788_932_956, 271_000_123)

    assert decode_morai_camera_timestamp_ns(timestamp) == 1_788_932_956_271_000_123


@pytest.mark.parametrize(
    ("timestamp", "message"),
    [
        (b"short", "exactly 8 bytes"),
        (struct.pack("<II", 1, 1_000_000_000), "below one second"),
    ],
)
def test_rejects_invalid_camera_timestamp(timestamp, message):
    with pytest.raises(ValueError, match=message):
        decode_morai_camera_timestamp_ns(timestamp)


def test_restores_vlp16_timestamp_in_current_hour():
    received_at_ns = 12 * HOUR_NS + 1_501_000_000

    result = decode_vlp16_timestamp_ns(vlp16_payload(1_500_000), received_at_ns)

    assert result == 12 * HOUR_NS + 1_500_000_000


def test_restores_vlp16_timestamp_across_previous_hour_boundary():
    received_at_ns = 12 * HOUR_NS + 50_000_000

    result = decode_vlp16_timestamp_ns(vlp16_payload(3_599_990_000), received_at_ns)

    assert result == 11 * HOUR_NS + 3_599_990_000_000


def test_restores_vlp16_timestamp_across_next_hour_boundary():
    received_at_ns = 12 * HOUR_NS + 3_599_990_000_000

    result = decode_vlp16_timestamp_ns(vlp16_payload(10_000), received_at_ns)

    assert result == 13 * HOUR_NS + 10_000_000


@pytest.mark.parametrize(
    ("payload", "received_at_ns", "message"),
    [
        (b"short", 0, "exactly 1206 bytes"),
        (vlp16_payload(3_600_000_000), 0, "below one hour"),
        (vlp16_payload(0), -1, "non-negative"),
    ],
)
def test_rejects_invalid_vlp16_timestamp(payload, received_at_ns, message):
    with pytest.raises(ValueError, match=message):
        decode_vlp16_timestamp_ns(payload, received_at_ns)
