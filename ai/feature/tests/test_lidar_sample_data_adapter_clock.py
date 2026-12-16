"""LiDAR records preserve acquisition and both receive bounds for replay."""

from pathlib import Path
import sys
from unittest.mock import patch

FEATURE_DIR = Path(__file__).parents[1]
sys.path.insert(0, str(FEATURE_DIR))

from validation import lidar_sample_data_adapter as adapter


def test_lidar_frames_keep_acquisition_grouping_but_use_host_time():
    packets = [(1_000, b"first"), (1_005, b"second"), (1_200, b"third")]
    with patch.object(adapter, "read_binary_packets", return_value=packets), \
         patch.object(adapter, "decode_vlp16_timestamp_ns", side_effect=[10, 10, 20]), \
         patch.object(adapter, "decode_lidar_points", side_effect=lambda payload: [payload]):
        frames = list(adapter.iter_lidar_frames())
    assert frames == [(1_000, [b"first", b"second"]), (1_200, [b"third"])]


def test_frame_record_uses_last_packet_as_availability_time():
    packets = [(1_000, b"first"), (1_005, b"second"), (1_200, b"third")]
    with patch.object(adapter, "read_binary_packets", return_value=packets), \
         patch.object(adapter, "decode_vlp16_timestamp_ns", side_effect=[10, 10, 20]), \
         patch.object(adapter, "decode_lidar_points", side_effect=lambda payload: [payload]):
        frames = list(adapter.iter_lidar_frame_records())
    assert frames == [
        (10, 1_000, 1_005, [b"first", b"second"]),
        (20, 1_200, 1_200, [b"third"]),
    ]
