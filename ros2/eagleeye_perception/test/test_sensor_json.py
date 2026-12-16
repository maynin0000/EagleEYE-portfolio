"""sensor_json.b64_uint8 — 바이트 필드를 ROS 2 uint8[] 에 검사 없이 담기는 모양으로 준다.

bytes 를 그대로 넣으면 Humble 생성 대입자가 원소마다 파이썬 루프로 검사해 LiDAR 한 장에
103 ms 가 걸렸다(S15P21A205-93). array.array('B') 는 검사 경로를 타지 않고 그대로 담긴다 —
마지막 테스트가 그 경로를 확인한다(검사 경로는 새 array 를 만들어 담는다).
"""

import array
import base64

import pytest

from eagleeye_perception import sensor_json


def test_base64_string_becomes_uint8_array_with_same_bytes():
    raw = bytes(range(256)) * 4
    arr = sensor_json.b64_uint8(base64.b64encode(raw).decode())
    assert isinstance(arr, array.array) and arr.typecode == 'B'
    assert arr.tobytes() == raw


def test_list_and_empty_values():
    assert sensor_json.b64_uint8([1, 2, 255]).tobytes() == bytes([1, 2, 255])
    assert sensor_json.b64_uint8(None).tobytes() == b''


def test_message_setter_keeps_the_array_as_is():
    msgs = pytest.importorskip('sensor_msgs.msg')
    arr = sensor_json.b64_uint8(base64.b64encode(b'\x07' * 64).decode())
    cloud = msgs.PointCloud2()
    cloud.data = arr
    assert cloud.data is arr
