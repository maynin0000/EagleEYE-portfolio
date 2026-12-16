import json

import pytest

from eagleeye_comm.camera_targets import parse_camera_targets
from eagleeye_comm.payload import targets


def test_camera_ids_are_distinct_and_have_no_claimed_risk():
    raw = json.dumps({'targets': [
        {'track_id': 'CAM-7'}, {'track_id': 'CAM-7'}, {'track_id': 'CAM-8'},
    ]})
    assert parse_camera_targets(raw) == [
        {'track_id': 'CAM-7', 'risk_score': 0, 'risk_level': 'LOW',
         'behavior': '카메라 추적'},
        {'track_id': 'CAM-8', 'risk_score': 0, 'risk_level': 'LOW',
         'behavior': '카메라 추적'},
    ]
    assert parse_camera_targets('{"targets": []}') == []


def test_three_camera_cars_reach_one_monitoring_update():
    entries = parse_camera_targets(json.dumps({'targets': [
        {'track_id': 'CAM-1'}, {'track_id': 'CAM-2'}, {'track_id': 'CAM-3'},
    ]}))
    message = targets('PV_001', entries)
    assert [item['track_id'] for item in message['data']['targets']] == [
        'CAM-1', 'CAM-2', 'CAM-3',
    ]


@pytest.mark.parametrize('raw', [
    '{}',
    '{"targets": "CAM-1"}',
    '{"targets": [{"track_id": "TRACK-1"}]}',
    '{"targets": [{"track_id": "CAM-1"}, 5]}',
])
def test_malformed_camera_targets_are_rejected(raw):
    with pytest.raises(ValueError):
        parse_camera_targets(raw)
