import json
import math
from types import SimpleNamespace

from eagleeye_comm.risk_matching import (
    associate_camera_risks, parse_camera_frame, parse_risk_scores,
)
from eagleeye_comm.camera_targets import parse_camera_targets
from eagleeye_comm import payload


def test_ready_track_projects_into_one_camera_box():
    camera = parse_camera_frame(json.dumps({
        'image_width': 640, 'image_height': 480,
        'targets': [{'track_id': 'CAM-1', 'bbox': [260, 210, 380, 340]}],
    }))
    risks = parse_risk_scores(json.dumps({'tracks': [
        {'track_id': 7, 'x': 20, 'y': 0, 'risk_score': 32, 'ready': True},
        {'track_id': 8, 'x': 22, 'y': 0, 'risk_score': 48, 'ready': True},
    ]}))
    pose = SimpleNamespace(x=0, y=0, yaw=0)
    assert associate_camera_risks(camera, risks, pose) == {}  # Two sensor IDs in one box are ambiguous.


def test_unready_and_ambiguous_tracks_never_get_camera_score():
    camera = [('CAM-1', (250, 200, 390, 350), 640, 480),
              ('CAM-2', (250, 200, 390, 350), 640, 480)]
    pose = SimpleNamespace(x=0, y=0, yaw=0)
    risks = [{'x': 20, 'y': 0, 'risk_score': 80, 'ready': True}]
    assert associate_camera_risks(camera, risks, pose) == {}
    assert associate_camera_risks(camera[:1], [{**risks[0], 'ready': False}], pose) == {}
    assert associate_camera_risks(camera[:1], [{**risks[0], 'risk_score': math.nan}], pose) == {}


def test_two_separate_camera_vehicles_keep_their_own_scores():
    camera = [('CAM-1', (250, 200, 390, 350), 640, 480),
              ('CAM-2', (420, 200, 540, 350), 640, 480)]
    pose = SimpleNamespace(x=0, y=0, yaw=0)
    risks = [
        {'x': 20, 'y': 0, 'risk_score': 12, 'ready': True},
        {'x': 20, 'y': -10, 'risk_score': 74, 'ready': True},
    ]
    assert associate_camera_risks(camera, risks, pose) == {'CAM-1': 12, 'CAM-2': 74}


def test_three_camera_cars_retain_individual_scores_in_monitoring_payload():
    frame = json.dumps({'image_width': 640, 'image_height': 480, 'targets': [
        {'track_id': 'CAM-1', 'bbox': [260, 200, 390, 350]},
        {'track_id': 'CAM-2', 'bbox': [430, 200, 540, 350]},
        {'track_id': 'CAM-3', 'bbox': [80, 200, 200, 350]},
    ]})
    risks = [
        {'x': 20, 'y': 0, 'risk_score': 12, 'ready': True},
        {'x': 20, 'y': -10, 'risk_score': 74, 'ready': True},
        {'x': 20, 'y': 10, 'risk_score': 36, 'ready': True},
    ]
    matched = associate_camera_risks(parse_camera_frame(frame), risks,
                                     SimpleNamespace(x=0, y=0, yaw=0))
    entries = parse_camera_targets(frame)
    for entry in entries:
        entry['risk_score'] = matched[entry['track_id']]
        entry['risk_level'] = payload.risk_level(entry['risk_score'])
    message = payload.targets('PV_001', entries)
    assert [(item['track_id'], item['risk_score']) for item in message['data']['targets']] == [
        ('CAM-1', 12), ('CAM-2', 74), ('CAM-3', 36),
    ]


def test_old_camera_ids_without_boxes_remain_unmatched():
    assert parse_camera_frame('{"targets": [{"track_id": "CAM-1"}]}') == []


def test_target_speed_is_independent_of_score_readiness_and_zero_is_valid():
    from eagleeye_comm.risk_matching import associate_camera_states
    camera = [('CAM-1', (250, 200, 390, 350), 640, 480),
              ('CAM-2', (420, 200, 540, 350), 640, 480),
              ('CAM-3', (80, 200, 200, 350), 640, 480)]
    risks = [
        {'x': 20, 'y': 0, 'risk_score': 12, 'ready': True, 'speed_kph': 36},
        {'x': 20, 'y': -10, 'risk_score': 0, 'ready': False, 'speed_kph': 0},
        {'x': 20, 'y': 10, 'risk_score': 74, 'ready': True, 'speed_kph': 54},
    ]
    result = associate_camera_states(camera, risks, SimpleNamespace(x=0, y=0, yaw=0))
    assert result == {'CAM-1': {'speed_kph': 36, 'risk_score': 12},
                      'CAM-2': {'speed_kph': 0, 'risk_score': None},
                      'CAM-3': {'speed_kph': 54, 'risk_score': 74}}
