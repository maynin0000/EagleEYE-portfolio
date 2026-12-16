import json
from eagleeye_comm.risk_matching import direct_camera_states

def test_exact_identity_wins_over_neighbor_position():
    raw = json.dumps({'identity_source': 'camera_lidar_fusion', 'targets': [
        {'track_id': 'CAM-1', 'sensor_track_id': 7},
        {'track_id': 'CAM-2', 'sensor_track_id': 9}]})
    states = [{'track_id': 7, 'speed_kph': 54, 'risk_score': 78, 'ready': True, 'score_source': 'AI'},
              {'track_id': 9, 'speed_kph': 0, 'risk_score': 0, 'ready': True, 'score_source': 'AI'}]
    result = direct_camera_states(raw, states)
    assert result['CAM-1']['speed_kph'] == 54
    assert result['CAM-1']['risk_score'] == 78
    assert result['CAM-2']['speed_kph'] == 0
    assert result['CAM-2']['risk_score'] == 0

def test_unmatched_fused_camera_never_uses_spatial_fallback():
    raw = json.dumps({'identity_source': 'camera_lidar_fusion',
                      'targets': [{'track_id': 'CAM-1', 'sensor_track_id': None}]})
    assert direct_camera_states(raw, [{'track_id': 7}]) == {}
    assert direct_camera_states('{"targets": []}', []) is None


def test_linked_identity_does_not_make_invalid_measurements_valid():
    raw = json.dumps({'identity_source': 'camera_lidar_fusion', 'targets': [
        {'track_id': 'CAM-1', 'sensor_track_id': 7}]})
    result = direct_camera_states(raw, [
        {'track_id': 7, 'speed_kph': None, 'risk_score': 0, 'ready': False}])
    assert 'CAM-1' in result
    assert result['CAM-1']['speed_kph'] is None
    assert result['CAM-1']['risk_score'] is None
