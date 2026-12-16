import json
from eagleeye_comm.last_target_values import LastTargetValues


def apply(cache, speed=None, score=None, sensor=7, camera='CAM-1'):
    rows = [dict(track_id=camera, risk_score=0, risk_level='LOW', behavior='카메라 추적')]
    if score is not None:
        rows[0].update(risk_score=score, risk_level='HIGH', behavior='AI 이상주행 점수')
    cache.apply(rows, json.dumps({'targets': [dict(track_id=camera, sensor_track_id=sensor)]}),
                {camera: dict(speed_kph=speed, risk_score=score)})
    return rows[0]


def test_hold_independent_values_and_resume_with_real_zero():
    cache = LastTargetValues()
    apply(cache, 54, 78)
    held = apply(cache, sensor=None)
    assert (held['speed_kph'], held['risk_score']) == (54, 78)
    assert '마지막 수신값: 속도, 점수' in held['behavior']
    partial = apply(cache, speed=40)
    assert (partial['speed_kph'], partial['risk_score']) == (40, 78)
    assert '마지막 수신값: 점수' in partial['behavior']
    current = apply(cache, 0, 0)
    assert (current['speed_kph'], current['risk_score']) == (0, 0)
    assert current['behavior'] == 'AI 이상주행 점수'


def test_never_transfer_history_to_another_or_disappeared_target():
    cache = LastTargetValues()
    apply(cache, 54, 78)
    assert 'speed_kph' not in apply(cache, sensor=9)
    apply(cache, 54, 78)
    cache.apply([], '{"targets": []}', {})
    assert 'speed_kph' not in apply(cache)
    assert apply(cache, camera='CAM-2')['behavior'] == '카메라 추적'
