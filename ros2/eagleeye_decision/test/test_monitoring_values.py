from types import SimpleNamespace as S
import math

from eagleeye_decision.fusion import AiFusion
from eagleeye_decision.monitoring import monitoring_score, target_measurement


def observation(**changes):
    values = dict(measurement_stamp=S(sec=10, nanosec=0),
                  velocity=S(x=3.0, y=4.0), position_valid=True,
                  velocity_valid=True, measurement_accepted=True, confidence=0.9)
    values.update(changes)
    return S(**values)


def test_speed_requires_quality_and_recent_measurement():
    assert target_measurement(observation(), 10.1) == 18.0
    assert target_measurement(observation(velocity=S(x=0, y=0)), 10.1) == 0.0
    for change in [dict(velocity_valid=False), dict(position_valid=False),
                   dict(measurement_accepted=False), dict(confidence=0.4),
                   dict(velocity=S(x=math.nan, y=0))]:
        assert target_measurement(observation(**change), 10.1) is None
    assert target_measurement(observation(), 10.5) is None
    assert target_measurement(observation(), 9.9) is None


def test_recent_bounded_prediction_can_display_speed():
    obj = observation(measurement_accepted=False, confidence=0.4,
                      tracking_status='PREDICTED', position_uncertainty_valid=True,
                      position_std_m=0.5)
    assert target_measurement(obj, 10.1) == 18.0
    assert target_measurement(obj, 10.31) is None
    obj.position_std_m = 2.1
    assert target_measurement(obj, 10.1) is None
    obj.position_std_m = 0.5
    obj.tracking_status = 'LOST'
    assert target_measurement(obj, 10.1) is None


def test_ai_display_is_per_vehicle_and_independent_of_driving_weight():
    fusion = AiFusion(alpha=1)
    fusion.receive(10, 1, 0.78)
    fusion.receive(10, 2, 0.0)
    assert monitoring_score(fusion, 10.1, 1, 0, False)['risk_score'] == 78
    assert monitoring_score(fusion, 10.1, 1, 0, False)['ready'] is True
    assert monitoring_score(fusion, 10.1, 2, 50, True)['risk_score'] == 0
    assert monitoring_score(fusion, 10.1, 3, 0, False)['ready'] is False
    assert fusion.fuse(10.1, 1, 12, [])[0] == 12  # Driving policy unchanged.
    expired = monitoring_score(fusion, 11.1, 1, 25, True)
    assert expired['score_source'] == 'RULE'
    assert expired['score_status'] == 'AI_STALE'
    assert expired['risk_score'] == 25


def test_nonfinite_ai_score_does_not_become_a_valid_zero_or_one():
    fusion = AiFusion()
    for value in [math.nan, math.inf, -math.inf]:
        fusion.receive(10, 1, value)
        assert fusion.fresh_score(10.1, 1) is None
