"""Monitoring values retain validity and the origin of the score."""
import math


def target_measurement(obj, state_stamp):
    """Only measured, recent map-frame velocity can be shown as target speed."""
    measured = getattr(obj, 'measurement_stamp', None)
    if measured is None:
        return None
    age = state_stamp - (measured.sec + measured.nanosec / 1e9)
    measured = (getattr(obj, 'measurement_accepted', False)
                and getattr(obj, 'confidence', 0) >= 0.7)
    position_std = getattr(obj, 'position_std_m', math.inf)
    predicted = (getattr(obj, 'tracking_status', '') == 'PREDICTED'
                 and getattr(obj, 'position_uncertainty_valid', False)
                 and math.isfinite(position_std) and 0 <= position_std <= 2.0)
    valid = (getattr(obj, 'position_valid', False)
             and getattr(obj, 'velocity_valid', False)
             and 0 <= age <= 0.3
             and (measured or predicted))
    speed = math.hypot(obj.velocity.x, obj.velocity.y)
    return round(speed * 3.6, 1) if valid and math.isfinite(speed) else None


def monitoring_score(fusion, now, number, rule, rule_ready):
    # Display the model's output independently of the autonomous controller's
    # rule/AI mixing weight. Changing the UI must not change driving decisions.
    ai = fusion.fresh_score(now, number)
    if ai is not None:
        return {'risk_score': round(ai.score * 100, 2), 'ready': True,
                'score_source': 'AI', 'score_status': 'READY'}
    return {'risk_score': round(float(rule), 2), 'ready': bool(rule_ready),
            'score_source': 'RULE' if rule_ready else 'NONE',
            'score_status': 'AI_STALE' if number in fusion.scores else 'AI_NOT_RECEIVED'}
