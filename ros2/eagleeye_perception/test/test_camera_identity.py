from types import SimpleNamespace as S

from eagleeye_perception.camera_identity import camera_sensor_ids


def state(camera, sensor, stamp, **changes):
    return S(camera_track_id=camera, fusion_track_id=sensor,
             source_timestamp_ns=stamp, **changes)


def test_identity_survives_stale_or_invalid_measurement():
    assert camera_sensor_ids([
        state(1, 7, 100, position_valid=False, measurement_age_ms=900),
        state(4, 9, 110, position_valid=True, measurement_age_ms=50),
    ]) == {1: 7, 4: 9}


def test_latest_association_wins_independent_of_iteration_order():
    old, new = state(1, 7, 100), state(1, 12, 200)
    assert camera_sensor_ids([old, new]) == {1: 12}
    assert camera_sensor_ids([new, old]) == {1: 12}


def test_ambiguous_and_retired_tracks_are_not_assigned():
    assert camera_sensor_ids([state(1, 7, 100), state(1, 9, 100)]) == {}
    assert camera_sensor_ids([]) == {}
