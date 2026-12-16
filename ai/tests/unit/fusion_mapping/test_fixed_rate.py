from copy import deepcopy

import pytest

from eagleeye_ai.fusion_mapping.fixed_rate import publication_events, snapshot_at
from eagleeye_ai.fusion_mapping.track_filter import ConstantVelocityTrackFilter


def test_ticks_include_empty_intervals_and_never_use_future_measurements():
    observations = [{"timestamp_ns": t} for t in (10, 150_000_010, 650_000_010)]
    events = list(publication_events(observations, 10, 800_000_010))
    ticks = [t for kind, t, _ in events if kind == "publish"]
    assert ticks == [10, 200_000_010, 400_000_010, 600_000_010, 800_000_010]
    assert [(kind, t) for kind, t, _ in events][:2] == [("measurement", 10), ("publish", 10)]
    assert sum(kind == "measurement" for kind, _, _ in events) == 3
    assert [t for _, t, _ in events] == sorted(t for _, t, _ in events)


def test_snapshot_does_not_mutate_measurement_filter_or_reuse_observation():
    filt = ConstantVelocityTrackFilter(1, max_prediction_gap_seconds=0.4)
    filt.update(1_000_000_000, (0.0, 0.0))
    state = filt.update(1_200_000_000, (2.0, 0.0))
    control = deepcopy(filt)
    predicted = snapshot_at(filt, state, 1_400_000_000)
    assert predicted.tracking_status == "PREDICTED"
    assert not predicted.measurement_accepted
    assert predicted.measurement_age_ms == 200
    assert predicted.position_x == pytest.approx(4)
    lost = snapshot_at(filt, state, 1_800_000_000)
    assert lost.tracking_status == "LOST"
    assert lost.position_x is None
    assert filt.update(1_300_000_000, (3.0, 0.0)) == control.update(1_300_000_000, (3.0, 0.0))


def test_same_time_snapshot_and_future_rejection():
    filt = ConstantVelocityTrackFilter(2)
    state = filt.update(200_000_000, (0.0, 0.0))
    assert snapshot_at(filt, state, state.timestamp_ns) is state
    with pytest.raises(ValueError):
        snapshot_at(filt, state, 0)
