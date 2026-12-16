import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "feature"))
from validation.sensor_tcn_dataset import (
    STEP_NS,
    SensorPreparationConfig,
    resample,
    split_groups,
    usable_tracks,
)


def observation(index, timestamp_ns, **overrides):
    row = {"tracking_id": index, "timestamp_ns": timestamp_ns,
           "position_x": 10.0 + index, "position_y": 0.0, "position_valid": True,
           "position_confidence": 0.55, "heading_rad": 0.0, "heading_valid": True,
           "ego_heading_rad": 0.0, "speed_mps": 12.0, "speed_valid": True,
           "lidar_matched": True}
    row.update(overrides)
    return row


def stream(count, start=0, step=STEP_NS, **overrides):
    return [observation(0, start + index * step, **overrides) for index in range(count)]


def test_unusable_row_is_dropped_without_splitting_the_track():
    rows = stream(6)
    rows[3]["heading_valid"] = False
    rows[3]["heading_rad"] = None
    tracks, issues = usable_tracks(rows, SensorPreparationConfig())
    # One track survives with the bad row removed; the history around it is kept.
    assert list(tracks) == [0]
    assert len(tracks[0]) == 5
    assert issues["heading_invalid"] == 1


def test_missing_ego_heading_and_speed_are_rejected():
    config = SensorPreparationConfig()
    _, issues = usable_tracks([observation(0, 0, ego_heading_rad=None)], config)
    assert issues["ego_heading_missing"] == 1
    _, issues = usable_tracks([observation(0, 0, speed_valid=False, speed_mps=None)], config)
    assert issues["speed_invalid"] == 1


def test_nonincreasing_timestamps_are_dropped():
    rows = stream(4)
    rows[2]["timestamp_ns"] = rows[1]["timestamp_ns"]
    _, issues = usable_tracks(rows, SensorPreparationConfig())
    assert issues["timestamp_nonincreasing"] == 1


def test_five_hz_source_is_not_rejected_by_the_alignment_gate():
    """A 5 Hz source is always ~100 ms from the far bracket end; gating on that
    distance would throw away a constant fraction of an otherwise clean run."""
    config = SensorPreparationConfig()
    samples, _ = usable_tracks(stream(30, start=97_000_000, step=201_000_000), config)
    grid = list(resample(samples[0], config))
    assert grid, "expected grid points"
    assert all(value is not None for _, value in grid)
    times = [timestamp for timestamp, _ in grid]
    assert all(b - a == STEP_NS for a, b in zip(times, times[1:]))


def test_wide_bracket_leaves_a_hole_instead_of_interpolating_across_it():
    config = SensorPreparationConfig()
    rows = stream(4) + [observation(0, 3 * STEP_NS + 900_000_000)]
    samples, _ = usable_tracks(rows, config)
    values = [value for _, value in resample(samples[0], config)]
    assert values[0] is not None
    assert values[-1] is None, "a 900 ms bracket must not be interpolated"


def test_interpolation_takes_the_short_way_around_the_angle_wrap():
    # A wider bracket is allowed here so the gate does not mask the interpolation math.
    config = SensorPreparationConfig(max_bracket_ms=500, max_alignment_ms=250)
    rows = [observation(0, 0, heading_rad=3.13, ego_heading_rad=3.13),
            observation(0, 2 * STEP_NS, heading_rad=-3.13, ego_heading_rad=-3.13)]
    samples, _ = usable_tracks(rows, config)
    grid = {timestamp: value for timestamp, value in resample(samples[0], config)}
    middle = grid[STEP_NS]
    # Halfway between 3.13 and -3.13 is pi, never 0.
    assert abs(abs(middle["yaw"]) - 3.1415926) < 1e-3
    assert abs(abs(middle["ego_yaw"]) - 3.1415926) < 1e-3


def test_speed_is_interpolated_linearly():
    config = SensorPreparationConfig(max_bracket_ms=500, max_alignment_ms=250)
    rows = [observation(0, 0, speed_mps=10.0), observation(0, 2 * STEP_NS, speed_mps=20.0)]
    samples, _ = usable_tracks(rows, config)
    grid = {timestamp: value for timestamp, value in resample(samples[0], config)}
    assert grid[STEP_NS]["speed"] == pytest.approx(15.0)


def test_shared_route_links_cannot_leak_between_splits():
    runs = [{"id": f"run-{index}", "map": "m", "kind": "STRAIGHT",
             "links": ["shared"] if index < 4 else [f"own-{index}"]}
            for index in range(9)]
    grouping = split_groups(runs, seed=7)
    by_group = {}
    for run in runs:
        by_group.setdefault(run["group_id"], set()).add(run["split"])
    assert all(len(splits) == 1 for splits in by_group.values())
    assert grouping["largest_group_runs"] == 4


def test_invalid_configuration_rejected():
    for bad in ({"max_bracket_ms": 0}, {"max_lane_distance_m": -1}, {"warmup_s": -0.1},
                {"max_heading_error_deg": 95}, {"min_position_confidence": 1.5}):
        with pytest.raises(ValueError):
            SensorPreparationConfig(**bad)
