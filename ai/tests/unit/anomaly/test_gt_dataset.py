import math
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "feature"))
from validation.gt_tcn_dataset import GTFeatures, PreparationConfig, convert_run, resample, source_segments, split_groups


def link(name, points):
    return {"idx": name, "points": points, "width_start": 3.5, "width_end": 3.5}


def obs(t, x, y=0, yaw=0, lane="a"):
    return {"timestamp_ns": int(round(t * 1e9)), "position_x": x, "position_y": y,
            "heading_rad": yaw, "lane_id": lane, "valid": True, "confidence": "HIGH"}


def test_directed_straight_and_parallel_lane():
    calc = GTFeatures([link("a", [[0, 0], [50, 0], [100, 0]]),
                       link("b", [[0, 4], [50, 4], [100, 4]])])
    # GT lane a must be used even though b is closer.
    for i in range(20):
        values, reason, distance = calc.calculate(obs(i * .2, 10 + i, 3))
    assert reason is None
    np.testing.assert_allclose(values, [3, 5, 0, 0, 0, 0, 0], atol=1e-7)
    assert distance == 3
    values, _, _ = calc.calculate(obs(4, 30, 3, math.pi))
    assert abs(values[5]) == pytest.approx(math.pi)
    assert values[1] > 0  # Vehicle heading must not reverse map direction.


def test_curve_has_correct_units_and_positive_lateral_acceleration():
    radius, speed = 50, 5
    points = [[radius * math.cos(a), radius * math.sin(a)] for a in np.linspace(0, 2, 500)]
    calc = GTFeatures([link("a", points)])
    for i in range(50):
        t = i * .2
        angle = .2 + speed / radius * t
        values, reason, _ = calc.calculate(obs(t, radius * math.cos(angle), radius * math.sin(angle), angle + math.pi / 2))
    assert reason is None
    assert values[1] == pytest.approx(speed, abs=.1)
    assert values[4] == pytest.approx(speed * speed / radius, abs=.05)
    assert values[6] == pytest.approx(1 / radius, abs=.003)


def source(us, elapsed=1, yaw=0):
    return {"t_sim_us": str(us), "t": str(elapsed), "sus_x": "2", "sus_y": "0",
            "sus_yaw": str(yaw), "sus_speed_kph": "36", "sus_link": "a"}


def test_clock_reversal_and_long_gap_are_segment_boundaries():
    segments, issues = source_segments([source(t) for t in [0, 33000, 66000, 60000, 90000, 400000]], PreparationConfig())
    assert list(map(len, segments)) == [3, 2, 1]
    assert issues == {"timestamp_nonincreasing": 1, "source_gap": 1}


def test_resampling_handles_yaw_wrap_without_large_turn():
    segments, _ = source_segments([source(180000, yaw=359), source(220000, yaw=1)], PreparationConfig())
    result = list(resample(segments[0], PreparationConfig()))
    assert result[0][0] == 200000000
    assert math.sin(result[0][1]["yaw"]) == pytest.approx(0, abs=1e-8)
    segments[0][-1]["lane"] = "b"
    assert list(resample(segments[0], PreparationConfig()))[0][1] is None


def test_shared_road_groups_cannot_leak_between_splits():
    runs = [{"id": str(i), "links": [str(i // 2)], "map": "m", "kind": ("STRAIGHT", "LEFT", "RIGHT")[i % 3]}
            for i in range(30)]
    split_groups(runs)
    assert {r["split"] for r in runs} == {"train", "validation", "test"}
    for i in range(0, 30, 2):
        assert runs[i]["group_id"] == runs[i + 1]["group_id"]
        assert runs[i]["split"] == runs[i + 1]["split"]
    assert all(r["split"] for r in runs)


def test_invalid_configuration_rejected():
    with pytest.raises(ValueError):
        PreparationConfig(max_alignment_ms=-1)


def test_persistence_does_not_bridge_missing_data_or_new_tracks():
    from eagleeye_ai.anomaly.evaluation import persistent_alarm, persistence_stats
    times = [i * 1_000_000_000 for i in range(5)]
    assert persistent_alarm([True] * 5, times, ["a"] * 5)
    assert not persistent_alarm([True] * 5, times, ["a"] * 3 + ["b"] * 2)
    times[3:] = [10_000_000_000, 11_000_000_000]
    assert not persistent_alarm([True] * 5, times, ["a"] * 5)
    assert persistence_stats([False] * 5, times, ["a"] * 5)["eligible_evaluations"] == 0
    assert persistence_stats([False] * 5, [i * 1_000_000_000 for i in range(5)], ["a"] * 5) == {
        "eligible_evaluations": 1, "alarm_evaluations": 0}


def test_converter_excludes_wrong_lane_direction_and_restarts_history(tmp_path):
    map_dir = tmp_path / "context/mgeo"
    map_dir.mkdir(parents=True)
    (map_dir / "link_set.json").write_text(json.dumps([link("a", [[0, 0], [100, 0], [200, 0]])]))
    (tmp_path / "target_gt").mkdir()
    (tmp_path / "target_gt/gt.csv").write_text("fixture")
    (tmp_path / "meta.json").write_text("{}")
    (tmp_path / "events.jsonl").write_text("")
    rows = []
    for i in range(751):
        t = i / 30
        row = source(round(t * 1_000_000), elapsed=t, yaw=180 if 10 <= t <= 12 else 0)
        row.update(sus_x=str(10 + 5 * t), sus_speed_kph="18")
        rows.append(row)
    run = {"path": tmp_path, "links": ["a"], "rows": rows, "id": "fixture",
           "kind": "STRAIGHT", "split": "train", "group_id": "road-a"}
    output, report = convert_run(run, PreparationConfig())
    assert report["excluded_grid_points"]["gt_lane_heading_mismatch"] > 0
    assert len({r["tracking_id"] for r in output}) == 2
    assert all(not 10 <= r["timestamp_ns"] / 1e9 <= 13 for r in output)
    np.testing.assert_allclose([r["features"]["v_long"] for r in output], 5, atol=1e-5)
    assert report["speed_comparison_mae_mps"] < 1e-5
    preserved, preserved_report = convert_run(run, PreparationConfig(), preserve_semantic_outliers=True)
    assert preserved_report["excluded_grid_points"].get("gt_lane_heading_mismatch", 0) == 0
    assert any(10 <= r["timestamp_ns"] / 1e9 <= 12 for r in preserved)
