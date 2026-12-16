"""A missing output must lower coverage; a large error must stay in the metrics."""
import csv
import importlib.util
import json
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'scripts/summarize_recorded_yolo_evaluation.py'
spec = importlib.util.spec_from_file_location('recorded_summary', SCRIPT)
summary = importlib.util.module_from_spec(spec)
spec.loader.exec_module(summary)


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)


@pytest.mark.parametrize('reversals', [0, 1])
def test_missing_ticks_and_large_errors_are_not_dropped(tmp_path, monkeypatch, reversals):
    monkeypatch.setattr(summary, 'ROOT', tmp_path)
    target = tmp_path / 'output'
    entry = dict(batch='batch', run_id='run', kind='STRAIGHT', common_seconds=20, gt_reversals=reversals)
    write_csv(tmp_path / 'ros2/runs/batch/run/target_gt/gt.csv', [
        dict(t_sim_us=t, rel_x=0, rel_y=0, sus_x=0, sus_y=0, sus_vx=3.6, sus_vy=0, sus_yaw=0)
        for t in range(0, 600_001, 100_000)])
    write_csv(target / 'vehicle_states.ticks.csv', [dict(timestamp_ns=t) for t in range(0, 600_000_001, 200_000_000)])
    write_csv(target / 'vehicle_states.csv', [
        dict(timestamp_ns=t, source_timestamp_ns=t-10_000_000, track_id=i, position_x=x, position_y=0,
             relative_x=x, relative_y=0, velocity_x=2, velocity_y=0, velocity_valid='true', speed_mps=2,
             heading_valid='true', heading_rad=0, tracking_status='PREDICTED', measurement_age_ms=10)
        for t, i, x in [(200_000_000,1,20), (600_000_000,2,30)]])
    latency = dict(mean=1, p95=1, max=1)
    (target / 'processing_performance.json').write_text(json.dumps(dict(
        lidar_mapping=dict(maximum_tracks_observed=1, latency_ms=latency),
        camera_tracking=dict(steady_state_latency_ms=latency))))
    config = tmp_path / 'ai/configs/regression/scenario_regression.json'
    config.parent.mkdir(parents=True)
    config.write_text(json.dumps(dict(default_gates=dict(position_mae_m=.3, position_p95_m=.6,
        speed_mae_mps=.5, speed_p95_mps=1, max_fusion_id_switches=2,
        min_mapping_rate=.8, max_stage_latency_p95_ms=200))))
    result = summary.summarize(entry, target)
    assert result['gt_tick_count'] == 4
    assert result['position_coverage'] == .5
    assert result['velocity_coverage'] == .5
    assert result['position']['mae'] == 25
    assert result['position']['max'] == 30
    assert result['id_switches'] == 1
    assert result['passes_baseline_gates'] is (None if reversals else False)
