import importlib.util
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "evaluate_realtime_fusion.py"
SPEC = importlib.util.spec_from_file_location("evaluate_realtime_fusion", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def document(track_count, *, seconds=16.0, miss_rate=0.0, clock_count=10):
    summary = {"count": 10, "p50": 50.0, "p95": 80.0, "max": 100.0}
    return {
        "runtime": {
            "elapsed_seconds": seconds,
            "maximum_simultaneous_tracks": track_count,
            "deadline_miss_rate": miss_rate,
            "latency_clock_valid_count": clock_count,
            "publish_interval_ms": summary,
            "publish_jitter_ms": summary,
            "sensor_age_ms": {
                "camera": summary,
                "lidar": summary,
                "pose": summary,
                "end_to_end": summary,
            },
            "stage_latency_ms": {"fusion_total": summary},
            "dropped": {"camera_queue": 0},
        }
    }


def anomaly_document(count):
    return {"model": {"checkpoint_sha256": "a" * 64, "version": "test-v1"},
            "runtime": {"elapsed_seconds": 16, "inference_count": 10 * count,
                        "valid_feature_by_track": {str(i): 70 for i in range(count)},
                        "inference_by_track": {str(i): 40 for i in range(count)},
                        "callback_processing_p95_ms": 5,
                        "queue_wait_ms": {"p95": 1}, "queue_depth": {"max": 1}}}


def test_all_required_vehicle_counts_pass_with_model_and_queue_metrics():
    report = MODULE.evaluate(
        {count: document(count) for count in MODULE.EXPECTED_COUNTS},
        minimum_seconds=15.0,
        maximum_deadline_miss_rate=0.01,
        anomaly_runs={count: anomaly_document(count) for count in MODULE.EXPECTED_COUNTS},
    )
    assert report["passed"]


def test_missing_tracks_and_clock_fail_explicitly():
    report = MODULE.evaluate(
        {1: document(0, clock_count=0)},
        minimum_seconds=15.0,
        maximum_deadline_miss_rate=0.01,
        anomaly_runs={1: anomaly_document(1)},
    )
    assert not report["passed"]
    assert report["runs"][0]["reasons"] == [
        "insufficient_simultaneous_tracks",
        "end_to_end_clock_not_validated",
    ]
    assert report["runs"][1]["reasons"] == ["missing_run"]


def test_no_inference_or_queue_measurement_cannot_pass():
    anomaly = anomaly_document(1)
    anomaly["runtime"]["inference_count"] = 0
    anomaly["runtime"]["queue_wait_ms"] = None
    anomaly["runtime"]["queue_depth"] = None
    report = MODULE.evaluate({1: document(1)}, minimum_seconds=15,
                             maximum_deadline_miss_rate=0.01,
                             anomaly_runs={1: anomaly})
    assert "no_tcn_inference" in report["runs"][0]["reasons"]
    assert "queue_wait_not_measured" in report["runs"][0]["reasons"]
    assert "queue_depth_not_measured" in report["runs"][0]["reasons"]
