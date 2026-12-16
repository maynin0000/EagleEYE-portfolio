import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import torch

AI_ROOT = Path(__file__).parents[3]
sys.path.insert(0, str(AI_ROOT))
sys.path.insert(0, str(AI_ROOT.parent / "ros2" / "eagleeye_anomaly"))

from feature.runtime import FEATURE_NAMES, FeatureSampleCalculator
from feature.runtime.velocity_acceleration_utils import find_lane, make_lane_segments
from eagleeye_anomaly.stream_adapter import build_observation
from eagleeye_ai.anomaly.model import FEATURES, ModelConfig, TCNAutoencoder, UNITS
from eagleeye_ai.anomaly.runtime import Predictor
from eagleeye_ai.anomaly.streaming import StreamingAnomalyPipeline, StreamingContract
from eagleeye_ai.contracts.preprocessing import (
    MAX_FEATURE_PREDICTION_AGE_MS, MAX_FEATURE_PREDICTION_POSITION_STD_M,
)


LINKS = [{"idx": "lane-0", "points": [[0, 0], [50, 0], [100, 0]],
          "width_start": 4.0, "width_end": 4.0}]
CONTRACT_PATH = AI_ROOT / "configs" / "pipelines" / "active_model.yaml"


def observation(tick, track_id, *, status="MEASURED", age_ms=0, position_std_m=1.0):
    return {
        "timestamp_ns": 1_000_000_000 + tick * 200_000_000,
        "tracking_id": track_id, "position_x": tick * 0.5,
        "position_y": 0.5 + track_id * 0.1,
        "heading_rad": 0.0, "ego_heading_rad": 0.0,
        "speed_mps": 2.5, "lane_id": "lane-0", "valid": True,
        "confidence": "HIGH", "tracking_status": status,
        "measurement_accepted": status == "MEASURED",
        "measurement_age_ms": age_ms,
        "position_std_m": position_std_m,
    }


def make_predictor(tmp_path):
    model = TCNAutoencoder(ModelConfig())
    checkpoint = tmp_path / "model.pt"
    torch.save({
        "format_version": 1, "model_version": "contract-integration-test",
        "model_config": {"timesteps": 25, "hidden": 32, "latent": 16,
                         "kernel_size": 3, "dilations": (1, 2, 4, 8), "dropout": 0.1},
        "state_dict": model.state_dict(), "feature_order": list(FEATURES),
        "units": list(UNITS), "sample_hz": 5,
        "scaler": {"mean": [0.0] * 7, "scale": [1.0] * 7},
        "threshold": 1.0, "behavior_trained": False,
        "behavior_classes_seen": [],
    }, checkpoint)
    return Predictor(checkpoint, "cpu")


def test_active_contract_matches_calculator_model_and_training_config():
    contract = StreamingContract.load(CONTRACT_PATH, FEATURE_NAMES)
    assert FEATURE_NAMES == FEATURES
    assert (contract.sample_hz, contract.timesteps, contract.stride) == (5, 25, 1)
    assert contract.max_prediction_age_ns == 300_000_000
    assert contract.max_prediction_position_std_m == 2.0
    assert contract.max_prediction_age_ns == MAX_FEATURE_PREDICTION_AGE_MS * 1_000_000
    assert contract.max_prediction_position_std_m == MAX_FEATURE_PREDICTION_POSITION_STD_M
    with pytest.raises(ValueError, match="Feature/model"):
        StreamingContract.load(CONTRACT_PATH, ("wrong",))


def test_two_vehicle_observations_reach_real_tcn_and_score_each_tick(tmp_path):
    pipeline = StreamingAnomalyPipeline(
        FeatureSampleCalculator(LINKS), make_predictor(tmp_path),
        StreamingContract.load(CONTRACT_PATH, FEATURE_NAMES),
    )
    results = []
    for tick in range(30):
        for track_id in (0, 2):
            result = pipeline.ingest(observation(tick, track_id))
            if result is not None:
                results.append(result)
    assert {result["tracking_id"] for result in results} == {0, 2}
    assert all(result["window_sec"] == 5 for result in results)
    assert all(np.isfinite(result["score"]) for result in results)
    assert len([result for result in results if result["tracking_id"] == 0]) >= 2
    assert pipeline.inference_count == len(results)
    assert pipeline.inference_by_track[0] == len([row for row in results if row["tracking_id"] == 0])
    assert pipeline.valid_feature_count == sum(pipeline.valid_feature_by_track.values())


def test_short_prediction_keeps_window_and_missing_or_stale_tick_resets(tmp_path):
    pipeline = StreamingAnomalyPipeline(
        FeatureSampleCalculator(LINKS), make_predictor(tmp_path),
        StreamingContract.load(CONTRACT_PATH, FEATURE_NAMES),
    )
    for tick in range(29):
        pipeline.ingest(observation(tick, 1))
    assert pipeline.ingest(observation(29, 1, status="PREDICTED", age_ms=200)) is not None
    assert pipeline.ingest(observation(30, 1, status="PREDICTED", age_ms=400)) is None
    assert pipeline.last_rejection[1] == "STALE_PREDICTION"
    pipeline.ingest(observation(32, 1))
    assert pipeline.last_rejection[1] == "MOTION_HISTORY_WARMUP"
    assert pipeline.ingest(observation(32, 1)) is None
    assert pipeline.last_rejection[1] == "NON_MONOTONIC_TIMESTAMP"


def test_prediction_uncertainty_and_age_bounds_reset_window(tmp_path):
    pipeline = StreamingAnomalyPipeline(
        FeatureSampleCalculator(LINKS), make_predictor(tmp_path),
        StreamingContract.load(CONTRACT_PATH, FEATURE_NAMES),
    )
    for tick in range(29):
        pipeline.ingest(observation(tick, 1))
    assert pipeline.ingest(observation(29, 1, status="PREDICTED", age_ms=300,
                                       position_std_m=2.0)) is not None
    assert pipeline.ingest(observation(30, 1, status="PREDICTED", age_ms=300,
                                       position_std_m=2.01)) is None
    assert pipeline.last_rejection[1] == "UNCERTAIN_PREDICTION"
    assert pipeline.ingest(observation(31, 1, status="PREDICTED", age_ms=301)) is None
    assert pipeline.last_rejection[1] == "STALE_PREDICTION"
    assert pipeline.ingest(observation(32, 1, status="PREDICTED", age_ms=250,
                                       position_std_m=None)) is None
    assert pipeline.last_rejection[1] == "UNCERTAIN_PREDICTION"


def test_fused_message_adapter_to_feature_window_and_tcn(tmp_path):
    pipeline = StreamingAnomalyPipeline(
        FeatureSampleCalculator(LINKS), make_predictor(tmp_path),
        StreamingContract.load(CONTRACT_PATH, FEATURE_NAMES),
    )
    segments = make_lane_segments(LINKS)
    result = None
    for tick in range(30):
        state_time = 1_000_000_000 + tick * 200_000_000
        x = tick * 0.5
        obj = SimpleNamespace(
            id=9, position_valid=True, velocity_valid=True, heading_valid=True,
            position=SimpleNamespace(x=x, y=0.5),
            velocity=SimpleNamespace(x=2.5, y=0.0), heading=0.0,
            measurement_stamp=SimpleNamespace(sec=state_time // 1_000_000_000,
                                              nanosec=state_time % 1_000_000_000),
            measurement_accepted=True, tracking_status="MEASURED", confidence=1.0,
        )
        lane = find_lane(x, 0.5, segments)
        adapted = build_observation(obj, state_time, lane,
                                    max_lane_distance_m=3.5,
                                    max_prediction_age_ns=200_000_000)
        result = pipeline.ingest(adapted) or result
    assert result is not None
    assert result["tracking_id"] == 9
    assert result["model_version"] == "contract-integration-test"


def test_adapter_uses_measurement_stamp_for_prediction_age():
    obj = SimpleNamespace(
        id=0, position_valid=True, velocity_valid=True, heading_valid=True,
        position=SimpleNamespace(x=1.0, y=0.5),
        velocity=SimpleNamespace(x=2.0, y=0.0), heading=0.0,
        measurement_stamp=SimpleNamespace(sec=1, nanosec=0),
        measurement_accepted=False, tracking_status="PREDICTED", confidence=0.4,
    )
    lane = {"link_id": "lane-0", "distance_m": 0.5}
    fresh = build_observation(obj, 1_200_000_000, lane,
                              max_lane_distance_m=3.5,
                              max_prediction_age_ns=200_000_000)
    stale = build_observation(obj, 1_200_000_001, lane,
                              max_lane_distance_m=3.5,
                              max_prediction_age_ns=200_000_000)
    assert fresh["tracking_id"] == 0
    assert fresh["confidence"] == "HIGH"
    assert fresh["measurement_age_ms"] == 200
    assert stale["confidence"] == "LOW"


def test_adapter_rejects_unknown_or_excessive_prediction_uncertainty():
    obj = SimpleNamespace(
        id=3, position_valid=True, velocity_valid=True, heading_valid=True,
        position=SimpleNamespace(x=1.0, y=0.5),
        velocity=SimpleNamespace(x=2.0, y=0.0), heading=0.0,
        measurement_stamp=SimpleNamespace(sec=1, nanosec=0),
        measurement_accepted=False, tracking_status="PREDICTED", confidence=0.4,
        position_uncertainty_valid=True, position_std_m=1.9,
    )
    lane = {"link_id": "lane-0", "distance_m": 0.5}
    accepted = build_observation(obj, 1_300_000_000, lane,
                                 max_lane_distance_m=3.5,
                                 max_prediction_age_ns=300_000_000,
                                 max_prediction_position_std_m=2.0)
    assert accepted["confidence"] == "HIGH"
    obj.position_std_m = 2.1
    excessive = build_observation(obj, 1_300_000_000, lane,
                                  max_lane_distance_m=3.5,
                                  max_prediction_age_ns=300_000_000,
                                  max_prediction_position_std_m=2.0)
    assert excessive["confidence"] == "LOW"
    obj.position_uncertainty_valid = False
    assert build_observation(obj, 1_300_000_000, lane,
                             max_lane_distance_m=3.5,
                             max_prediction_age_ns=300_000_000,
                             max_prediction_position_std_m=2.0)["confidence"] == "LOW"
