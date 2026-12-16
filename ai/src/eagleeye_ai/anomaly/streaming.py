"""Causal 5 Hz vehicle observations to per-track 25x7 TCN windows."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Mapping

import numpy as np
import yaml

from .model import FEATURES, ModelConfig


@dataclass(frozen=True)
class StreamingContract:
    sample_hz: int
    timesteps: int
    stride: int
    max_jitter_ns: int
    max_prediction_age_ns: int
    max_prediction_position_std_m: float

    @classmethod
    def load(cls, path: str | Path, calculator_features: tuple[str, ...]) -> "StreamingContract":
        path = Path(path)
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
        timing, features, model = document["timing"], document["features"], document["model"]
        config_path = path.parents[2] / model["checkpoint_config"]
        model_config = ModelConfig(**json.loads(config_path.read_text(encoding="utf-8"))["model"])
        if (
            tuple(features["order"]) != tuple(FEATURES)
            or tuple(features["order"]) != tuple(calculator_features)
            or tuple(model["reconstructed_features"]) != FEATURES[:6]
            or model["family"] != "tcn"
            or model["task"] != "normal_trajectory_reconstruction"
        ):
            raise ValueError("Feature/model configuration differs from the 7-channel reconstruction contract")
        sample_hz = int(timing["feature_hz"])
        timesteps = int(timing["timesteps"])
        stride = int(timing["stride_timesteps"])
        if (
            sample_hz != 5
            or int(timing["mapped_track_hz"]) != sample_hz
            or timesteps != model_config.timesteps
            or int(timing["window_seconds"]) * sample_hz != timesteps
            or stride < 1
            or sample_hz % stride != 0
            or int(timing["inference_hz"]) != sample_hz // stride
            or float(features["min_valid_ratio"]) != 1.0
            or timing["missing_sample_policy"] != "reset_window"
            or timing["timestamp_basis"] != "track_array_header_sensor_time"
        ):
            raise ValueError("Timing and validity settings differ from the 5 Hz / 25x7 model contract")
        jitter_ns = round(float(timing["max_sample_jitter_ms"]) * 1_000_000)
        prediction_ns = round(float(timing["max_prediction_gap_seconds"]) * 1_000_000_000)
        position_std_m = float(timing["max_prediction_position_std_m"])
        if (not 0 <= jitter_ns < 100_000_000 or not 0 <= prediction_ns <= 400_000_000
                or not math.isfinite(position_std_m) or position_std_m <= 0):
            raise ValueError("Invalid jitter or prediction age limit")
        return cls(sample_hz, timesteps, stride, jitter_ns, prediction_ns, position_std_m)


class StreamingAnomalyPipeline:
    """No synthetic frames: an invalid or missing tick starts a new window."""

    def __init__(self, calculator, predictor, contract: StreamingContract):
        self.calculator = calculator
        self.predictor = predictor
        self.contract = contract
        self._samples: dict[int, deque[tuple[float, ...]]] = {}
        self._last_seen: dict[int, int] = {}
        self._valid_ticks: dict[int, int] = {}
        self.last_rejection: dict[int, str] = {}
        self.valid_feature_count = 0
        self.inference_count = 0
        self.valid_feature_by_track: dict[int, int] = {}
        self.inference_by_track: dict[int, int] = {}

    def _reset(self, track_id: int, reason: str) -> None:
        self._samples.pop(track_id, None)
        self._valid_ticks.pop(track_id, None)
        self.last_rejection[track_id] = reason
        self.calculator.reset(track_id)

    def _clear_window(self, track_id: int, reason: str) -> None:
        self._samples.pop(track_id, None)
        self._valid_ticks.pop(track_id, None)
        self.last_rejection[track_id] = reason

    def ingest(self, observation: Mapping[str, object]) -> dict[str, object] | None:
        track_id = int(observation["tracking_id"])
        timestamp_ns = int(observation["timestamp_ns"])
        previous = self._last_seen.get(track_id)
        if previous is not None:
            gap = timestamp_ns - previous
            if gap <= 0:
                self.last_rejection[track_id] = "NON_MONOTONIC_TIMESTAMP"
                return None
            period_ns = 1_000_000_000 // self.contract.sample_hz
            if abs(gap - period_ns) > self.contract.max_jitter_ns:
                self._reset(track_id, "MISSING_5HZ_SAMPLE")
        self._last_seen[track_id] = timestamp_ns

        status = observation.get("tracking_status")
        if status == "PREDICTED":
            age_ms = observation.get("measurement_age_ms")
            try:
                age_ns = round(float(age_ms) * 1_000_000)
            except (TypeError, ValueError, OverflowError):
                age_ns = -1
            if age_ns < 0 or age_ns > self.contract.max_prediction_age_ns:
                self._reset(track_id, "STALE_PREDICTION")
                return None
            try:
                position_std_m = float(observation["position_std_m"])
            except (KeyError, TypeError, ValueError, OverflowError):
                position_std_m = float("nan")
            if (not math.isfinite(position_std_m) or position_std_m < 0
                    or position_std_m > self.contract.max_prediction_position_std_m):
                self._reset(track_id, "UNCERTAIN_PREDICTION")
                return None
        elif status != "MEASURED" or observation.get("measurement_accepted") is not True:
            self._reset(track_id, "NO_ACCEPTED_MEASUREMENT")
            return None

        sample = self.calculator.calculate(observation)
        if sample["feature_names"] != list(FEATURES) or not sample["valid"]:
            reasons = set(sample.get("reasons", {}).values()) - {None}
            if reasons and reasons <= {
                "VELOCITY_HISTORY_INSUFFICIENT", "ACCELERATION_HISTORY_INSUFFICIENT"
            }:
                self._clear_window(track_id, "MOTION_HISTORY_WARMUP")
            else:
                self._reset(track_id, "INVALID_FEATURE_SAMPLE")
            return None
        values = tuple(float(value) for value in sample["values"])
        if len(values) != len(FEATURES) or not all(math.isfinite(value) for value in values):
            self._reset(track_id, "NONFINITE_FEATURE_SAMPLE")
            return None
        buffer = self._samples.setdefault(track_id, deque(maxlen=self.contract.timesteps))
        buffer.append(values)
        self.valid_feature_count += 1
        self.valid_feature_by_track[track_id] = self.valid_feature_by_track.get(track_id, 0) + 1
        ticks = self._valid_ticks[track_id] = self._valid_ticks.get(track_id, 0) + 1
        self.last_rejection.pop(track_id, None)
        if len(buffer) != self.contract.timesteps or (ticks - self.contract.timesteps) % self.contract.stride:
            return None
        prediction = self.predictor.predict(
            np.asarray([list(buffer)], dtype=np.float32), FEATURES
        )
        self.inference_count += 1
        self.inference_by_track[track_id] = self.inference_by_track.get(track_id, 0) + 1
        return {
            "timestamp_ns": timestamp_ns,
            "tracking_id": track_id,
            "window_sec": self.contract.timesteps / self.contract.sample_hz,
            "model_version": prediction["model_version"],
            "score": float(prediction["anomaly_score"][0]),
            "raw_error": float(prediction["raw_error"][0]),
            "above_threshold": bool(prediction["above_threshold"][0]),
        }

    def prune(self, timestamp_ns: int, *, after_seconds: float = 3.0) -> None:
        for track_id, last in tuple(self._last_seen.items()):
            if timestamp_ns - last > after_seconds * 1_000_000_000:
                self._reset(track_id, "TRACK_EXPIRED")
                self._last_seen.pop(track_id, None)
