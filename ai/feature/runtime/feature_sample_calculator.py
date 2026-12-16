"""전처리된 차량 관측값을 모델 입력용 7개 피처 샘플로 통합합니다."""

import math

from .lane_center_deviation_calculator import LaneCenterDeviationCalculator
from .lane_curvature_calculator import LaneCurvatureCalculator
from .vehicle_lane_heading_difference_calculator import (
    VehicleLaneHeadingDifferenceCalculator,
)
from .velocity_acceleration_calculator import PositionMotionCalculator
from .velocity_acceleration_utils import make_lane_segments


FEATURE_NAMES = (
    "d",
    "v_long",
    "v_lat",
    "a_long",
    "a_lat",
    "heading_error",
    "lane_curvature",
)


class FeatureSampleCalculator:
    """차량별 상태를 유지하며 한 시점의 7개 피처를 계산합니다."""

    def __init__(
        self,
        mgeo_links,
        sample_interval_m=1.0,
        velocity_history_seconds=0.5,
        acceleration_history_seconds=1.0,
        max_input_gap_seconds=0.6,
    ):
        self.lane_calculator = LaneCenterDeviationCalculator(mgeo_links)
        self.curvature_calculator = LaneCurvatureCalculator(
            mgeo_links,
            sample_interval_m=sample_interval_m,
        )
        self.heading_calculator = VehicleLaneHeadingDifferenceCalculator()
        self.lane_segments = make_lane_segments(mgeo_links)
        self.motion_options = {
            "velocity_history_seconds": velocity_history_seconds,
            "acceleration_history_seconds": acceleration_history_seconds,
            "max_input_gap_seconds": max_input_gap_seconds,
        }
        self.motion_calculators = {}

    def reset(self, tracking_id=None):
        """특정 차량 또는 모든 차량의 시계열 계산 상태를 초기화합니다."""
        if tracking_id is None:
            self.motion_calculators.clear()
            self.heading_calculator.reset()
            return
        self.motion_calculators.pop(tracking_id, None)
        self.heading_calculator.reset(tracking_id)

    def calculate(self, observation):
        """전처리 관측값 하나를 고정 순서의 7개 피처 샘플로 변환합니다."""
        lane_feature = self.lane_calculator.calculate(observation)
        curvature_feature = self.curvature_calculator.calculate(observation)
        heading_feature = self.heading_calculator.calculate(
            observation,
            lane_feature,
        )
        motion_feature = self._calculate_motion(observation)

        features = {
            "d": lane_feature.get("deviation_m"),
            "v_long": motion_feature.get("v_long"),
            "v_lat": motion_feature.get("v_lat"),
            "a_long": motion_feature.get("a_long"),
            "a_lat": motion_feature.get("a_lat"),
            "heading_error": heading_feature.get("heading_difference_rad"),
            "lane_curvature": curvature_feature.get("curvature_per_m"),
        }
        valid_mask = [self._is_finite(features[name]) for name in FEATURE_NAMES]
        reasons = {
            "d": self._field_reason(features["d"], lane_feature.get("reason")),
            "v_long": self._field_reason(
                features["v_long"], motion_feature.get("reason")
            ),
            "v_lat": self._field_reason(
                features["v_lat"], motion_feature.get("reason")
            ),
            "a_long": self._field_reason(
                features["a_long"], motion_feature.get("reason")
            ),
            "a_lat": self._field_reason(
                features["a_lat"], motion_feature.get("reason")
            ),
            "heading_error": self._field_reason(
                features["heading_error"], heading_feature.get("reason")
            ),
            "lane_curvature": self._field_reason(
                features["lane_curvature"], curvature_feature.get("reason")
            ),
        }

        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": observation.get("lane_id"),
            "feature_names": list(FEATURE_NAMES),
            "features": features,
            "values": [features[name] for name in FEATURE_NAMES],
            "valid_mask": valid_mask,
            "valid": all(valid_mask),
            "reasons": reasons,
        }

    def _calculate_motion(self, observation):
        if not observation.get("valid", False):
            return self._invalid_motion(
                observation.get("reason") or "INVALID_OBSERVATION"
            )
        if observation.get("confidence") == "LOW":
            return self._invalid_motion(
                observation.get("reason") or "LOW_CONFIDENCE"
            )

        tracking_id = observation.get("tracking_id")
        if tracking_id is None:
            return self._invalid_motion("TRACKING_ID_MISSING")

        timestamp_ns = self._to_int(observation.get("timestamp_ns"))
        position_x = self._to_finite_float(observation.get("position_x"))
        position_y = self._to_finite_float(observation.get("position_y"))
        heading_rad = self._to_finite_float(observation.get("heading_rad"))
        if timestamp_ns is None:
            return self._invalid_motion("TIMESTAMP_MISSING")
        if position_x is None or position_y is None:
            return self._invalid_motion("POSITION_MISSING")
        if heading_rad is None:
            return self._invalid_motion("VEHICLE_HEADING_MISSING")

        calculator = self.motion_calculators.get(tracking_id)
        if calculator is None:
            calculator = PositionMotionCalculator(
                self.lane_segments,
                **self.motion_options,
            )
            self.motion_calculators[tracking_id] = calculator

        result = calculator.update(
            timestamp_ns,
            position_x,
            position_y,
            heading_rad,
        )
        result["reason"] = self._motion_reason(result)
        return result

    @staticmethod
    def _motion_reason(result):
        if result.get("v_long") is None or result.get("v_lat") is None:
            return "VELOCITY_HISTORY_INSUFFICIENT"
        if result.get("a_long") is None or result.get("a_lat") is None:
            return "ACCELERATION_HISTORY_INSUFFICIENT"
        return None

    @staticmethod
    def _invalid_motion(reason):
        return {
            "v_long": None,
            "v_lat": None,
            "a_long": None,
            "a_lat": None,
            "reason": reason,
        }

    @staticmethod
    def _is_finite(value):
        return isinstance(value, (int, float)) and math.isfinite(value)

    @classmethod
    def _field_reason(cls, value, reason):
        return None if cls._is_finite(value) else reason

    @staticmethod
    def _to_finite_float(value):
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        return number if math.isfinite(number) else None

    @staticmethod
    def _to_int(value):
        try:
            return int(value)
        except (TypeError, ValueError):
            return None
