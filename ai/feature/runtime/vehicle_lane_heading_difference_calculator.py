"""차량 차체 방향과 차선 진행 방향의 차이를 계산합니다."""

import math


class VehicleLaneHeadingDifferenceCalculator:
    """전처리 관측값과 차선 투영 결과에서 방향 차이 피처를 계산합니다."""

    def __init__(self, stop_speed_mps=0.5, resume_speed_mps=0.8):
        if stop_speed_mps < 0 or resume_speed_mps <= stop_speed_mps:
            raise ValueError("속도 기준은 0 이상이고 재개 기준이 정지 기준보다 커야 합니다.")
        self.stop_speed_mps = stop_speed_mps
        self.resume_speed_mps = resume_speed_mps
        self._heading_active_by_tracking_id = {}

    def reset(self, tracking_id=None):
        """특정 차량 또는 모든 차량의 방향 활성 상태를 초기화합니다."""
        if tracking_id is None:
            self._heading_active_by_tracking_id.clear()
            return
        self._heading_active_by_tracking_id.pop(tracking_id, None)

    def calculate(self, observation, lane_feature):
        if not observation.get("valid", False):
            return self._invalid_result(
                observation,
                observation.get("reason") or "INVALID_OBSERVATION",
            )
        if observation.get("confidence") == "LOW":
            return self._invalid_result(
                observation,
                observation.get("reason") or "LOW_CONFIDENCE",
            )
        if not lane_feature or not lane_feature.get("valid", False):
            reason = lane_feature.get("reason") if lane_feature else None
            return self._invalid_result(
                observation,
                reason or "INVALID_LANE_FEATURE",
            )

        vehicle_heading_rad = self._to_finite_float(
            observation.get("heading_rad")
        )
        if vehicle_heading_rad is None:
            return self._invalid_result(observation, "VEHICLE_HEADING_MISSING")

        ego_heading_rad = self._to_finite_float(
            observation.get("ego_heading_rad")
        )
        if ego_heading_rad is None:
            return self._invalid_result(observation, "EGO_HEADING_MISSING")

        speed_mps = self._to_finite_float(observation.get("speed_mps"))
        if speed_mps is None:
            return self._invalid_result(observation, "SPEED_MISSING")
        if speed_mps < 0:
            return self._invalid_result(observation, "INVALID_SPEED")
        if not self._is_heading_active(observation.get("tracking_id"), speed_mps):
            return self._invalid_result(observation, "LOW_SPEED")

        tangent_x = self._to_finite_float(lane_feature.get("tangent_x"))
        tangent_y = self._to_finite_float(lane_feature.get("tangent_y"))
        if tangent_x is None or tangent_y is None:
            return self._invalid_result(observation, "LANE_DIRECTION_MISSING")

        tangent_length = math.hypot(tangent_x, tangent_y)
        if tangent_length <= 1e-9:
            return self._invalid_result(observation, "INVALID_LANE_DIRECTION")

        tangent_x /= tangent_length
        tangent_y /= tangent_length

        # MGeo 중심선의 점 순서가 차량 진행 방향과 반대라면 접선을 뒤집습니다.
        # 최종 피처는 차선 전방 0, 왼쪽 +90도, 오른쪽 -90도 범위가 됩니다.
        vehicle_x = math.cos(vehicle_heading_rad)
        vehicle_y = math.sin(vehicle_heading_rad)
        lane_direction_reversed = vehicle_x * tangent_x + vehicle_y * tangent_y < 0
        if lane_direction_reversed:
            tangent_x = -tangent_x
            tangent_y = -tangent_y

        vehicle_map_heading_rad = self.wrap_angle(vehicle_heading_rad)
        lane_map_heading_rad = math.atan2(tangent_y, tangent_x)

        # 자차 전방을 0도로 두고, 왼쪽은 음수, 오른쪽은 양수로 표현합니다.
        vehicle_heading_rad = self.wrap_half_turn(
            ego_heading_rad - vehicle_map_heading_rad
        )
        lane_heading_rad = self.wrap_half_turn(
            ego_heading_rad - lane_map_heading_rad
        )
        heading_difference_rad = self.wrap_half_turn(
            vehicle_heading_rad - lane_heading_rad
        )

        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": lane_feature.get("lane_id"),
            "ego_heading_rad": 0.0,
            "vehicle_heading_rad": vehicle_heading_rad,
            "lane_heading_rad": lane_heading_rad,
            "heading_difference_rad": heading_difference_rad,
            "vehicle_map_heading_rad": vehicle_map_heading_rad,
            "lane_map_heading_rad": lane_map_heading_rad,
            "lane_direction_reversed": lane_direction_reversed,
            "heading_source": observation.get("heading_source", "UNKNOWN"),
            "valid": True,
            "reason": None,
        }

    @staticmethod
    def wrap_angle(angle_rad):
        """각도를 -pi 이상 pi 미만 범위로 변환합니다."""
        return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi

    @staticmethod
    def wrap_half_turn(angle_rad):
        """방향축의 각도를 -pi/2 이상 pi/2 미만 범위로 접습니다."""
        return (angle_rad + math.pi / 2.0) % math.pi - math.pi / 2.0

    @staticmethod
    def _to_finite_float(value):
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        return number if math.isfinite(number) else None

    def _is_heading_active(self, tracking_id, speed_mps):
        active = self._heading_active_by_tracking_id.get(tracking_id, False)
        if speed_mps < self.stop_speed_mps:
            active = False
        elif speed_mps >= self.resume_speed_mps:
            active = True
        self._heading_active_by_tracking_id[tracking_id] = active
        return active

    @staticmethod
    def _invalid_result(observation, reason):
        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": observation.get("lane_id"),
            "vehicle_heading_rad": None,
            "lane_heading_rad": None,
            "heading_difference_rad": None,
            "ego_heading_rad": None,
            "vehicle_map_heading_rad": None,
            "lane_map_heading_rad": None,
            "lane_direction_reversed": None,
            "heading_source": observation.get("heading_source", "UNKNOWN"),
            "valid": False,
            "reason": reason,
        }
