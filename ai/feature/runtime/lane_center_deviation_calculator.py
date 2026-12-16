"""차량 위치와 MGeo 차로 정보로 차선 중심 편차를 계산합니다."""

import math


class LaneCenterDeviationCalculator:
    """전처리된 차량 관측값 하나에서 차선 중심 편차를 계산합니다."""

    def __init__(self, mgeo_links):
        self.lanes = self._make_lanes(mgeo_links)

    def calculate(self, observation):
        """전처리 딕셔너리를 받아 차선 중심 편차 결과를 반환합니다."""
        if not observation.get("valid", False):
            return self._invalid_result(observation, observation.get("reason") or "INVALID_OBSERVATION")

        # 차로 연결이 불확실하면 잘못된 중심선을 기준으로 계산하지 않습니다.
        if observation.get("confidence") == "LOW":
            return self._invalid_result(observation, observation.get("reason") or "LOW_CONFIDENCE")

        lane_id = observation.get("lane_id")
        if lane_id is None or str(lane_id) not in self.lanes:
            return self._invalid_result(observation, "LANE_NOT_FOUND")

        try:
            position_x = float(observation["position_x"])
            position_y = float(observation["position_y"])
        except (KeyError, TypeError, ValueError):
            return self._invalid_result(observation, "POSITION_MISSING")

        lane = self.lanes[str(lane_id)]
        nearest = self._find_nearest_segment(position_x, position_y, lane)
        if nearest is None:
            return self._invalid_result(observation, "LANE_SEGMENT_MISSING")

        lane_width_m = self._interpolate_lane_width(lane, nearest["lane_ratio"])
        if lane_width_m is None or lane_width_m <= 0:
            return self._invalid_result(observation, "INVALID_LANE_WIDTH")

        # 차량 방향과 무관하게 MGeo 중심선의 점 순서를 차로 진행방향으로 사용합니다.
        # 그래야 반대 방향 주행도 정상 방향처럼 뒤집히지 않습니다.
        tangent_x = nearest["tangent_x"]
        tangent_y = nearest["tangent_y"]

        # 진행방향의 왼쪽 법선 (-ty, tx)에 놓인 차량은 양수입니다.
        offset_x = position_x - nearest["closest_x"]
        offset_y = position_y - nearest["closest_y"]
        normal_x = -tangent_y
        normal_y = tangent_x
        deviation_m = offset_x * normal_x + offset_y * normal_y
        normalized_deviation = deviation_m / (lane_width_m / 2.0)

        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": str(lane_id),
            "deviation_m": deviation_m,
            "normalized_deviation": normalized_deviation,
            "lane_width_m": lane_width_m,
            "closest_x": nearest["closest_x"],
            "closest_y": nearest["closest_y"],
            "segment_index": nearest["segment_index"],
            "tangent_x": tangent_x,
            "tangent_y": tangent_y,
            "normal_x": normal_x,
            "normal_y": normal_y,
            "distance_m": nearest["distance_m"],
            "valid": True,
            "reason": None,
        }

    @staticmethod
    def _make_lanes(mgeo_links):
        """MGeo 중심점의 중복을 제거하고 유효한 선분을 만듭니다."""
        lanes = {}
        for link in mgeo_links:
            points = []
            for point in link.get("points", []):
                current = (float(point[0]), float(point[1]))
                if not points or math.hypot(current[0] - points[-1][0], current[1] - points[-1][1]) > 1e-9:
                    points.append(current)

            segments = []
            total_length = 0.0
            for index in range(len(points) - 1):
                start_x, start_y = points[index]
                end_x, end_y = points[index + 1]
                dx = end_x - start_x
                dy = end_y - start_y
                length = math.hypot(dx, dy)
                if length <= 1e-9:
                    continue
                segments.append({
                    "segment_index": index,
                    "start_x": start_x,
                    "start_y": start_y,
                    "dx": dx,
                    "dy": dy,
                    "length": length,
                    "start_distance": total_length,
                })
                total_length += length

            lanes[str(link["idx"])] = {
                "segments": segments,
                "total_length": total_length,
                "width_start": link.get("width_start"),
                "width_end": link.get("width_end"),
            }
        return lanes

    @staticmethod
    def _find_nearest_segment(position_x, position_y, lane):
        nearest = None
        for segment in lane["segments"]:
            relative_x = position_x - segment["start_x"]
            relative_y = position_y - segment["start_y"]
            ratio = (relative_x * segment["dx"] + relative_y * segment["dy"]) / (segment["length"] ** 2)
            ratio = max(0.0, min(1.0, ratio))
            closest_x = segment["start_x"] + ratio * segment["dx"]
            closest_y = segment["start_y"] + ratio * segment["dy"]
            distance_m = math.hypot(position_x - closest_x, position_y - closest_y)
            lane_distance = segment["start_distance"] + ratio * segment["length"]
            lane_ratio = lane_distance / lane["total_length"] if lane["total_length"] > 0 else 0.0

            candidate = {
                "segment_index": segment["segment_index"],
                "closest_x": closest_x,
                "closest_y": closest_y,
                "tangent_x": segment["dx"] / segment["length"],
                "tangent_y": segment["dy"] / segment["length"],
                "distance_m": distance_m,
                "lane_ratio": lane_ratio,
            }
            if nearest is None or candidate["distance_m"] < nearest["distance_m"]:
                nearest = candidate
        return nearest

    @staticmethod
    def _interpolate_lane_width(lane, lane_ratio):
        try:
            width_start = float(lane["width_start"])
            width_end = float(lane["width_end"])
        except (TypeError, ValueError):
            return None
        return width_start + (width_end - width_start) * lane_ratio

    @staticmethod
    def _invalid_result(observation, reason):
        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": observation.get("lane_id"),
            "deviation_m": None,
            "normalized_deviation": None,
            "valid": False,
            "reason": reason,
        }


def calculate_lane_center_deviation(observation, mgeo_links):
    """한 건만 계산할 때 사용하는 간단한 함수입니다."""
    calculator = LaneCenterDeviationCalculator(mgeo_links)
    return calculator.calculate(observation)
