"""MGeo 차선 중심선의 곡률을 사전 계산하고 차량 위치에서 조회합니다."""

import math


class LaneCurvatureCalculator:
    """차로별 곡률 표를 만들고 전처리된 차량 관측값으로 곡률을 조회합니다."""

    def __init__(self, mgeo_links, sample_interval_m=1.0):
        self.sample_interval_m = float(sample_interval_m)
        if self.sample_interval_m <= 0:
            raise ValueError("sample_interval_m은 0보다 커야 합니다.")
        self.lanes = self._make_lane_profiles(mgeo_links)

    def calculate(self, observation):
        """관측 차량이 투영된 차선 위치의 곡률을 반환합니다."""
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

        lane_id = observation.get("lane_id")
        lane = self.lanes.get(str(lane_id))
        if lane is None:
            return self._invalid_result(observation, "LANE_NOT_FOUND")
        if not lane["valid"]:
            return self._invalid_result(observation, lane["reason"])

        try:
            position_x = float(observation["position_x"])
            position_y = float(observation["position_y"])
        except (KeyError, TypeError, ValueError):
            return self._invalid_result(observation, "POSITION_MISSING")

        nearest = self._find_nearest_segment(position_x, position_y, lane)
        if nearest is None:
            return self._invalid_result(observation, "LANE_SEGMENT_MISSING")

        curvature = self._interpolate(
            lane["distances"], lane["curvatures"], nearest["lane_distance_m"]
        )
        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": str(lane_id),
            "curvature_per_m": curvature,
            "turn_direction": self._turn_direction(curvature),
            "lane_distance_m": nearest["lane_distance_m"],
            "closest_x": nearest["closest_x"],
            "closest_y": nearest["closest_y"],
            "distance_to_lane_m": nearest["distance_to_lane_m"],
            "valid": True,
            "reason": None,
        }

    def _make_lane_profiles(self, mgeo_links):
        lanes = {}
        for link in mgeo_links:
            lane_id = str(link["idx"])
            points = self._remove_duplicate_points(link.get("points", []))
            if len(points) < 3:
                lanes[lane_id] = {"valid": False, "reason": "NOT_ENOUGH_POINTS"}
                continue

            sampled_points, distances = self._resample(points)
            if len(sampled_points) < 3:
                lanes[lane_id] = {"valid": False, "reason": "NOT_ENOUGH_POINTS"}
                continue

            headings = self._calculate_unwrapped_headings(sampled_points)
            curvatures = self._calculate_curvatures(headings, distances)
            lanes[lane_id] = {
                "valid": True,
                "reason": None,
                "points": sampled_points,
                "distances": distances,
                "curvatures": curvatures,
            }
        return lanes

    @staticmethod
    def _remove_duplicate_points(raw_points):
        points = []
        for raw_point in raw_points:
            point = (float(raw_point[0]), float(raw_point[1]))
            if not points or math.hypot(point[0] - points[-1][0], point[1] - points[-1][1]) > 1e-6:
                points.append(point)
        return points

    def _resample(self, points):
        original_distances = [0.0]
        for index in range(1, len(points)):
            distance = math.hypot(
                points[index][0] - points[index - 1][0],
                points[index][1] - points[index - 1][1],
            )
            original_distances.append(original_distances[-1] + distance)

        total_length = original_distances[-1]
        sample_distances = []
        current = 0.0
        while current < total_length:
            sample_distances.append(current)
            current += self.sample_interval_m
        sample_distances.append(total_length)

        sampled_points = []
        segment_index = 0
        for distance in sample_distances:
            while (
                segment_index < len(original_distances) - 2
                and original_distances[segment_index + 1] < distance
            ):
                segment_index += 1
            start_distance = original_distances[segment_index]
            end_distance = original_distances[segment_index + 1]
            ratio = (distance - start_distance) / (end_distance - start_distance)
            start = points[segment_index]
            end = points[segment_index + 1]
            sampled_points.append((
                start[0] + ratio * (end[0] - start[0]),
                start[1] + ratio * (end[1] - start[1]),
            ))
        return sampled_points, sample_distances

    @staticmethod
    def _calculate_unwrapped_headings(points):
        headings = []
        for index in range(len(points)):
            if index == 0:
                dx = points[1][0] - points[0][0]
                dy = points[1][1] - points[0][1]
            elif index == len(points) - 1:
                dx = points[-1][0] - points[-2][0]
                dy = points[-1][1] - points[-2][1]
            else:
                dx = points[index + 1][0] - points[index - 1][0]
                dy = points[index + 1][1] - points[index - 1][1]
            heading = math.atan2(dy, dx)
            if headings:
                while heading - headings[-1] > math.pi:
                    heading -= 2 * math.pi
                while heading - headings[-1] < -math.pi:
                    heading += 2 * math.pi
            headings.append(heading)
        return headings

    @staticmethod
    def _calculate_curvatures(headings, distances):
        curvatures = []
        for index in range(len(headings)):
            if index == 0:
                start, end = 0, 1
            elif index == len(headings) - 1:
                start, end = index - 1, index
            else:
                start, end = index - 1, index + 1
            distance = distances[end] - distances[start]
            curvatures.append((headings[end] - headings[start]) / distance)
        return curvatures

    @staticmethod
    def _find_nearest_segment(position_x, position_y, lane):
        nearest = None
        points = lane["points"]
        distances = lane["distances"]
        for index in range(len(points) - 1):
            start_x, start_y = points[index]
            end_x, end_y = points[index + 1]
            dx = end_x - start_x
            dy = end_y - start_y
            length_squared = dx * dx + dy * dy
            if length_squared <= 1e-12:
                continue
            ratio = ((position_x - start_x) * dx + (position_y - start_y) * dy) / length_squared
            ratio = max(0.0, min(1.0, ratio))
            closest_x = start_x + ratio * dx
            closest_y = start_y + ratio * dy
            distance_to_lane = math.hypot(position_x - closest_x, position_y - closest_y)
            lane_distance = distances[index] + ratio * (distances[index + 1] - distances[index])
            candidate = {
                "closest_x": closest_x,
                "closest_y": closest_y,
                "distance_to_lane_m": distance_to_lane,
                "lane_distance_m": lane_distance,
            }
            if nearest is None or distance_to_lane < nearest["distance_to_lane_m"]:
                nearest = candidate
        return nearest

    @staticmethod
    def _interpolate(distances, values, target):
        if target <= distances[0]:
            return values[0]
        for index in range(len(distances) - 1):
            if target <= distances[index + 1]:
                width = distances[index + 1] - distances[index]
                ratio = (target - distances[index]) / width
                return values[index] + ratio * (values[index + 1] - values[index])
        return values[-1]

    @staticmethod
    def _turn_direction(curvature):
        if abs(curvature) < 1e-4:
            return "STRAIGHT"
        return "LEFT" if curvature > 0 else "RIGHT"

    @staticmethod
    def _invalid_result(observation, reason):
        return {
            "timestamp_ns": observation.get("timestamp_ns"),
            "tracking_id": observation.get("tracking_id"),
            "lane_id": observation.get("lane_id"),
            "curvature_per_m": None,
            "turn_direction": None,
            "valid": False,
            "reason": reason,
        }


def calculate_lane_curvature(observation, mgeo_links, sample_interval_m=1.0):
    """단건 계산이 필요한 경우 사용하는 간단한 함수입니다."""
    calculator = LaneCurvatureCalculator(mgeo_links, sample_interval_m)
    return calculator.calculate(observation)
