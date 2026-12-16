"""GT와 센서 위치에 공통으로 적용하는 실시간 속도·가속도 계산기입니다."""

import math
import statistics


class PositionMotionCalculator:
    """지도 좌표 위치를 받아 도로 기준 속도와 가속도를 계산합니다."""

    def __init__(
        self,
        lane_segments,
        velocity_history_seconds=0.5,
        acceleration_history_seconds=1.0,
        max_input_gap_seconds=0.6,
        low_confidence_distance_m=2.0,
    ):
        self.lane_segments = lane_segments
        self.velocity_history_ns = int(velocity_history_seconds * 1e9)
        self.acceleration_history_ns = int(acceleration_history_seconds * 1e9)
        self.max_input_gap_ns = int(max_input_gap_seconds * 1e9)
        self.low_confidence_distance_m = low_confidence_distance_m
        self.position_history = []
        self.global_velocity_history = []
        self.previous_position = None
        self.previous_lane = None
        self.road_s = 0.0
        self.road_d = 0.0
        self.last_timestamp_ns = None

    def reset(self):
        self.position_history.clear()
        self.global_velocity_history.clear()
        self.previous_position = None
        self.previous_lane = None
        self.road_s = 0.0
        self.road_d = 0.0
        self.last_timestamp_ns = None

    def update(self, timestamp_ns, position_x, position_y, heading_rad):
        """한 시점의 지도 위치를 입력받아 같은 시점의 모션 피처를 반환합니다."""
        if self.last_timestamp_ns is not None:
            gap = timestamp_ns - self.last_timestamp_ns
            if gap <= 0:
                raise ValueError("timestamp_ns는 이전 입력보다 커야 합니다.")
            if gap > self.max_input_gap_ns:
                self.reset()
        self.last_timestamp_ns = timestamp_ns

        lane = self._find_continuous_lane(
            position_x,
            position_y,
            math.degrees(heading_rad),
        )
        self._append_position(timestamp_ns, position_x, position_y, lane)

        result = {
            "timestamp_ns": timestamp_ns,
            "position_x": position_x,
            "position_y": position_y,
            "road_s": self.road_s,
            "road_d": self.road_d,
            "lane_id": lane["link_id"],
            "lane_distance_m": lane["distance_m"],
            "confidence": (
                "LOW"
                if lane["distance_m"] > self.low_confidence_distance_m
                else "HIGH"
            ),
            "velocity_x": None,
            "velocity_y": None,
            "v_long": None,
            "v_lat": None,
            "acceleration_x": None,
            "acceleration_y": None,
            "a_long": None,
            "a_lat": None,
        }

        velocity = self._calculate_velocity(timestamp_ns)
        if velocity is None:
            return result
        result.update(velocity)

        # GT와 센서 모두 동일하게 지도 X/Y 속도를 저장하고 미분합니다.
        self.global_velocity_history.append({
            "timestamp_ns": timestamp_ns,
            "x": velocity["velocity_x"],
            "y": velocity["velocity_y"],
        })
        self._keep_recent(
            self.global_velocity_history,
            timestamp_ns,
            self.acceleration_history_ns,
        )

        acceleration = self._calculate_acceleration(timestamp_ns, lane)
        if acceleration is not None:
            result.update(acceleration)
        return result

    def _append_position(self, timestamp_ns, position_x, position_y, lane):
        """이동량을 도로 접선 s와 좌측 법선 d 방향으로 누적합니다."""
        if self.previous_position is not None:
            delta_x = position_x - self.previous_position[0]
            delta_y = position_y - self.previous_position[1]
            tangent_x, tangent_y = self._average_tangent(self.previous_lane, lane)
            self.road_s += delta_x * tangent_x + delta_y * tangent_y
            self.road_d += -delta_x * tangent_y + delta_y * tangent_x

        self.previous_position = (position_x, position_y)
        self.previous_lane = lane
        self.position_history.append({
            "timestamp_ns": timestamp_ns,
            "x": position_x,
            "y": position_y,
            "s": self.road_s,
            "d": self.road_d,
        })
        self._keep_recent(
            self.position_history,
            timestamp_ns,
            self.velocity_history_ns,
        )

    def _calculate_velocity(self, timestamp_ns):
        # 두 위치가 있으면 첫 속도를 계산할 수 있습니다.
        if len(self.position_history) < 2:
            return None
        times = [
            (item["timestamp_ns"] - timestamp_ns) / 1e9
            for item in self.position_history
        ]
        return {
            "velocity_x": self._slope(
                times, [item["x"] for item in self.position_history]
            ),
            "velocity_y": self._slope(
                times, [item["y"] for item in self.position_history]
            ),
            "v_long": self._slope(
                times, [item["s"] for item in self.position_history]
            ),
            "v_lat": self._slope(
                times, [item["d"] for item in self.position_history]
            ),
        }

    def _calculate_acceleration(self, timestamp_ns, lane):
        # 두 속도가 있으면 첫 가속도를 계산할 수 있습니다.
        if len(self.global_velocity_history) < 2:
            return None
        times = [
            (item["timestamp_ns"] - timestamp_ns) / 1e9
            for item in self.global_velocity_history
        ]
        acceleration_x = self._slope(
            times, [item["x"] for item in self.global_velocity_history]
        )
        acceleration_y = self._slope(
            times, [item["y"] for item in self.global_velocity_history]
        )
        tangent_x = lane["tangent_x"]
        tangent_y = lane["tangent_y"]
        return {
            "acceleration_x": acceleration_x,
            "acceleration_y": acceleration_y,
            "a_long": acceleration_x * tangent_x + acceleration_y * tangent_y,
            "a_lat": -acceleration_x * tangent_y + acceleration_y * tangent_x,
        }

    def _find_continuous_lane(self, position_x, position_y, heading_deg):
        candidates = [
            self._project_to_segment(position_x, position_y, segment)
            for segment in self.lane_segments
        ]
        nearest = min(candidates, key=lambda item: item["distance_m"])

        # 비슷한 거리라면 이전 링크를 유지하여 교차로에서 차선이 튀는 것을 줄입니다.
        if self.previous_lane is not None:
            same_link = [
                item
                for item in candidates
                if item["link_id"] == self.previous_lane["link_id"]
            ]
            if same_link:
                previous_link = min(
                    same_link, key=lambda item: item["distance_m"]
                )
                if previous_link["distance_m"] <= nearest["distance_m"] + 1.5:
                    nearest = previous_link

        heading_x = math.cos(math.radians(heading_deg))
        heading_y = math.sin(math.radians(heading_deg))
        if nearest["tangent_x"] * heading_x + nearest["tangent_y"] * heading_y < 0:
            nearest["tangent_x"] *= -1
            nearest["tangent_y"] *= -1
        return nearest

    @staticmethod
    def _project_to_segment(position_x, position_y, segment):
        relative_x = position_x - segment["start_x"]
        relative_y = position_y - segment["start_y"]
        ratio = (
            relative_x * segment["dx"] + relative_y * segment["dy"]
        ) / (segment["length"] ** 2)
        ratio = max(0.0, min(1.0, ratio))
        projected_x = segment["start_x"] + ratio * segment["dx"]
        projected_y = segment["start_y"] + ratio * segment["dy"]
        return {
            "link_id": segment["link_id"],
            "tangent_x": segment["dx"] / segment["length"],
            "tangent_y": segment["dy"] / segment["length"],
            "distance_m": math.hypot(
                position_x - projected_x,
                position_y - projected_y,
            ),
        }

    @staticmethod
    def _average_tangent(previous_lane, current_lane):
        if previous_lane is None:
            return current_lane["tangent_x"], current_lane["tangent_y"]
        x = previous_lane["tangent_x"] + current_lane["tangent_x"]
        y = previous_lane["tangent_y"] + current_lane["tangent_y"]
        length = math.hypot(x, y)
        if length < 1e-9:
            return current_lane["tangent_x"], current_lane["tangent_y"]
        return x / length, y / length

    @staticmethod
    def _keep_recent(history, timestamp_ns, history_ns):
        oldest = timestamp_ns - history_ns
        history[:] = [
            item for item in history if item["timestamp_ns"] >= oldest
        ]

    @staticmethod
    def _slope(times, values):
        mean_time = statistics.mean(times)
        mean_value = statistics.mean(values)
        denominator = sum((time - mean_time) ** 2 for time in times)
        if denominator == 0:
            return 0.0
        numerator = sum(
            (time - mean_time) * (value - mean_value)
            for time, value in zip(times, values)
        )
        return numerator / denominator


class MotionFeatureCalculator:
    """LiDAR에서 앞 차량 위치를 찾고 공통 위치 계산기에 전달합니다."""

    def __init__(
        self,
        lane_segments,
        lidar_offset_x=0.0,
        lidar_offset_y=0.0,
        velocity_history_seconds=0.5,
        acceleration_history_seconds=1.0,
        max_input_gap_seconds=0.6,
    ):
        self.lidar_offset_x = lidar_offset_x
        self.lidar_offset_y = lidar_offset_y
        self.max_input_gap_ns = int(max_input_gap_seconds * 1e9)
        self.position_calculator = PositionMotionCalculator(
            lane_segments,
            velocity_history_seconds,
            acceleration_history_seconds,
            max_input_gap_seconds,
        )
        self.previous_relative_position = None
        self.last_timestamp_ns = None
        self.last_valid_timestamp_ns = None

    def reset(self):
        self.position_calculator.reset()
        self.previous_relative_position = None
        self.last_timestamp_ns = None
        self.last_valid_timestamp_ns = None

    def update(self, timestamp_ns, lidar_points, ego_x, ego_y, ego_yaw):
        """LiDAR 한 프레임과 자차 정보를 받아 모션 피처를 반환합니다."""
        if self.last_timestamp_ns is not None:
            gap = timestamp_ns - self.last_timestamp_ns
            if gap <= 0:
                raise ValueError("timestamp_ns는 이전 입력보다 커야 합니다.")
            if gap > self.max_input_gap_ns:
                self.reset()
        self.last_timestamp_ns = timestamp_ns

        if (
            self.last_valid_timestamp_ns is not None
            and timestamp_ns - self.last_valid_timestamp_ns > self.max_input_gap_ns
        ):
            self.reset()
            self.last_timestamp_ns = timestamp_ns

        target = self._find_front_vehicle(lidar_points)
        if target is None:
            return None
        self.last_valid_timestamp_ns = timestamp_ns

        relative_x = target["x"] + self.lidar_offset_x
        relative_y = target["y"] + self.lidar_offset_y
        cos_yaw = math.cos(ego_yaw)
        sin_yaw = math.sin(ego_yaw)
        position_x = ego_x + cos_yaw * relative_x - sin_yaw * relative_y
        position_y = ego_y + sin_yaw * relative_x + cos_yaw * relative_y

        result = self.position_calculator.update(
            timestamp_ns,
            position_x,
            position_y,
            ego_yaw,
        )
        result.update({
            "relative_x": relative_x,
            "relative_y": relative_y,
            "lidar_point_count": target["point_count"],
        })
        return result

    def _find_front_vehicle(self, points):
        cell_size = 0.75
        cells = {}
        for x, y, z in points:
            if not (3.0 <= x <= 50.0 and -5.0 <= y <= 5.0 and -1.35 <= z <= 0.8):
                continue
            cell = (int(x // cell_size), int(y // cell_size))
            cells.setdefault(cell, []).append((x, y, z))

        visited = set()
        candidates = []
        for start_cell in cells:
            if start_cell in visited:
                continue
            stack = [start_cell]
            visited.add(start_cell)
            cluster = []
            while stack:
                cell = stack.pop()
                cluster.extend(cells[cell])
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        neighbor = (cell[0] + dx, cell[1] + dy)
                        if neighbor in cells and neighbor not in visited:
                            visited.add(neighbor)
                            stack.append(neighbor)
            if len(cluster) < 8:
                continue
            x_values = [point[0] for point in cluster]
            y_values = [point[1] for point in cluster]
            if max(y_values) - min(y_values) <= 4.0 and max(x_values) - min(x_values) <= 8.0:
                candidates.append({
                    "x": statistics.median(x_values),
                    "y": statistics.median(y_values),
                    "point_count": len(cluster),
                })

        if not candidates:
            return None
        if self.previous_relative_position is None:
            target = min(candidates, key=lambda item: item["x"])
        else:
            target = min(
                candidates,
                key=lambda item: math.hypot(
                    item["x"] - self.previous_relative_position[0],
                    item["y"] - self.previous_relative_position[1],
                ),
            )
            movement = math.hypot(
                target["x"] - self.previous_relative_position[0],
                target["y"] - self.previous_relative_position[1],
            )
            if movement > 4.0:
                return None
        self.previous_relative_position = (target["x"], target["y"])
        return target
