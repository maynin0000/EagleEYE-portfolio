"""종·횡 속도 계산 파일들이 함께 사용하는 간단한 함수 모음입니다."""

import json
import math
import struct


def read_json(path):
    """JSON 파일을 읽습니다."""
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def save_json(path, data):
    """JSON 파일을 UTF-8 형식으로 저장합니다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as file:
        json.dump(data, file, ensure_ascii=False, indent=2)


def read_binary_packets(path):
    """수집된 bin 파일에서 timestamp와 payload를 하나씩 읽습니다."""
    packets = []
    with open(path, "rb") as file:
        while True:
            header = file.read(12)
            if not header:
                break
            if len(header) != 12:
                raise ValueError("패킷 헤더가 잘렸습니다: " + str(path))

            payload_length, timestamp_ns = struct.unpack("<IQ", header)
            payload = file.read(payload_length)
            if len(payload) != payload_length:
                raise ValueError("패킷 데이터가 잘렸습니다: " + str(path))
            packets.append((timestamp_ns, payload))
    return packets


def kmph_to_mps(speed_kmph):
    """km/h를 m/s로 변환합니다."""
    return speed_kmph / 3.6


def make_lane_segments(link_data):
    """MGeo 링크의 점들을 차선 선분 목록으로 바꿉니다."""
    segments = []
    for link in link_data:
        points = link.get("points", [])
        for index in range(len(points) - 1):
            start = points[index]
            end = points[index + 1]
            dx = float(end[0]) - float(start[0])
            dy = float(end[1]) - float(start[1])
            length = math.hypot(dx, dy)
            if length == 0:
                continue
            segments.append(
                {
                    "link_id": str(link["idx"]),
                    "start_x": float(start[0]),
                    "start_y": float(start[1]),
                    "dx": dx,
                    "dy": dy,
                    "length": length,
                }
            )
    return segments


def find_lane(position_x, position_y, segments, heading_deg=None):
    """차량에서 가장 가까운 차선과 차선 진행방향을 찾습니다."""
    nearest = None
    nearest_distance = float("inf")

    for segment in segments:
        dx = segment["dx"]
        dy = segment["dy"]
        length_squared = segment["length"] ** 2
        relative_x = position_x - segment["start_x"]
        relative_y = position_y - segment["start_y"]
        ratio = (relative_x * dx + relative_y * dy) / length_squared
        ratio = max(0.0, min(1.0, ratio))

        projected_x = segment["start_x"] + ratio * dx
        projected_y = segment["start_y"] + ratio * dy
        distance = math.hypot(position_x - projected_x, position_y - projected_y)

        if distance < nearest_distance:
            nearest = segment
            nearest_distance = distance

    if nearest is None:
        raise ValueError("사용할 수 있는 MGeo 차선이 없습니다")

    tangent_x = nearest["dx"] / nearest["length"]
    tangent_y = nearest["dy"] / nearest["length"]

    # MGeo 점 순서가 실제 주행방향과 반대라면 접선 방향을 뒤집습니다.
    if heading_deg is not None:
        heading_rad = math.radians(heading_deg)
        heading_x = math.cos(heading_rad)
        heading_y = math.sin(heading_rad)
        if tangent_x * heading_x + tangent_y * heading_y < 0:
            tangent_x = -tangent_x
            tangent_y = -tangent_y

    return {
        "link_id": nearest["link_id"],
        "tangent_x": tangent_x,
        "tangent_y": tangent_y,
        "distance_m": nearest_distance,
    }


def calculate_long_lat_velocity(velocity_x, velocity_y, lane):
    """지도 속도를 차선 기준 종속도와 횡속도로 계산합니다."""
    tangent_x = lane["tangent_x"]
    tangent_y = lane["tangent_y"]

    # 차선 접선 방향 성분입니다.
    v_long = velocity_x * tangent_x + velocity_y * tangent_y

    # 차선 진행방향의 왼쪽을 양수로 사용합니다.
    v_lat = -velocity_x * tangent_y + velocity_y * tangent_x
    return v_long, v_lat


def wrap_angle(angle):
    """각도를 -pi 이상 pi 미만 범위로 맞춥니다."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def interpolate(samples, timestamp_ns, value_names, angle_name=None):
    """두 센서 샘플 사이 값을 선형 보간합니다."""
    if not samples or timestamp_ns < samples[0]["timestamp_ns"]:
        return None
    if timestamp_ns > samples[-1]["timestamp_ns"]:
        return None

    for index in range(1, len(samples)):
        right = samples[index]
        if right["timestamp_ns"] < timestamp_ns:
            continue

        left = samples[index - 1]
        time_range = right["timestamp_ns"] - left["timestamp_ns"]
        if time_range == 0:
            return {name: left[name] for name in value_names}
        ratio = (timestamp_ns - left["timestamp_ns"]) / time_range
        result = {}
        for name in value_names:
            if name == angle_name:
                difference = wrap_angle(right[name] - left[name])
                result[name] = wrap_angle(left[name] + ratio * difference)
            else:
                result[name] = left[name] + ratio * (right[name] - left[name])
        return result
    return None


def wgs84_to_utm(lat_deg, lon_deg, zone=52):
    """WGS84 위경도를 북반구 UTM 좌표로 변환합니다."""
    semi_major = 6378137.0
    flattening = 1.0 / 298.257223563
    eccentricity = flattening * (2.0 - flattening)
    second_eccentricity = eccentricity / (1.0 - eccentricity)
    scale = 0.9996
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    central_lon = math.radians((zone - 1) * 6 - 177)

    radius = semi_major / math.sqrt(1.0 - eccentricity * math.sin(lat) ** 2)
    tangent = math.tan(lat) ** 2
    c_value = second_eccentricity * math.cos(lat) ** 2
    a_value = math.cos(lat) * (lon - central_lon)
    meridian = semi_major * (
        (1 - eccentricity / 4 - 3 * eccentricity**2 / 64 - 5 * eccentricity**3 / 256) * lat
        - (3 * eccentricity / 8 + 3 * eccentricity**2 / 32 + 45 * eccentricity**3 / 1024)
        * math.sin(2 * lat)
        + (15 * eccentricity**2 / 256 + 45 * eccentricity**3 / 1024) * math.sin(4 * lat)
        - 35 * eccentricity**3 / 3072 * math.sin(6 * lat)
    )

    easting = scale * radius * (
        a_value
        + (1 - tangent + c_value) * a_value**3 / 6
        + (5 - 18 * tangent + tangent**2 + 72 * c_value - 58 * second_eccentricity)
        * a_value**5
        / 120
    ) + 500000.0
    northing = scale * (
        meridian
        + radius
        * math.tan(lat)
        * (
            a_value**2 / 2
            + (5 - tangent + 9 * c_value + 4 * c_value**2) * a_value**4 / 24
            + (61 - 58 * tangent + tangent**2 + 600 * c_value - 330 * second_eccentricity)
            * a_value**6
            / 720
        )
    )
    return easting, northing
