"""저장된 센서 데이터를 실시간 모션 피처 계산기에 순서대로 입력하는 어댑터입니다."""

import math
import struct
import sys
from pathlib import Path

FEATURE_DIR = Path(__file__).parents[1]
AI_SRC = FEATURE_DIR.parent / "src"
sys.path.insert(0, str(FEATURE_DIR))
sys.path.insert(0, str(AI_SRC))

from eagleeye_ai.fusion_mapping import TimestampedSample, causal_latest, decode_vlp16_timestamp_ns

from runtime.velocity_acceleration_calculator import MotionFeatureCalculator
from runtime.velocity_acceleration_utils import (
    interpolate,
    make_lane_segments,
    read_binary_packets,
    read_json,
    wgs84_to_utm,
    wrap_angle,
)


DATA_DIR = FEATURE_DIR / "sample_data"
LIDAR_VERTICAL_ANGLES = [-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15]


def nmea_to_degrees(value, direction):
    number = float(value)
    degrees = int(number // 100)
    result = degrees + (number - degrees * 100) / 60.0
    return -result if direction in ("S", "W") else result


def load_gps(map_origin):
    samples = []
    for timestamp_ns, payload in read_binary_packets(DATA_DIR / "ego" / "gps-2.bin"):
        text = payload.decode("ascii").strip()
        if not text.startswith("$GPGGA"):
            continue
        values = text.split(",")
        if not values[2] or not values[4] or values[6] == "0":
            continue
        latitude = nmea_to_degrees(values[2], values[3])
        longitude = nmea_to_degrees(values[4], values[5])
        utm_x, utm_y = wgs84_to_utm(latitude, longitude)
        samples.append({
            "timestamp_ns": timestamp_ns,
            "x": utm_x - map_origin[0],
            "y": utm_y - map_origin[1],
        })
    return samples


def load_imu():
    samples = []
    for timestamp_ns, payload in read_binary_packets(DATA_DIR / "ego" / "imu-3.bin"):
        if not payload.startswith(b"#IMUData$") or len(payload) != 115:
            continue
        values = struct.unpack_from("<II10d", payload, 25)
        qx, qy, qz, qw = values[2:6]
        roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
        samples.append({"timestamp_ns": timestamp_ns, "yaw": wrap_angle(math.pi - roll)})
    return samples


def decode_lidar_points(payload):
    """Velodyne 패킷 하나를 차량 기준 (x, y, z) 점 목록으로 바꿉니다."""
    points = []
    if len(payload) != 1206:
        return points
    for block_index in range(12):
        block_start = block_index * 100
        azimuth_raw = struct.unpack_from("<H", payload, block_start + 2)[0]
        azimuth = math.radians(azimuth_raw / 100.0)
        for channel_index in range(32):
            point_start = block_start + 4 + channel_index * 3
            distance_raw = struct.unpack_from("<H", payload, point_start)[0]
            if distance_raw == 0:
                continue
            distance = distance_raw * 0.002
            vertical = math.radians(LIDAR_VERTICAL_ANGLES[channel_index % 16])
            horizontal = distance * math.cos(vertical)
            points.append((
                horizontal * math.cos(azimuth),
                -horizontal * math.sin(azimuth),
                distance * math.sin(vertical),
            ))
    return points


def iter_lidar_frame_records():
    """Keep acquisition, first packet receive, and completed-frame receive separately."""
    frame_acquisition_ns = None
    first_received_ns = None
    completed_received_ns = None
    frame_points = []
    path = DATA_DIR / "target_measurements" / "lidar3d-1.bin"
    for received_at_ns, payload in read_binary_packets(path):
        acquisition_time_ns = decode_vlp16_timestamp_ns(payload, received_at_ns)
        if frame_acquisition_ns is not None and acquisition_time_ns < frame_acquisition_ns:
            raise ValueError("LiDAR acquisition timestamps must be monotonically increasing")
        if frame_acquisition_ns is not None and acquisition_time_ns != frame_acquisition_ns:
            yield frame_acquisition_ns, first_received_ns, completed_received_ns, frame_points
            frame_points = []
            first_received_ns = None
        if first_received_ns is None:
            first_received_ns = received_at_ns
        completed_received_ns = received_at_ns
        frame_acquisition_ns = acquisition_time_ns
        frame_points.extend(decode_lidar_points(payload))
    if frame_acquisition_ns is not None:
        yield frame_acquisition_ns, first_received_ns, completed_received_ns, frame_points


def iter_lidar_frames():
    """Legacy host-receive replay; preserve its original first-packet convention."""
    for _, first_received_ns, _, points in iter_lidar_frame_records():
        yield first_received_ns, points


def find_sensor_offset(sensor_data, list_name, sensor_id):
    for sensor in sensor_data[list_name]:
        current_id = sensor.get("m_SensorUniqueID", sensor.get("UniqueID"))
        if int(current_id) == sensor_id:
            position = sensor.get("pos", sensor.get("location"))
            return float(position["x"]), float(position["y"])
    raise ValueError("센서 설정을 찾을 수 없습니다: " + list_name)


def calculate_lidar_motion_samples(*, time_policy="legacy"):
    """기록 파일을 프레임처럼 입력하여 속도와 가속도를 함께 계산합니다."""
    if time_policy not in {"causal", "legacy"}:
        raise ValueError("time_policy must be causal or legacy")
    global_info = read_json(DATA_DIR / "context" / "mgeo" / "global_info.json")
    map_origin = global_info["local_origin_in_global"][:2]
    sensor_data = read_json(DATA_DIR / "context" / "sensors.json")
    lane_segments = make_lane_segments(
        read_json(DATA_DIR / "context" / "mgeo" / "link_set.json")
    )
    lidar_offset = find_sensor_offset(sensor_data, "Lidar3DList", 1)
    gps_offset = find_sensor_offset(sensor_data, "GPSList", 2)
    gps_samples = load_gps(map_origin)
    imu_samples = load_imu()
    calculator = MotionFeatureCalculator(
        lane_segments,
        lidar_offset_x=lidar_offset[0],
        lidar_offset_y=lidar_offset[1],
    )

    results = []
    if time_policy == "causal":
        gps_clock = tuple(TimestampedSample(
            row["timestamp_ns"], row, row["timestamp_ns"], "host_receive",
        ) for row in gps_samples)
        imu_clock = tuple(TimestampedSample(
            row["timestamp_ns"], row, row["timestamp_ns"], "host_receive",
        ) for row in imu_samples)
        frames = (
            (acquisition_ns, completed_ns, points)
            for acquisition_ns, _, completed_ns, points in iter_lidar_frame_records()
        )
    else:
        frames = ((received_ns, received_ns, points) for received_ns, points in iter_lidar_frames())
    for timestamp_ns, cutoff_ns, lidar_points in frames:
        if time_policy == "causal":
            gps_sample, _ = causal_latest(
                gps_clock, cutoff_ns, cutoff_ns, 200_000_000, timestamp_basis="host_receive",
            )
            imu_sample, _ = causal_latest(
                imu_clock, cutoff_ns, cutoff_ns, 100_000_000, timestamp_basis="host_receive",
            )
            gps = gps_sample.value if gps_sample is not None else None
            imu = imu_sample.value if imu_sample is not None else None
        else:
            gps = interpolate(gps_samples, timestamp_ns, ["x", "y"])
            imu = interpolate(imu_samples, timestamp_ns, ["yaw"], angle_name="yaw")
        if gps is None or imu is None:
            continue
        yaw = imu["yaw"]
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        ego_x = gps["x"] - (cos_yaw * gps_offset[0] - sin_yaw * gps_offset[1])
        ego_y = gps["y"] - (sin_yaw * gps_offset[0] + cos_yaw * gps_offset[1])
        result = calculator.update(timestamp_ns, lidar_points, ego_x, ego_y, yaw)
        if result is not None:
            result["ego_heading_rad"] = yaw
            results.append(result)
    return results


def main():
    results = calculate_lidar_motion_samples()
    velocity_count = sum(item["v_long"] is not None for item in results)
    acceleration_count = sum(item["a_long"] is not None for item in results)
    print(f"차량 위치 {len(results)}개, 속도 {velocity_count}개, 가속도 {acceleration_count}개 계산")


if __name__ == "__main__":
    main()
