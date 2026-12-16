"""LidarClusterer — 관심영역 · 지면 · 차체 제거 · 격자 클러스터링 · 맵 변환 · PointCloud2 바이트 해석."""

import math

import numpy as np
import pytest

from eagleeye_perception.perception.lidar_cluster import (LidarClusterer, _unpack_xyz,
                                                           pointcloud2_json_to_xyz)
from eagleeye_perception.perception.track import (CLASS_OBSTACLE, CLASS_PEDESTRIAN, CLASS_VEHICLE,
                                                  classify_by_size)


def blob(cx, cy, n, z=-0.5, spread=0.2):
    """(cx, cy) 둘레 spread 안에 n 점 — 격자 한 칸(0.5 m) 안에 든다."""
    angles = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    return np.stack([cx + spread * np.cos(angles), cy + spread * np.sin(angles),
                     np.full(n, z)], axis=1).astype(np.float32)


def test_filter_drops_ground_ceiling_roi_and_ego_body():
    c = LidarClusterer()
    pts = np.array([
        [10.0, 0.0, -0.5],      # 남는다
        [10.0, 0.0, -1.4],      # 지면(ground_z -1.35 아래)
        [10.0, 0.0, 2.0],       # 육교(ceiling_z 1.5 위)
        [10.0, 12.0, -0.5],     # 옆 차로 밖(y_range ±10)
        [-1.0, 0.0, -0.5],      # 차체 — 센서 뒤 1 m 는 차량 좌표 −0.19 m 라 차체 박스 안이다
        [-20.0, 0.0, -0.5],     # 뒤 20 m — 남는다(x_range −40 부터)
        [-45.0, 0.0, -0.5],     # 뒤 45 m — x_range −40 밖
        [1.0, 0.0, -0.5],       # 차체 — 센서 앞 1 m 는 차량 좌표 1.81 m 라 보닛이다
        [70.0, 0.0, -0.5],      # 너무 멀다(x_range 60)
    ], dtype=np.float32)
    kept = c.filter_points(pts)
    assert kept.tolist() == [[10.0, 0.0, -0.5], [-20.0, 0.0, -0.5]]
    assert c.filter_points(np.empty((0, 3), dtype=np.float32)).size == 0


def test_cluster_groups_neighbouring_cells_and_sorts_by_distance():
    c = LidarClusterer(min_points=8)
    pts = np.concatenate([blob(20.0, 5.0, 12), blob(10.0, 0.0, 10), blob(30.0, 0.0, 3)])
    clusters = c.cluster(pts)
    # 3 점짜리는 잡음. 가까운 것부터
    assert [(round(c.x), round(c.y), c.points) for c in clusters] == [(10, 0, 10), (20, 5, 12)]


def test_to_map_rotates_by_ego_yaw_and_adds_mount():
    c = LidarClusterer(mount_xyz=(0.81, 0.0, 1.62), min_points=8)
    tracks = c.to_map([(10.0, 0.0, 16)], ego_x=100.0, ego_y=200.0, ego_yaw=math.pi / 2)
    t = tracks[0]
    # 센서 앞 10 m = 차량 앞 10.81 m, 차가 북쪽(yaw 90°)을 보므로 맵 y 로 간다
    assert (t.x, t.y) == pytest.approx((100.0, 210.81), abs=1e-6)
    assert t.classification == CLASS_OBSTACLE and t.source == 'lidar' and t.id == 0
    assert t.confidence == pytest.approx(16 / 32)     # 점 수 ÷ (min_points × 4), 32 점에서 1.0
    assert c.to_map([(10.0, 0.0, 200)], 0.0, 0.0, 0.0)[0].confidence == 1.0


def test_detect_end_to_end():
    c = LidarClusterer()
    pts = np.concatenate([blob(15.0, -2.0, 20), blob(1.0, 0.0, 20)])   # 뒤쪽 덩어리는 차체
    tracks = c.detect(pts, 0.0, 0.0, 0.0)
    assert len(tracks) == 1
    assert (tracks[0].x, tracks[0].y) == pytest.approx((15.81, -2.0), abs=1e-3)


def test_detect_with_time_tracks_numbers_and_velocity_front_and_rear():
    c = LidarClusterer(velocity_alpha=1.0)
    first = c.detect(blob(15.0, 3.0, 20), 0.0, 0.0, 0.0, now=0.0)
    # 갓 나타난 클러스터 — 번호 1 · 속도 0 · 신뢰도 반
    assert [t.id for t in first] == [1] and first[0].confidence == pytest.approx(0.5 * 20 / 32)
    second = c.detect(blob(16.0, 3.0, 20), 0.0, 0.0, 0.0, now=0.2)     # 0.2 s 에 1 m — 5 m/s
    assert second[0].id == 1 and second[0].vx == pytest.approx(5.0, abs=0.05)
    assert second[0].confidence == pytest.approx(20 / 32)
    both = c.detect(np.concatenate([blob(16.0, 3.0, 20), blob(-15.0, -3.5, 20)]), 0.0, 0.0, 0.0, now=0.4)
    assert sorted(t.id for t in both) == [1, 2]
    rear = next(t for t in both if t.id == 2)
    assert (rear.x, rear.y) == pytest.approx((-15.0 + 0.81, -3.5), abs=1e-3)


def test_radar_and_lidar_share_numbers():
    from eagleeye_perception.perception.point_tracker import IdAllocator
    from eagleeye_perception.perception.radar_tracker import RadarTracker

    ids = IdAllocator()
    radar = RadarTracker(ids=ids)
    lidar = LidarClusterer(ids=ids)
    r = radar.detect([{'position': {'x': 20.0, 'y': 0.0}, 'amplitude': 10.0}], 0.0, 0.0, 0.0, now=0.0)
    lo = lidar.detect(blob(-10.0, 3.5, 20), 0.0, 0.0, 0.0, now=0.0)
    assert (r[0].id, lo[0].id) == (1, 2)


def _cloud(points, stride_bytes=16):
    """x · y · z · intensity float32 로 채운 PointCloud2 바이트."""
    arr = np.zeros(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('i', '<f4')])
    for k, (x, y, z) in enumerate(points):
        arr[k] = (x, y, z, 1.0)
    assert arr.dtype.itemsize == stride_bytes
    return arr.tobytes()


def test_unpack_xyz_reads_fields_by_offset_with_stride_and_drops_nan():
    raw = _cloud([(1, 2, 3), (4, 5, 6), (float('nan'), 0, 0), (7, 8, 9)])
    offsets = {'x': (0, 7), 'y': (4, 7), 'z': (8, 7)}
    assert _unpack_xyz(offsets, raw, 16, stride=1).tolist() == [[1, 2, 3], [4, 5, 6], [7, 8, 9]]
    assert _unpack_xyz(offsets, raw, 16, stride=2).tolist() == [[1, 2, 3]]   # 0 · 2 번 — 2 번은 NaN
    assert _unpack_xyz({'x': (0, 7)}, raw, 16, 1).size == 0                  # 필드가 모자라면 빈 배열
    assert _unpack_xyz(offsets, b'', 16, 1).size == 0


def test_json_cloud_decodes_base64():
    import base64
    raw = _cloud([(1, 2, 3), (4, 5, 6)])
    msg = {'fields': [{'name': 'x', 'offset': 0, 'datatype': 7}, {'name': 'y', 'offset': 4},
                      {'name': 'z', 'offset': 8}, {'name': 'intensity', 'offset': 12}],
           'point_step': 16, 'data': base64.b64encode(raw).decode()}
    assert pointcloud2_json_to_xyz(msg).tolist() == [[1, 2, 3], [4, 5, 6]]


# ── 크기 · 분류 (S15P21A205-162) ────────────────────────────


def box(cx, cy, long_m, short_m, top_z, n=40):
    """(cx, cy) 에 long_m × short_m 짜리 덩어리. top_z 는 센서 기준 윗면 높이."""
    xs = np.linspace(cx - long_m / 2, cx + long_m / 2, n)
    ys = np.linspace(cy - short_m / 2, cy + short_m / 2, n)
    pts = [[x, y, z] for x in xs for y in ys for z in (top_z, top_z - 0.3)]
    return np.array(pts, dtype=np.float32)


def test_cluster_measures_size_from_ground():
    c = LidarClusterer(min_points=8)
    # 윗면이 센서(지상 1.62 m) 기준 −0.2 m — 지면 위로 1.42 m 다
    clusters = c.cluster(box(15.0, 0.0, 4.5, 1.8, top_z=-0.2))
    assert len(clusters) == 1
    got = clusters[0]
    assert (got.long_m, got.short_m) == pytest.approx((4.5, 1.8), abs=0.05)
    assert got.height_m == pytest.approx(1.42, abs=0.01)
    # 지면 제거 평면(ground_z, 지상 0.27 m)에서 재면 1.15 m 로 낮게 나온다 — 그 값이 아니다
    assert got.height_m > (-0.2) - c.ground_z


def test_classify_by_size_tells_person_from_car():
    # 사람 — 어느 쪽에서 봐도 수평 1 m 안, 높이가 넓이보다 크다
    assert classify_by_size(0.7, 0.5, 1.7) == CLASS_PEDESTRIAN
    # 승용차 — 옆에서 본 것과 바로 뒤에서 본 것 모두 차량이어야 한다
    assert classify_by_size(4.5, 1.8, 1.4) == CLASS_VEHICLE
    assert classify_by_size(1.8, 1.2, 1.4) == CLASS_VEHICLE
    # 가드레일 · 벽 — 너무 길다
    assert classify_by_size(12.0, 0.4, 1.0) == CLASS_OBSTACLE
    # 낮은 연석 · 라바콘 — 사람이라기엔 낮다
    assert classify_by_size(0.5, 0.5, 0.6) == CLASS_OBSTACLE
    # 누워 있는 긴 물체 — 폭이 좁아도 높이가 낮으면 사람이 아니다
    assert classify_by_size(1.0, 0.9, 0.5) == CLASS_OBSTACLE
    # 가로등 · 표지판 기둥 — 사람과 높이가 겹치지만 너무 가늘다. 잘못 올리면 ACC 가 급감속한다
    assert classify_by_size(0.2, 0.15, 1.8) == CLASS_OBSTACLE
    # 크기를 못 쟀다 — 재기 전과 같은 값
    assert classify_by_size(0.0, 0.0, 0.0) == CLASS_OBSTACLE


def test_far_clusters_are_not_classified():
    c = LidarClusterer(min_points=8, class_range_m=40.0)
    near = c.to_map(c.cluster(box(20.0, 0.0, 0.7, 0.6, top_z=0.08)), 0.0, 0.0, 0.0)
    far = c.to_map(c.cluster(box(50.0, 0.0, 0.7, 0.6, top_z=0.08)), 0.0, 0.0, 0.0)
    assert near[0].classification == CLASS_PEDESTRIAN
    # 멀면 점이 성겨 크기를 믿을 수 없다 — 가르지 않는다. 크기는 그대로 싣는다
    assert far[0].classification == CLASS_OBSTACLE
    assert far[0].size_height == pytest.approx(1.7, abs=0.05)


def test_to_map_carries_size_and_accepts_old_tuples():
    c = LidarClusterer(min_points=8)
    t = c.to_map(c.cluster(box(15.0, 0.0, 4.5, 1.8, top_z=-0.2)), 0.0, 0.0, 0.0)[0]
    assert (t.size_long, t.size_short) == pytest.approx((4.5, 1.8), abs=0.05)
    assert t.classification == CLASS_VEHICLE
    # 크기 없이 만든 3-튜플도 그대로 받는다 — 0 은 "모른다"
    old = c.to_map([(10.0, 0.0, 16)], 0.0, 0.0, 0.0)[0]
    assert (old.size_long, old.size_short, old.size_height) == (0.0, 0.0, 0.0)
    assert old.classification == CLASS_OBSTACLE


def test_fuse_moves_lidar_size_and_person_onto_radar_track():
    from eagleeye_perception.perception.radar_tracker import fuse
    from eagleeye_perception.perception.track import Track

    radar = Track(20.0, 0.0, classification=CLASS_VEHICLE, source='radar')
    person = Track(20.5, 0.0, classification=CLASS_PEDESTRIAN, source='lidar',
                   size_long=0.7, size_short=0.5, size_height=1.7)
    alone = Track(40.0, 3.5, classification=CLASS_OBSTACLE, source='lidar',
                  size_long=2.0, size_short=1.0, size_height=1.0)
    out = fuse([radar], [person, alone])
    # 짝지어진 레이더 트랙이 크기와 사람 판정을 물려받는다. 위치는 레이더 값 그대로다
    assert out[0] is radar and radar.x == 20.0
    assert radar.classification == CLASS_PEDESTRIAN
    assert (radar.size_long, radar.size_height) == (0.7, 1.7)
    # LiDAR 에만 있는 것은 그대로 더한다
    assert out[1] is alone and len(out) == 2
