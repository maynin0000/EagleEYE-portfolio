"""LiDAR 인지 — 포인트클라우드에서 둘레 물체를 뽑고 프레임 간 번호 · 속도를 붙인다.

참값(`ObjectStatusList`)을 대체하는 지점이다. 이것이 티켓 50 의 목적이다.

  PointCloud2 ──▶ 관심영역 자르기 ──▶ 지면 제거 ──▶ 격자 클러스터링 ──▶ 맵 좌표 객체 ──▶ 프레임 간 추적

**뒤쪽도 본다**(S15P21A205-132). LiDAR 는 360° 로 들어온다(2026-09-15 실측 — 방위 −180~180°, 뒤쪽 점 12,359 / 57,600).
차선 변경 전에 옆 · 뒤 차로 차량을 봐야 해서 관심영역을 앞 60 m · 뒤 40 m 로 둔다. 추적은 레이더와 같은
추적기(point_tracker.py)에 속도 예측을 켜서 쓴다 — 한 프레임이 약 0.2 s 라 달리는 차가 그 사이 4~6 m 움직인다.

스캘레톤 예제는 `sklearn.cluster.DBSCAN` 을 쓰지만 여기서는 **격자 기반 연결요소**로
구현한다. 이유 두 가지 —
  · sklearn 런타임 의존성을 늘리지 않는다
  · DBSCAN 은 O(n log n) 이라도 30 Hz 제어 루프에서 수만 점을 매 프레임 돌리기엔
    무겁다. 격자 라벨링은 O(n) 이고 우리 목적(전방 장애물 유무·거리)에 충분하다

정밀 분류가 필요해지면 이 파일만 DBSCAN 판으로 바꾸면 된다. 밖으로는
`Track` 목록만 나가므로 영향이 없다.
"""

import base64
import collections
import math

import numpy as np

from .point_tracker import PointTracker
from .track import CLASS_OBSTACLE, Track, classify_by_size

# 클러스터 한 덩어리 — 센서 좌표 중심 · 점 개수 · 크기(m).
#
# long_m · short_m 은 **자차 축에 나란한 수평 상자**의 긴 변 · 짧은 변이다. 물체가 어느 쪽을
# 보고 있는지 모르므로 '길이 · 폭' 이라 부르지 않는다.
#
# height_m 은 **지면 위 높이**다. 밑면은 지면 제거로 잘려 나가서 점의 최저 z 로 재면 먼 물체일수록
# 작아진다. 지면은 센서 장착 높이(mount z) 아래로 본다 — ground_z 는 지면 제거 여유를 둔 값이라
# (기본값이면 지상 0.27 m) 그것으로 재면 높이가 그만큼 낮게 나온다. 오르막 · 내리막에서는 자차
# 기울기만큼 오차가 생긴다.
# 크기를 안 재고 만든 3-튜플도 그대로 받는다(기본값 0 = 모른다).
Cluster = collections.namedtuple('Cluster', 'x y points long_m short_m height_m',
                                 defaults=(0.0, 0.0, 0.0))


class LidarClusterer:
    """센서 좌표계 포인트 → 맵 좌표계 객체 목록.

    LiDAR 는 차량 기준 (0.81, 0.00, 1.62) m 에 달려 있다(팀 통일 배치).
    이 오프셋을 반영해 자차 pose 로 회전·평행이동한다.

    **자기 차체는 빼고 본다.** 센서가 지붕 위라 보닛·지붕 점이 센서 바로 앞에
    찍힌다. 관심영역을 센서 기준 x > 0 으로만 자르면 그 점이 그대로 통과해
    전방 0.83 m 짜리 장애물이 된다(2026-09-13 실측). 제어 노드의 ACC 는 그
    거리에서 차량 길이를 빼 −3.8 m 로 보고 목표 속도 0 · 풀브레이크를 건다 —
    차가 0.6 m 가다 멈췄다.
    """

    def __init__(self,
                 mount_xyz=(0.81, 0.0, 1.62),
                 x_range=(-40.0, 60.0),    # 뒤 40 m ~ 앞 60 m — 옆 · 뒤 차로 차량까지 (m)
                 y_range=(-10.0, 10.0),    # 인접 차로까지
                 ground_z=-1.35,           # 마운트 기준 지면 높이. 이보다 낮으면 지면
                 ceiling_z=1.5,            # 육교·표지판 제거
                 cell=0.5,                 # 격자 한 변 (m)
                 min_points=8,             # 이보다 적으면 잡음
                 max_objects=32,
                 # 차체 박스 — **차량 좌표계**(원점 기준). gRPC GetActorState 의
                 # bounding_box 에서 쟀다: 중심이 원점 전방 1.33 m, 반길이 2.33 m,
                 # 반폭 1.08 m → 차체는 전방 −1.00 ~ 3.66 m. 여유 0.2 m 를 둔다.
                 # 레이더 장착 위치(전방 3.6 m)와도 맞는다.
                 ego_box=(-1.2, 3.9, 1.3),   # (뒤 끝, 앞 끝, 반폭) m
                 # 프레임 간 추적 — 짝 거리는 옆 차로 차(약 3.5 m)와 섞이지 않게 그보다 짧게 둔다. 한두 프레임
                 # 빠진 클러스터는 track_hold_sec 동안 번호를 기억한다.
                 track_match_dist=2.5,
                 velocity_alpha=0.4,
                 max_speed=60.0,
                 track_hold_sec=0.5,
                 # 이보다 멀면 크기로 가르지 않는다 (m). VLP-16 은 수직 2° 라 40 m 에서 링 간격이
                 # 1.4 m 다 — 승용차에 한두 줄만 걸려 높이가 실제보다 낮게 나온다.
                 class_range_m=40.0,
                 ids=None):                  # 번호 발급기 — 레이더와 같이 쓰면 번호가 겹치지 않는다
        self.mount = mount_xyz
        self.x_range = x_range
        self.y_range = y_range
        self.ground_z = ground_z
        self.ceiling_z = ceiling_z
        self.cell = cell
        self.min_points = min_points
        self.max_objects = max_objects
        self.ego_box = ego_box
        self.class_range_m = float(class_range_m)
        self.tracker = PointTracker(match_dist=track_match_dist, velocity_alpha=velocity_alpha,
                                    max_speed=max_speed, predict=True, hold_sec=track_hold_sec, ids=ids)

    # ── 전처리 ──────────────────────────────────────────────
    def filter_points(self, pts):
        """관심영역 자르기 + 지면·상단·차체 제거. pts 는 (N,3) 센서 좌표."""
        if pts.size == 0:
            return pts
        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
        # 차체 박스는 차량 좌표로 판정한다. 센서 좌표에 장착 오프셋을 더한다.
        xv = x + self.mount[0]
        yv = y + self.mount[1]
        rear, front, half_w = self.ego_box
        on_body = (xv > rear) & (xv < front) & (np.abs(yv) < half_w)
        keep = (
            (x > self.x_range[0]) & (x < self.x_range[1]) &
            (y > self.y_range[0]) & (y < self.y_range[1]) &
            (z > self.ground_z) & (z < self.ceiling_z) &
            ~on_body
        )
        return pts[keep]

    # ── 클러스터링 ──────────────────────────────────────────
    def cluster(self, pts):
        """격자 라벨링. 같은/이웃 셀에 있는 점을 한 덩어리로 묶는다.

        반환: [Cluster, ...] — 센서 좌표계
        """
        if pts.shape[0] == 0:
            return []

        ij = np.floor(pts[:, :2] / self.cell).astype(np.int64)
        occupied = {}
        for idx, (i, j) in enumerate(ij):
            occupied.setdefault((int(i), int(j)), []).append(idx)

        seen = set()
        clusters = []
        for key in occupied:
            if key in seen:
                continue
            # 8-이웃 연결요소 확장
            stack = [key]
            seen.add(key)
            members = []
            while stack:
                ci, cj = stack.pop()
                members.extend(occupied[(ci, cj)])
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        nb = (ci + di, cj + dj)
                        if nb in occupied and nb not in seen:
                            seen.add(nb)
                            stack.append(nb)
            if len(members) < self.min_points:
                continue
            m = pts[members]
            dx = float(m[:, 0].max() - m[:, 0].min())
            dy = float(m[:, 1].max() - m[:, 1].min())
            clusters.append(Cluster(
                float(m[:, 0].mean()), float(m[:, 1].mean()), len(members),
                max(dx, dy), min(dx, dy), float(m[:, 2].max()) + self.mount[2]))

        # 가까운 것부터. 전방 장애물 판단에는 먼 것이 덜 중요하다
        clusters.sort(key=lambda c: c.x * c.x + c.y * c.y)
        return clusters[:self.max_objects]

    # ── 분류 ────────────────────────────────────────────────
    def classify(self, c):
        """클러스터 크기 → CLASS_* (S15P21A205-162).

        멀면 가르지 않고 CLASS_OBSTACLE 로 둔다 — 크기를 재기 전과 같은 값이라
        받는 쪽 거동이 바뀌지 않는다. 카메라 분류가 붙으면 이 값을 덮어쓴다.
        """
        if math.hypot(c.x, c.y) > self.class_range_m:
            return CLASS_OBSTACLE
        return classify_by_size(c.long_m, c.short_m, c.height_m)

    # ── 좌표 변환 ───────────────────────────────────────────
    def to_map(self, clusters, ego_x, ego_y, ego_yaw):
        """센서 좌표 클러스터 → 맵 좌표 `Track` 목록."""
        cos_y, sin_y = math.cos(ego_yaw), math.sin(ego_yaw)
        out = []
        for item in clusters:
            c = item if isinstance(item, Cluster) else Cluster(*item)
            sx, sy, n = c.x, c.y, c.points
            # 센서 마운트 오프셋을 더한 뒤 자차 자세로 회전
            vx = sx + self.mount[0]
            vy = sy + self.mount[1]
            # 속도는 비워 둔다. 한 프레임만으로는 알 수 없다 — 0 으로 채우는
            # 것이 아니라 "모른다" 는 뜻이고, confidence 가 그걸 드러낸다.
            #
            # confidence 는 최소 클러스터 크기 대비 점 개수다. 임계값을 겨우
            # 넘긴 클러스터(노이즈일 수 있다)와 수백 점이 잡힌 클러스터를
            # 같은 값으로 내보내면 받는 쪽이 구분할 방법이 없다. 이 비율이
            # 물리적 확률은 아니고 **상대적 순위**로만 쓸 수 있다.
            out.append(Track(
                x=ego_x + vx * cos_y - vy * sin_y,
                y=ego_y + vx * sin_y + vy * cos_y,
                classification=self.classify(c),
                source='lidar',
                confidence=min(1.0, n / (self.min_points * 4.0)),
                size_long=c.long_m, size_short=c.short_m, size_height=c.height_m))
        return out

    def detect(self, pts, ego_x, ego_y, ego_yaw, now=None):
        """전체 파이프라인. pts 는 (N,3) numpy 배열(센서 좌표).

        now(초, 프레임 헤더 시각)를 주면 프레임 간 추적으로 번호 · 속도를 붙인다. 갓 나타난 클러스터는 속도를
        모르므로 신뢰도를 반으로 낸다. now 가 없으면 번호 0 · 속도 0 이다(한 프레임만 보는 결과).
        """
        tracks = self.to_map(self.cluster(self.filter_points(pts)), ego_x, ego_y, ego_yaw)
        if now is None:
            return tracks
        for track, (_, _, vx, vy, matched, number) in zip(
                tracks, self.tracker.update([(t.x, t.y) for t in tracks], now)):
            track.vx, track.vy, track.id = vx, vy, number
            if not matched:
                track.confidence *= 0.5
        return tracks


_DTYPE = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16,
          5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}


_EMPTY = np.empty((0, 3), dtype=np.float32)


def _unpack_xyz(offsets, raw, point_step, stride):
    """(이름→(오프셋, 타입코드)) · 원시 바이트 → (N,3) numpy.

    PointCloud2 는 전송 경로와 무관하게 같은 바이트 배치다. 해석식을 하나만
    두고, 필드 표를 뽑는 부분만 경로별로 다르게 받는다.
    """
    if not {'x', 'y', 'z'} <= offsets.keys() or not raw or point_step <= 0:
        return _EMPTY

    buf = np.frombuffer(raw, dtype=np.uint8)
    buf = buf[:(len(buf) // point_step) * point_step].reshape(-1, point_step)
    if stride > 1:
        buf = buf[::stride]

    def field(name):
        off, code = offsets[name]
        dt = _DTYPE.get(code, np.float32)
        w = np.dtype(dt).itemsize
        return buf[:, off:off + w].copy().view(dt).reshape(-1).astype(np.float32)

    pts = np.stack([field('x'), field('y'), field('z')], axis=1)
    return pts[np.isfinite(pts).all(axis=1)]


def pointcloud2_json_to_xyz(msg, stride=1):
    """rosbridge JSON 의 `sensor_msgs/PointCloud2` → (N,3) numpy.

    rosbridge 는 `data` 를 base64 문자열로 준다.
    """
    offsets = {f['name']: (int(f['offset']), f.get('datatype', 7))
               for f in (msg.get('fields') or [])}
    raw = msg.get('data')
    if isinstance(raw, str):
        raw = base64.b64decode(raw)
    return _unpack_xyz(offsets, raw, int(msg.get('point_step') or 0), stride)


def pointcloud2_to_xyz(msg, stride=1):
    """ROS 2 `sensor_msgs/PointCloud2` 메시지 → (N,3) numpy.

    센서 브리지가 재발행한 토픽을 구독할 때 쓴다. 같은 바이트를 같은 식으로
    푼다 — JSON 경로와 결과가 달라지면 모니터에서 본 값과 제어 노드가 쓰는
    값이 어긋나므로 해석은 `_unpack_xyz` 하나로 묶어 둔다.
    """
    offsets = {f.name: (int(f.offset), f.datatype) for f in msg.fields}
    return _unpack_xyz(offsets, bytes(msg.data), int(msg.point_step), stride)
