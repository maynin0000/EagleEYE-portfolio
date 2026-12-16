"""Radar 인지 — 전방 물체의 거리를 얻는다. 조도와 무관해 야간에 강하다(§3.2).

  RadarDetections ──▶ 유효 검출 추리기 ──▶ 관심영역 ──▶ 근접 병합 ──▶ 프레임 간 추적 ──▶ 맵 좌표 객체

**실측으로 확인된 함정 셋** —

  1. `detections` 는 **길이 180 고정 배열**이고 대부분이 빈 슬롯이다.
     `amplitude` 값은 `+0.0`(빈 슬롯) · `-40.0`(무효 표식) · `+10.0`(실제 탐지)
     셋뿐이며 **`amplitude > 0` 인 것만 유효**하다.
     `if det.amplitude:` 로 거르면 -40.0 이 참이라 무효까지 통과한다.

  2. **`rangerate` 는 실측에서 항상 0 이다.** 이 필드로 상대속도를 받을 수 없다.
     그래서 속도는 프레임 간 추적으로 직접 추정한다.

  3. `position` 은 **센서 기준**이다. 차량 기준으로 쓰려면 장착 위치(3.6 m)를
     더한다. 그렇게 맞추면 참값 `rel_x` 와 중앙 오차 −1.16 m 로 일치한다 —
     레이더가 선행차의 **뒷면**을 맞히므로 음수가 정상이다.

**센서 브리지 주의** — MORAI 의 센서 단위 ROS 브리지는 끊기면 스스로 재접속하지
않는다(실측 10분간 0회). 시뮬레이션을 재시작하면 센서가 새로 만들어지므로 그
전의 Connect 는 무효다. `sim.Stop()`/`Start()` 뒤에는 Sensor Properties 에서
Disconnect → Connect 를 다시 눌러야 데이터가 흐른다.
"""

import math

from .point_tracker import PointTracker
from .track import CLASS_PEDESTRIAN, CLASS_VEHICLE, Track

# 유효 검출 판정. 0.0 은 빈 슬롯, -40.0 은 무효 표식이라 둘 다 걸러야 한다.
MIN_VALID_AMPLITUDE = 0.0


class RadarTracker:

    def __init__(self,
                 mount_xyz=(3.6, 0.0, 0.4),
                 x_range=(0.5, 100.0),
                 y_range=(-12.0, 12.0),
                 merge_dist=2.0,         # 이보다 가까운 검출은 한 물체로 본다 (m)
                 max_objects=16,
                 track_match_dist=4.0,   # 프레임 간 동일 물체 판정 거리 (m)
                 velocity_alpha=0.4,     # 속도 추정 저역통과 계수
                 max_speed=60.0,         # 추정 속도 상한 (m/s). 튀는 값 차단
                 track_hold_sec=0.3,     # 짝을 못 찾은 트랙을 이만큼 기억한다 (아래)
                 ids=None):              # 번호 발급기 — LiDAR 추적과 같이 쓰면 번호가 겹치지 않는다
        self.mount = mount_xyz
        self.x_range = x_range
        self.y_range = y_range
        self.merge_dist = merge_dist
        self.max_objects = max_objects
        # 프레임 간 추적은 LiDAR 와 같은 추적기다(point_tracker.py). 레이더는 예측 없이 직전 위치로 짝짓는다 —
        # 추적기로 옮기기 전과 같은 동작이다(S15P21A205-132).
        # **번호를 쉽게 버리지 않는다** (S15P21A205-204). 기본값 0 일 때는 한 프레임만 놓쳐도
        # 새 번호가 나갔다 — 레이더는 속도의 사실상 유일한 출처라, 번호가 바뀌면 판단 노드가
        # 쫓던 대상을 잃는다(2026-09-18 실측: 대상 보유 96 틱 중 41 틱이 '대상 안 보임').
        # 15 Hz 이므로 0.3 s 는 4~5 프레임이다.
        self.tracker = PointTracker(match_dist=track_match_dist, velocity_alpha=velocity_alpha,
                                    max_speed=max_speed, hold_sec=track_hold_sec, ids=ids)

    # ── 유효 검출 ───────────────────────────────────────────
    @staticmethod
    def _fields(det):
        """ROS 2 메시지와 rosbridge JSON dict 를 같은 모양으로 읽는다.

        ROS 2 네이티브가 이 센서를 발행하지 않아 rosbridge 로도 받기 때문에
        두 표현이 모두 들어온다. 위쪽 로직이 갈라지지 않게 여기서 흡수한다.
        """
        if isinstance(det, dict):
            pos = det.get('position') or {}
            return (pos.get('x', 0.0), pos.get('y', 0.0),
                    det.get('amplitude', 0.0))
        p = det.position
        return (p.x, p.y, det.amplitude)

    def _keep(self, det):
        x, y, amp = self._fields(det)
        return (self.x_range[0] < x < self.x_range[1]
                and self.y_range[0] < y < self.y_range[1]
                and amp > MIN_VALID_AMPLITUDE)

    def merge(self, detections):
        """가까운 검출을 하나로 묶는다. 한 차량이 여러 점으로 잡히기 때문이다.

        반환: [(x, y, 검출 수), ...] — 레이더 좌표계
        """
        kept = [self._fields(d)[:2] for d in detections if self._keep(d)]
        kept.sort(key=lambda xy: xy[0])           # 가까운 것부터

        groups = []
        for px, py in kept:
            for g in groups:
                if math.hypot(px - g['x'], py - g['y']) < self.merge_dist:
                    n = g['n']
                    g['x'] = (g['x'] * n + px) / (n + 1)
                    g['y'] = (g['y'] * n + py) / (n + 1)
                    g['n'] = n + 1
                    break
            else:
                groups.append({'x': px, 'y': py, 'n': 1})

        return [(g['x'], g['y'], g['n']) for g in groups[:self.max_objects]]

    # ── 좌표 변환 · 속도 추정 ───────────────────────────────
    def _to_map(self, groups, ego_x, ego_y, ego_yaw):
        cos_y, sin_y = math.cos(ego_yaw), math.sin(ego_yaw)
        out = []
        for rx, ry, _n in groups:
            vx = rx + self.mount[0]
            vy = ry + self.mount[1]
            out.append((ego_x + vx * cos_y - vy * sin_y,
                        ego_y + vx * sin_y + vy * cos_y))
        return out

    def _estimate_velocity(self, points, now):
        """프레임 간 최근접 매칭으로 절대속도를 추정한다.

        `rangerate` 가 항상 0 이라 이 방법 말고는 속도를 얻을 수 없다.
        새로 나타난 물체는 속도를 0 으로 두고, 다음 프레임부터 채워진다.

        속력만이 아니라 **성분(vx, vy)** 으로 남긴다. 크기만 있으면 앞차가
        다가오는지 멀어지는지 구분할 수 없고, 진행 방향도 낼 수 없다.
        매칭이 처음 붙은 프레임은 여전히 0 이라 confidence 로 구분한다.

        매칭된 물체는 **직전 프레임의 번호를 물려받는다**(요구사항 SIM-03,
        프레임 간 ID 유지). 번호가 매 프레임 새로 붙으면 상위에서 같은 차를
        계속 지켜볼 수 없다.

        직전 트랙 하나는 **새 점 하나에만** 붙는다. 막지 않으면 두 검출이
        같은 트랙에 매칭돼 번호가 중복되고, 상위에서는 한 물체가 순간이동한
        것처럼 보인다.
        """
        return self.tracker.update(points, now)

    def detect(self, detections, ego_x, ego_y, ego_yaw, now):
        """전체 파이프라인. `now` 는 초 단위 시각(속도 추정에 쓴다)."""
        points = self._to_map(self.merge(detections), ego_x, ego_y, ego_yaw)
        tracks = self._estimate_velocity(points, now)
        # 직전 프레임과 매칭된 것만 속도를 신뢰한다. 갓 나타난 물체는
        # 위치만 맞고 속도는 아직 0 이다 — 그걸 숨기지 않는다.
        return [
            Track(x=x, y=y, vx=vx, vy=vy, track_id=tid,
                  classification=CLASS_VEHICLE, source='radar',
                  confidence=0.9 if matched else 0.4)
            for x, y, vx, vy, matched, tid in tracks
        ]


def fuse(radar_objects, lidar_objects, match_dist=3.0, pairs=None, now=None, pair_hold_sec=1.0):
    """Radar + LiDAR 융합.

    같은 위치에 잡힌 것은 Radar 를 남긴다 — 거리 정확도가 높고 조도에 무관하다.
    LiDAR 에만 있는 것은 추가한다. 명세 §3.2 의 "rel_x·rel_vx 는 Radar 우선,
    카메라는 미연관 시 보조" 배분과 같은 취지다.

    **크기와 사람 판정은 LiDAR 것을 옮겨 싣는다**(S15P21A205-162). 레이더는 크기를 주지
    않고 무엇이든 CLASS_VEHICLE 로 준다 — 그대로 두면 짝지어진 물체마다 크기가 사라지고,
    사람이 차로 남는다. 위치 · 속도는 그대로 레이더 값이다.

    **번호는 LiDAR 것을 쓴다.** 레이더 번호는 0.3 s 유지라 0.5~0.8 s 마다 새로 나고 LiDAR 번호는
    수십 초를 산다(2026-09-22 KIAPI 실측 — 앞차 LiDAR #21 이 37.5 s, 레이더 번호는 0.5~0.8 s).
    레이더 번호를 남기면 같은 차가 레이더가 보이는 프레임엔 레이더 번호, 놓친 프레임엔 LiDAR
    번호로 나가 판단 노드가 70 s 동안 대상 번호를 51 번 갈아탔다. `pairs` (레이더 번호 →
    (LiDAR 번호, 마지막 짝 시각)) 를 넘기면 LiDAR 가 한두 프레임 놓쳐도 pair_hold_sec 안에는
    같은 번호를 이어 준다 — 부르는 쪽이 dict 하나를 들고 있으면 된다.
    """
    out = list(radar_objects)
    if pairs is not None and now is not None:
        for key in [k for k, (_, at) in pairs.items() if now - at > pair_hold_sec]:
            del pairs[key]
    paired = set()
    for lo in lidar_objects:
        mate, best = None, match_dist
        for ro in radar_objects:
            d = lo.distance_to(ro)
            if d < best:
                mate, best = ro, d
        if mate is None:
            out.append(lo)
            continue
        if mate.size_height <= 0.0:
            mate.size_long, mate.size_short, mate.size_height = lo.size_long, lo.size_short, lo.size_height
        if lo.classification == CLASS_PEDESTRIAN:
            mate.classification = CLASS_PEDESTRIAN
        # **막 생긴 레이더 트랙은 속도가 0 이다**(추적기가 한 번 짝을 맞춰야 속도가 생긴다 — confidence 0.4).
        # 그대로 내면 LiDAR 번호를 단 앞차가 한 프레임 '멈춘' 것으로 나가 추종 상한이 떨어진다
        # (2026-09-22 KIAPI 실측: 앞차 0.00 m/s 표본이 섞이며 자차가 8 m/s 까지 감속). 그때는 LiDAR 속도를 싣는다.
        if mate.confidence < 0.9 and lo.speed > 0.0:
            mate.vx, mate.vy = lo.vx, lo.vy
        if lo.id and mate.id not in paired:
            if pairs is not None and now is not None:
                pairs[mate.id] = (lo.id, now)
            paired.add(mate.id)
            mate.id = lo.id
    if pairs is not None:
        for ro in radar_objects:
            remembered = pairs.get(ro.id)
            if remembered is not None and ro.id not in paired:
                ro.id = remembered[0]           # LiDAR 가 이번 프레임 놓쳤다 — 기억한 번호를 잇는다
    return out
