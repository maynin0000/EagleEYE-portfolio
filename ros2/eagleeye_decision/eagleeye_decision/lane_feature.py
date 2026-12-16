# -*- coding: utf-8 -*-
"""맵 좌표 트랙 → **차선 기준** 관측값. ROS 없이 돈다 (S15P21A205-205).

이상주행 AI 가 쓰는 7 피처(`ai/README.md`)는 전부 차선 기준인데 `/perception/tracks` 는
맵 좌표만 준다. 그 변환을 **여기서 한 번만** 한다 — 판단 노드가 이미 같은 값을 위험도
판정에 쓰고 있어서(`risk.py`), AI 가 따로 계산하면 같은 트랙을 두 곳이 다르게 본다.

    d              차선 중심에서 옆 거리        LanePoint.lateral
    v_long · v_lat 속도를 차선 축으로 분해      heading 과의 각도
    heading_error  진행 방향 − 차선 방향
    lane_curvature 그 자리 차선 곡률            중심선 세 점

**부호는 AI 계약과 같다 — 차선 진행 방향 기준 왼쪽이 +.** `LanePoint.lateral` 도 왼쪽이 +라
그대로 쓴다. 곡률은 왼쪽으로 굽을 때 + 다.

**모르는 값을 0 으로 내지 않는다.** 링크를 못 찾았으면 `lane_valid=False`, 속도를 못 믿으면
`speed_valid=False` 다 — 0 을 그대로 쓰면 AI 가 "차선 한가운데를 정확히 따라간다" 로 읽는다.
"""

from __future__ import annotations

import collections
import math

# 곡률을 잴 때 중심선에서 앞뒤로 떨어뜨릴 거리 (m). 너무 짧으면 점 간격 노이즈가 그대로 곡률이
# 되고, 너무 길면 짧은 커브를 뭉갠다. 차로 폭(3.5 m)의 서너 배쯤이 무난하다.
CURVATURE_SPAN_M = 12.0

LaneFeature = collections.namedtuple(
    'LaneFeature',
    'track_id lane_id lateral_m speed_long_mps speed_lat_mps heading_error_rad '
    'curvature_1pm left_half_m right_half_m lane_valid speed_valid curvature_valid')


def wrap_pi(angle):
    """−π ~ π 로 접는다."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def curvature(p0, p1, p2):
    """세 점을 지나는 원의 곡률 (1/m). 왼쪽으로 굽으면 +. 일직선이면 0.

    외접원 반지름의 역수다 — 세 점이 이루는 삼각형 넓이 × 2 ÷ 세 변 길이의 곱.
    부호는 벡터곱으로 정한다(왼쪽이 +).
    """
    (x0, y0), (x1, y1), (x2, y2) = p0, p1, p2
    ax, ay = x1 - x0, y1 - y0
    bx, by = x2 - x1, y2 - y1
    cross = ax * by - ay * bx
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    lc = math.hypot(x2 - x0, y2 - y0)
    if la < 1e-6 or lb < 1e-6 or lc < 1e-6:
        return 0.0
    return 2.0 * cross / (la * lb * lc)


def of_track(track_id, x, y, vx, vy, lane, speed_known=True, curve_points=None):
    """트랙 하나 → `LaneFeature`.

    lane — `eagleeye_common.lane_index.LanePoint` 또는 None(링크를 못 찾음).
    curve_points — 곡률을 잴 중심선 세 점 [(x, y)] × 3. 없으면 곡률을 내지 않는다.
    """
    if lane is None:
        return LaneFeature(int(track_id), '', 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           False, False, False)
    speed = math.hypot(vx, vy)
    # 속도가 거의 0 이면 방향이 의미 없다 — heading_error 를 0 으로 두고 speed_valid 로 알린다.
    moving = speed > 1e-3
    course = math.atan2(vy, vx) if moving else float(lane.heading)
    err = wrap_pi(course - float(lane.heading))
    # 차선 축으로 분해 — 앞이 +, 왼쪽이 +.
    v_long = speed * math.cos(err)
    v_lat = speed * math.sin(err)
    kappa, curve_ok = 0.0, False
    if curve_points and len(curve_points) == 3:
        kappa = curvature(*curve_points)
        curve_ok = True
    return LaneFeature(
        track_id=int(track_id),
        lane_id=str(lane.link or ''),
        lateral_m=float(lane.lateral),
        speed_long_mps=float(v_long),
        speed_lat_mps=float(v_lat),
        heading_error_rad=float(err),
        curvature_1pm=float(kappa),
        left_half_m=float(lane.left_half or 0.0),
        right_half_m=float(lane.right_half or 0.0),
        lane_valid=True,
        speed_valid=bool(speed_known and moving),
        curvature_valid=curve_ok)
