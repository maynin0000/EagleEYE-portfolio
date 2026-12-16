"""조향 Pure Pursuit — vendor 것을 대신 쓴다 (S15P21A205-252).

`vendor/admodule/pure_pursuit.py` 는 MORAI 원본 그대로 두는 것이 리포 규칙이라 고치지
않는다. 여기서 같은 인터페이스(생성 인자 · `path` · `vehicle_state` · `calculate_steering_angle`)로
대신하고, 원본의 두 가지를 바꾼다.

1. **목표점을 선분 위에서 보간한다.** 원본은 '앞보기 거리 lfd 이상인 첫 경로점'을 목표로 삼는다.
   경로점 간격이 0.5 m 라 목표점이 최대 0.5 m 씩 건너뛰고, 그만큼 조향이 계단처럼 튄다. lfd 가
   하한 2 m 에 걸리는 저속에서는 그 0.5 m 가 lfd 의 25 % 다 — 2026-09-28 상암 sc_test6 에서 3~6 m/s 로
   ACC 를 따라가는 동안 조향이 +15° · −13° · +19° 로 뒤집히며 사행했다(v ≥ 7 m/s 는 평균 1° 미만).
   여기서는 거리가 lfd 를 넘어가는 선분을 찾아 반경 lfd 원과의 교점을 목표로 쓴다.

2. **지역 경로가 lfd 보다 짧으면 앞쪽 끝점을 본다.** 원본은 lfd 이상인 점이 없으면 조향 0 을 낸다 —
   경로 끝이나 곡선에서 곧게 튀어 나간다. 끝점까지의 실제 거리로 꺾는다.

앞쪽 첫 점부터 이미 lfd 밖이면(경로에서 멀리 벗어났을 때 — 복귀 RETURN) 원본처럼 그 점을 향하되
분모도 원본처럼 lfd 를 쓴다. 복귀 합류 동작은 바꾸지 않는다.
"""

import math

import numpy as np

from ..vendor.admodule.vehicle_state import VehicleState


class PurePursuit:
    """vendor PurePursuit 와 같은 자리에 끼운다. 생성 인자 이름도 같다."""

    def __init__(self, lfd_gain, wheelbase, min_lfd, max_lfd):
        self.lfd_gain = lfd_gain
        self.wheelbase = wheelbase
        self.min_lfd = min_lfd
        self.max_lfd = max_lfd
        self.path = []
        self.vehicle_state = VehicleState()

    def lookahead(self):
        """이번 틱 앞보기 거리 (m) — lfd_gain × 속도를 [min_lfd, max_lfd] 로 자른다."""
        return float(np.clip(self.lfd_gain * self.vehicle_state.velocity, self.min_lfd, self.max_lfd))

    def target(self):
        """차량 좌표계(앞 x · 왼쪽 y)의 목표점과 조향 식 분모 (rx, ry, ld). 앞쪽 점이 없으면 None."""
        lfd = self.lookahead()
        s = self.vehicle_state
        px, py = float(s.position.x), float(s.position.y)
        c, n = math.cos(s.yaw), math.sin(s.yaw)
        prev = None                 # 직전 점 (rx, ry) — lfd 안쪽이었을 때만
        last = None                 # 마지막으로 본 앞쪽 점
        for point in self.path:
            dx, dy = float(point[0]) - px, float(point[1]) - py
            rx, ry = dx * c + dy * n, -dx * n + dy * c
            dist = math.hypot(rx, ry)
            if dist >= lfd and rx > 0.0:
                if prev is None:
                    return rx, ry, lfd          # 첫 점부터 밖 — 원본과 같다
                hit = _circle_hit(prev, (rx, ry), lfd)
                if hit is not None and hit[0] > 0.0:
                    return hit[0], hit[1], lfd
                return rx, ry, lfd
            prev = (rx, ry) if dist < lfd else None     # 뒤쪽 먼 점은 보간 시작점으로 쓰지 않는다
            if rx > 0.0:
                last = (rx, ry, dist)
        if last is None or last[2] <= 1e-6:
            return None
        return last

    def calculate_steering_angle(self):
        t = self.target()
        if t is None:
            return 0.0
        rx, ry, ld = t
        return math.atan2(2.0 * self.wheelbase * math.sin(math.atan2(ry, rx)), ld)


def _circle_hit(a, b, radius):
    """선분 a→b 와 원점 중심 반경 radius 원의 교점 가운데 b 쪽 것. a 는 원 안, b 는 원 밖이다."""
    ax, ay = a
    ex, ey = b[0] - ax, b[1] - ay
    qa = ex * ex + ey * ey
    if qa <= 1e-12:
        return None
    qb = 2.0 * (ax * ex + ay * ey)
    qc = ax * ax + ay * ay - radius * radius
    disc = qb * qb - 4.0 * qa * qc
    if disc < 0.0:
        return None
    t = (-qb + math.sqrt(disc)) / (2.0 * qa)
    t = min(1.0, max(0.0, t))
    return ax + t * ex, ay + t * ey
