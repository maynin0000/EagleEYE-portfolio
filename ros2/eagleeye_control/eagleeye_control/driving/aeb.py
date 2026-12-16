# -*- coding: utf-8 -*-
"""긴급제동(AEB) — 부딪히게 생겼으면 모든 판정을 제치고 밟는다. ROS 없이 돈다(S15P21A205-166).

ACC · 추종 · 신호 · 횡단보도는 **목표 속도 상한**을 낸다. 상한은 속도 PID 를 지나 페달이 되므로
급하게 서야 할 때도 완만하게 줄어든다. AEB 는 그 경로를 건너뛰고 제동 1.0 을 바로 낸다.

  판정 기준     충돌까지 남은 시간(TTC) = 앞 거리 ÷ 다가오는 속도. ttc_sec 아래면 건다.
                남은 거리로 서는 데 필요한 감속도가 decel_mps2 를 넘어도 건다 — 아주 가까우면
                TTC 가 작지 않아도 못 선다.
  보는 곳       **경로가 아니라 차가 갈 길**이다. 끼어드는 차는 경로 위에 있지 않다. 자차 기준
                앞 거리와 옆 거리로 보되, **지금 조향으로 그릴 호**를 따라 옆 거리를 잰다 —
                곧게 뻗은 상자로 보면 곡선을 돌 때 길가 물체가 상자에 들어온다(2026-09-16 K-City
                실측: yaw 44° → 62° 로 도는 중에 7.3 m 앞 길가 군집으로 오작동).
  속도를 모르면  갓 잡힌 트랙은 속도가 0 으로 온다(모른다는 뜻이다). 그런 물체는 **가까울 때만**
                본다(unknown_m) — 앞차와 같은 속도로 달리는 차를 정지 물체로 보고 밟으면 안 된다.
  풀 때        조건이 풀린 뒤에도 hold_sec 동안 더 잡는다. 인지가 한두 프레임 놓쳤다고 바로
                가속하면 안 된다.

자차가 아주 느리면(min_speed_mps) 걸지 않는다 — 정지 · 크리핑에서 둘레 물체로 계속 밟히면
차가 영영 못 나간다. 그 구간은 ACC 와 회피가 맡는다.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class AebConfig:
    enabled: bool = True
    ttc_sec: float = 1.2            # 충돌까지 이보다 적게 남으면 건다
    decel_mps2: float = 6.0         # 서는 데 이보다 큰 감속도가 필요하면 건다(마른 노면 한계에 가깝다)
    half_width_m: float = 1.3       # 차체 반폭 1.08 m + 여유. 옆 거리가 이보다 크면 부딪히지 않는다
    wheelbase_m: float = 2.845      # 조향으로 회전 반경을 낼 때 쓴다 — 제어 노드 vehicle.wheelbase_m 과 같다
    ego_front_m: float = 3.7        # pose 원점에서 앞범퍼까지 — 신호 정지 · 추종과 같은 값
    range_m: float = 60.0           # 이보다 먼 물체는 보지 않는다
    unknown_m: float = 8.0          # 속도를 모르는 물체는 이만큼 안일 때만 본다
    min_speed_mps: float = 1.0      # 자차가 이보다 느리면 걸지 않는다
    # **같은 트랙이 이 시간 연속으로 걸려야 밟는다.** 인지 속도는 한 프레임씩 튄다 — 2026-09-22 KIAPI
    # 실측에서 자차 15 m/s · 앞차 9.2 m/s 인데 '접근 45.3 m/s' 로 나와(앞차가 30 m/s 로 후진해야 가능)
    # 추종 중에 브레이크 1.0 이 걸렸다. 30 Hz 라 0.1 s 는 세 프레임이고, 그동안 늘어나는 제동 거리는
    # 20 m/s 에서 2 m 다. 0 이면 끈다(첫 프레임에 바로 건다).
    confirm_sec: float = 0.1
    hold_sec: float = 0.5           # 조건이 풀린 뒤에도 이만큼 더 잡는다


@dataclass(frozen=True)
class AebCommand:
    track_id: int
    gap_m: float                    # 앞범퍼에서 물체까지 (m)
    closing_mps: float              # 다가오는 속도 (m/s)
    ttc_sec: float                  # 충돌까지 남은 시간 (s, 정지 물체면 gap / v)
    need_decel_mps2: float          # 그 거리에서 서는 데 필요한 감속도
    reason: str


class Aeb:
    """틱마다 긴급제동 여부. 걸렸으면 AebCommand, 아니면 None."""

    def __init__(self, config=None):
        self.cfg = config or AebConfig()
        self._until = None          # 이 시각까지는 잡는다
        self._last = None           # 그때의 판정
        self._pending = None        # (트랙 번호, 처음 걸린 시각) — confirm_sec 를 채우는 중

    def reset(self):
        self._until = self._last = self._pending = None

    def update(self, now, ego_x, ego_y, ego_yaw, ego_v, tracks, steer_rad=0.0, skip_id=0):
        """tracks 는 **맵 좌표** (x, y) · (vx, vy) · id · velocity_known 을 가진 것이면 된다.

        자차 pose(맵 좌표 · 진행 방향 rad · 속력 m/s)를 같이 받아 여기서 자차 좌표로 돌린다.
        steer_rad 는 지금 내보내는 조향각(좌측 +)이다 — 이걸로 갈 길을 호로 그려 옆 거리를 잰다.

        skip_id 는 **추적 대상**이다 — 그 번호는 보지 않는다(2026-09-23). 추적 차간이 5 m 인데 TTC 1.2 s 가
        되는 접근 속도는 4.2 m/s 이고 추적 여유 속도는 8.0 이라, 대상을 보면 붙는 동안 긴급제동이 걸린다.
        대상과의 거리는 추종 제어(driving/follow.py)가 갭 · 정지 갭 · SAFE-02 로 맡는다. 대상 **외** 물체에는
        그대로 건다 — 끼어드는 차 · 앞에 선 차는 여전히 AEB 가 받는다. 부르는 쪽이 추적 중에만 번호를 준다.
        """
        c = self.cfg
        if not c.enabled:
            return None
        ego_v = max(0.0, float(ego_v))
        if ego_v < c.min_speed_mps:
            self.reset()
            return None
        cos_y, sin_y = math.cos(-ego_yaw), math.sin(-ego_yaw)
        # 자전거 모형 회전 반경. 조향이 0 이면 무한대 — 그때는 곧게 본다.
        tan = math.tan(float(steer_rad))
        curvature = tan / c.wheelbase_m if abs(tan) > 1e-6 else 0.0
        worst = None
        # 번호 하나 또는 번호 모음(대상과 그 중복 · 새 번호 — control_node 의 chase_lock.near_ids)
        skip = set(skip_id) if isinstance(skip_id, (set, frozenset, list, tuple)) else {skip_id}
        skip.discard(0)
        for t in tracks:
            # 자차 좌표로 돌린다 — 앞(+x) · 왼쪽(+y)
            if getattr(t, 'id', 0) in skip:
                continue                        # 추적 대상 — 추종 제어가 맡는다
            rx, ry = t.x - ego_x, t.y - ego_y
            fx = rx * cos_y - ry * sin_y
            fy = rx * sin_y + ry * cos_y
            gap = fx - c.ego_front_m
            # 앞으로 fx 만큼 갔을 때 차가 있을 옆 자리(호의 근사 fx² · κ / 2). 그 자리에서 잰다.
            drift = 0.5 * curvature * fx * fx
            if gap <= 0.0 or gap > c.range_m or abs(fy - drift) > c.half_width_m:
                continue
            known = bool(getattr(t, 'velocity_known', False))
            if known:
                # 물체 속도의 자차 진행 방향 성분. 멀어지면 다가오는 속도가 줄어든다.
                tv = t.vx * math.cos(ego_yaw) + t.vy * math.sin(ego_yaw)
            elif gap <= c.unknown_m:
                tv = 0.0                        # 속도를 모른다 — 가까우면 정지 물체로 본다
            else:
                continue
            closing = ego_v - tv
            if closing <= 0.1:
                continue                        # 멀어지거나 같은 속도다
            ttc = gap / closing
            need = closing * closing / (2.0 * gap)
            if ttc > c.ttc_sec and need < c.decel_mps2:
                continue
            reason = 'TTC' if ttc <= c.ttc_sec else '감속도 한계'
            cmd = AebCommand(int(getattr(t, 'id', 0)), gap, closing, ttc, need, reason)
            if worst is None or cmd.ttc_sec < worst.ttc_sec:
                worst = cmd
        if worst is not None:
            # 같은 트랙이 confirm_sec 이어져야 밟는다 — 한 프레임 속도 잡음으로 걸지 않는다.
            if self._pending is None or self._pending[0] != worst.track_id:
                self._pending = (worst.track_id, now)
            if c.confirm_sec > 0.0 and now - self._pending[1] < c.confirm_sec:
                if self._until is not None and now < self._until:
                    return self._last           # 이미 걸려 있던 것은 그대로 잡는다
                return None
            self._until, self._last = now + c.hold_sec, worst
            return worst
        self._pending = None
        if self._until is not None and now < self._until:
            return self._last                   # 풀린 직후 — 아직 잡는다
        self._until = self._last = None
        return None


def text(cmd):
    """상태 줄 · 로그 한 줄."""
    return (f'긴급제동 #{cmd.track_id} — 앞 {cmd.gap_m:.1f} m · 접근 {cmd.closing_mps:.1f} m/s · '
            f'TTC {cmd.ttc_sec:.2f} s · 필요 감속 {cmd.need_decel_mps2:.1f} m/s² ({cmd.reason})')
