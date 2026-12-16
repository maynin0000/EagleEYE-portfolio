# -*- coding: utf-8 -*-
"""추적 중 **대상의 차로를 따라간다** — 대상이 칼치기하면 우리도 곧바로 그 차로로 옮긴다.

전에는 판단 노드가 대상의 차로 변경을 알아채 `/control/lane_change_request` 를 내야 옮겼다.
알아채기(위험도 차로 추적 · settle) → 요청 → 방향지시등 30 m → 옮김까지 5 초가 넘게 걸려,
대상이 돌아온 뒤에야 옮겨 **반대로 간 것처럼** 보였다(2026-09-25 KIAPI 실측).

여기서는 제어가 이미 쥐고 있는 대상 트랙의 **옆 거리**(경로 기준, 왼쪽 +)를 매 틱 보고,
대상이 우리와 다른 차로에 debounce_sec 넘게 있으면 그 차로로 옮기는 요청을 바로 낸다.
ROS 없이 돈다.

**옆 거리는 걸러서 쓴다**(2026-09-25). 인지 트랙 번호가 1~4 초마다 바뀌고 LiDAR · 레이더가 같은 차를 두 번호로
잡아, 대상 번호가 중복 트랙이나 길가 물체로 넘어가는 순간 옆 거리가 한 틱에 +7.6 m 처럼 튀었다 — 앞차는 그대로인데
우리만 차로를 바꿨다. 셋으로 막는다.

  튐       실제 차로 변경은 옆으로 max_lateral_rate_mps 보다 빨리 못 간다. 그보다 크게 뛴 값은 confirm_sec 동안
           같은 자리에 머물러야 받아들인다(대상이 정말 다른 차로 넘어간 경우).
  경계     옆 차로로 들어갔다는 판정은 lane_half_m, 돌아왔다는 판정은 return_half_m — 선 위에서 오락가락하지 않는다.
  느린 것   대상 속도가 min_target_speed_mps 아래면(선 물체로 넘어간 것) 차로를 따라가지 않는다.
"""

import dataclasses


@dataclasses.dataclass(frozen=True)
class ChaseLaneConfig:
    # 경로에서 옆으로 이보다 멀면 옆 차로다. 2.0 이었을 때는 대상이 옮기기 시작하고 1.3 s 뒤에야 알아채 우리 차가
    # 2.5~5 s 늦게 따라갔다(2026-09-26 KIAPI 실측). 대상 자리는 chase_lock 이 걸러 주므로 조금 당긴다.
    lane_half_m: float = 1.6
    return_half_m: float = 1.3      # 옆 차로에 있던 대상은 이보다 가까워져야 돌아왔다고 본다
    debounce_sec: float = 0.2       # 대상이 다른 차로에 이만큼 머물러야 옮긴다 — 차선을 밟기만 한 것에 안 흔들린다
    retry_sec: float = 1.0          # 같은 요청을 이만큼 뒤 다시 낸다 — 구간 없음 · 막힘으로 거절돼도 대상이 그대로면 또 시도
    max_lateral_rate_mps: float = 4.0   # 차로 변경의 옆 속도 한계 — 이보다 빨리 뛴 값은 튐으로 본다
    jump_margin_m: float = 0.8      # 튐 판정 여유 (측정 잡음)
    confirm_sec: float = 0.6        # 튄 자리에 이만큼 머물면 받아들인다
    lost_reset_sec: float = 1.5     # 대상을 이만큼 못 보면 거르던 값을 버리고 새로 시작한다
    min_target_speed_mps: float = 4.0   # 대상이 이보다 느리면 차로를 따라가지 않는다


def lane_of(lateral_m, half_m, prev=None, back_m=None):
    """옆 거리 → 차로 번호. 0 경로 차로 · +1 왼쪽 · −1 오른쪽.

    prev(지금 보고 있는 차로)와 back_m 을 주면 옆 차로에 있던 대상은 |옆 거리| < back_m 이 돼야 0 으로 돌아온다.
    """
    if prev in (1, -1) and back_m is not None and prev * lateral_m >= back_m:
        return prev                 # 옆 차로에 있던 대상이 아직 돌아오지 않았다
    if lateral_m > half_m:
        return 1
    if lateral_m < -half_m:
        return -1
    return 0


def request_for(target_lane, ego_lane):
    """대상 차로로 가려면 낼 요청. 이미 같거나 자차가 옮기는 중(None)이면 None."""
    if ego_lane is None or target_lane == ego_lane:
        return None
    if ego_lane == 0:
        return 'left' if target_lane > 0 else 'right'
    return 'return'                 # 옆 차로에 있다 — 일단 경로 차로로. 반대쪽이면 다음 틱에 다시 옮긴다


class ChaseLane:
    """대상의 옆 거리를 받아 차선 변경 요청을 낸다."""

    def __init__(self, cfg=None):
        self.cfg = cfg or ChaseLaneConfig()
        self.reset()

    def reset(self):
        self._lane = None           # 지금 보고 있는 대상 차로
        self._since = None          # 그 차로에 들어온 시각
        self._sent = None           # 마지막으로 낸 (대상 차로, 요청, 자차 차로) — 같은 요청을 매 틱 내지 않는다
        self._sent_at = 0.0         # 그 요청을 낸 시각 — retry_sec 뒤에는 다시 낸다
        self._lat = None            # 걸러 낸 대상 옆 거리
        self._lat_at = None         # 그 값을 마지막으로 받아들인 시각
        self._jump = None           # 튄 값 후보 (옆 거리, 처음 본 시각, 마지막으로 본 시각)
        self.rejected = 0           # 튐으로 버린 틱 수 — 상태 줄 · 시연 비교용

    def filter(self, now, lateral_m):
        """튐을 거른 옆 거리. 받아들이지 않은 틱이면 None."""
        c = self.cfg
        if lateral_m is None:
            if self._lat_at is not None and now - self._lat_at > c.lost_reset_sec:
                self._lat = self._lat_at = self._jump = None
            return None
        if self._lat is None:
            self._lat, self._lat_at, self._jump = lateral_m, now, None
            return lateral_m
        allowed = c.max_lateral_rate_mps * (now - self._lat_at) + c.jump_margin_m
        if abs(lateral_m - self._lat) <= allowed:
            self._lat, self._lat_at, self._jump = lateral_m, now, None
            return lateral_m
        j = self._jump
        if j is not None and abs(lateral_m - j[0]) <= c.max_lateral_rate_mps * (now - j[2]) + c.jump_margin_m:
            if now - j[1] >= c.confirm_sec:
                self._lat, self._lat_at, self._jump = lateral_m, now, None
                return lateral_m
            self._jump = (lateral_m, j[1], now)
        else:
            self._jump = (lateral_m, now, now)
        self.rejected += 1
        return None

    def update(self, now, target_lateral_m, ego_lane, target_speed_mps=None):
        """이번 틱 요청('left' · 'right' · 'return') 또는 None.

        target_lateral_m — 대상의 경로 기준 옆 거리(왼쪽 +). None 이면 이번 틱에 대상을 못 봤다.
        ego_lane — 자차 차로(0 · +1 · −1). 옮기는 중이면 None.
        target_speed_mps — 대상의 경로 방향 속도. 모르면 None(따지지 않는다).
        """
        if target_speed_mps is not None and target_speed_mps < self.cfg.min_target_speed_mps:
            target_lateral_m = None
        lateral = self.filter(now, target_lateral_m)
        if lateral is None:
            return None
        lane = lane_of(lateral, self.cfg.lane_half_m, self._lane, self.cfg.return_half_m)
        if lane != self._lane:
            self._lane, self._since = lane, now
        if now - self._since < self.cfg.debounce_sec:
            return None
        want = request_for(lane, ego_lane)
        if want is None:
            self._sent = None
            return None
        if self._sent == (lane, want, ego_lane) and now - self._sent_at < self.cfg.retry_sec:
            return None
        self._sent, self._sent_at = (lane, want, ego_lane), now
        return want
