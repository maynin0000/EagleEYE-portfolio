# -*- coding: utf-8 -*-
"""횡단보도 — 사람이 건너면 정지선 앞에 선다. ROS 없이 돈다(S15P21A205-165).

구간은 경로를 만들 때 구해 둔다(`eagleeye_common.crosswalk` → route info['crosswalks']). 여기서는
틱마다 앞 횡단보도까지 거리와 그 위 사람을 보고 목표 속도 상한을 낸다.

  사람이 횡단보도 위 · 변에서 on_margin_m 안   앞범퍼가 정지선 margin_m 앞에 서도록 묶는다
  사람이 둘레 watch_m 안                        pass_speed_mps 로 묶는다 — 뛰어들 수 있다
  사람이 없다                                   묶지 않는다(always_speed_mps 를 주면 그 값)

**보이는 사람이 없으면 늦추지 않는다.** K-City 순찰 코스는 한 바퀴에 횡단보도를 27번 지난다 —
전부 30 km/h 로 줄이면 평균 속도 목표(60~70 km/h, S15P21A205-160)가 무너진다. 무조건 감속이
필요하면 `always_speed_mps` 를 준다.

사람 판정은 인지 분류(CLASS_PEDESTRIAN)를 믿는다. LiDAR 군집 크기로 가른 값이다(S15P21A205-162) —
카메라 분류가 붙으면 그 값이 여기로 그대로 온다.

신호 있는 횡단보도도 똑같이 본다. 내 신호가 녹색이어도 아직 건너는 사람이 있으면 서야 하고,
신호 정지(signal_gate)와 겹치면 제어 노드가 둘 중 낮은 상한을 쓴다.
"""

import math
from dataclasses import dataclass

from eagleeye_common.crosswalk import near

# TrackedObject.CLASS_PEDESTRIAN. 메시지를 import 하지 않아 eagleeye_msgs 없이 테스트가 돈다.
CLASS_PEDESTRIAN = 2


@dataclass(frozen=True)
class CrosswalkConfig:
    enabled: bool = True
    horizon_m: float = 60.0         # 앞범퍼에서 이만큼 안의 횡단보도만 본다
    pass_m: float = 3.0             # 정지선을 이만큼 지나면 그 횡단보도는 더 보지 않는다
    margin_m: float = 1.5           # 앞범퍼가 정지선 이만큼 앞에 선다 — 신호 정지와 같은 값
    decel_mps2: float = 2.0         # 정지 감속도 — 신호 정지와 같은 값
    on_margin_m: float = 1.5        # 폴리곤 변에서 이만큼 안이면 건너는 사람으로 본다
    watch_m: float = 6.0            # 폴리곤 변에서 이만큼 안에 사람이 있으면 속도를 줄인다
    pass_speed_mps: float = 8.3     # 그때 상한 (30 km/h)
    clear_speed_mps: float = 2.8    # 정지선을 이미 지났을 때 빠져나가는 속도 (10 km/h)
    always_speed_mps: float = 0.0   # 0 이 아니면 사람이 없어도 이 값으로 묶는다
    clear_sec: float = 1.0          # 사람이 안 보인 뒤에도 이만큼 더 선다 — 인지가 한두 프레임 놓친다
    stuck_sec: float = 20.0         # 이만큼 완전 정지로 기다렸으면 서행으로 빠져나간다
    ego_front_m: float = 3.7        # pose 원점에서 앞범퍼까지 — 신호 정지 · 추종과 같은 값


@dataclass(frozen=True)
class CrosswalkCommand:
    spot: object                    # eagleeye_common.crosswalk.Crosswalk
    distance_m: float               # 앞범퍼에서 정지선까지 (m, 음수면 지났다)
    people: int                     # 횡단보도 위 · 둘레에서 본 사람 수
    speed_cap_mps: float            # 목표 속도 상한
    reason: str


class CrosswalkGate:
    """경로 위 횡단보도 → 틱마다 감속 · 정지 판정. 순환 경로면 한 바퀴 길이로 감아 본다."""

    def __init__(self, spots, length_m, closed, config=None):
        self.spots = list(spots)
        self.length = float(length_m)
        self.closed = bool(closed)
        self.cfg = config or CrosswalkConfig()
        self._seen_at = {}          # 횡단보도 idx → 마지막으로 사람을 본 시각
        self._stopped_at = {}       # 횡단보도 idx → 완전 정지 판정이 시작된 시각

    def ahead(self, ego_s):
        """앞범퍼 기준 [-pass_m, horizon_m] 안의 횡단보도와 거리 — 가까운 순."""
        c = self.cfg
        front = ego_s + c.ego_front_m
        found = []
        for spot in self.spots:
            d = spot.s - front
            if self.closed and self.length > 0.0:
                d = (d + c.pass_m) % self.length - c.pass_m
            if -c.pass_m <= d <= c.horizon_m:
                found.append((d, spot))
        found.sort(key=lambda item: item[0])
        return [(spot, d) for d, spot in found]

    def update(self, now, ego_s, tracks):
        """이번 틱의 판정. 볼 횡단보도가 없으면 None. 여럿이면 상한이 가장 낮은 것.

        tracks 는 맵 좌표 (x, y) 와 classification 을 가진 것이면 된다 — 제어 노드는 인지 트랙을 준다.
        """
        if not self.cfg.enabled:
            return None
        people = [t for t in tracks if int(getattr(t, 'classification', 0)) == CLASS_PEDESTRIAN]
        best = None
        for spot, d in self.ahead(ego_s):
            cmd = self._judge(now, spot, d, people)
            if cmd is None:
                continue
            if best is None or cmd.speed_cap_mps < best.speed_cap_mps:
                best = cmd
        return best

    def _judge(self, now, spot, d, people):
        c = self.cfg
        on = sum(1 for t in people if near(spot.polys, t.x, t.y, c.on_margin_m))
        watching = sum(1 for t in people if near(spot.polys, t.x, t.y, c.watch_m))
        if on:
            self._seen_at[spot.idx] = now
        elif self._seen_at.get(spot.idx) is not None and now - self._seen_at[spot.idx] <= c.clear_sec:
            on = 1                  # 방금까지 있었다 — 인지가 한두 프레임 놓쳐도 다시 출발하지 않는다
        if on:
            cap = self._stop_cap(d)
            reason = '보행자 횡단 중' if d >= 0.0 else '보행자 횡단 중 — 이미 진입, 빠져나간다'
            if cap <= 0.0:
                # **영원히 서 있지 않는다.** 건너는 사람은 몇 초면 지나간다 — 그보다 오래
                # 붙어 있으면 인도에 선 사람이거나 멈춰 선 NPC 다(2026-09-21 K-City 실측 —
                # 같은 횡단보도에서 25 분). 서행으로 접근하면 AEB 가 살아 있다(2.8 m/s 는
                # aeb.min_speed_mps 1.0 위다).
                since = self._stopped_at.setdefault(spot.idx, now)
                if now - since >= c.stuck_sec:
                    cap = c.clear_speed_mps
                    reason = f'보행자 횡단 중 — {c.stuck_sec:.0f} s 넘게 막혀 서행 통과'
            else:
                self._stopped_at.pop(spot.idx, None)
            return CrosswalkCommand(spot, d, on, cap, reason)
        self._seen_at.pop(spot.idx, None)
        self._stopped_at.pop(spot.idx, None)
        if watching:
            return CrosswalkCommand(spot, d, watching, c.pass_speed_mps, '보행자 둘레')
        if c.always_speed_mps > 0.0:
            return CrosswalkCommand(spot, d, 0, c.always_speed_mps, '횡단보도')
        return None

    def _stop_cap(self, d):
        """앞범퍼가 정지선 margin_m 앞에 서도록 하는 목표 속도 상한. 신호 정지와 같은 식이다.

        **정지선을 이미 지났으면 세우지 않는다.** 세워 봐야 횡단보도 위에 선 채로 길을 막고,
        멈춰 있으니 거리도 더 줄지 않아 `pass_m` 밖으로 못 나간다 — 사람이 비켜 줄 때까지
        영원히 서 있게 된다(2026-09-21 K-City 실측 — 정지선 -2.2 m 에서 4 분).
        건너는 사람 입장에서도 길을 비워 주는 쪽이 낫다. 실제 충돌은 AEB 가 막는다.
        신호 정지도 이미 지난 정지선은 '지나간다' 로 흘려보낸다.
        """
        c = self.cfg
        room = d - c.margin_m
        if room <= 0.0:
            return 0.0 if d >= 0.0 else c.clear_speed_mps
        return math.sqrt(2.0 * c.decel_mps2 * room)


def summarize(spots):
    """로그 한 줄 — 앞에서 몇 곳만."""
    if not spots:
        return '없음'
    head = ' · '.join(f'{s.s:.0f} m{"(신호)" if s.signal else ""}' for s in spots[:4])
    return head + (f' 외 {len(spots) - 4}곳' if len(spots) > 4 else '')
