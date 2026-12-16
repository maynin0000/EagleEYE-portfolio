# -*- coding: utf-8 -*-
"""PATROL 추종 제어 — 데이터 수집 모드에서만 쓴다.

SUSPECT 가 달리는 경로를 같이 타면서 **지정 간격을 유지**한다. 목적은 순찰이
아니라 카메라·센서가 SUSPECT 를 일정한 구도로 담는 것이다.

실제 시연 모드에서는 이 파일이 돌지 않는다. 그때 PATROL 은 센서 기반 AD 스택이
ROS 2 로 몬다 — 두 주체가 같은 차에 제어를 넣으면 서로 싸운다.

제어는 `collect_suspect.py` 가 실측으로 다듬은 것을 옮겼다. 네 번 고쳐 각각
확인한 내용이 주석에 남아 있다.

  종방향  목표속도 = 선행차 속도 + kp x (간격오차) - kd x (접근속도)
  횡방향  경로에 대한 pure pursuit (전방주시거리는 속도 비례)

## 회피

지정 경로만 따라가면 **그 경로 위에 놓인 NPC 를 그대로 들이받는다.** 같은 상황에서
SUSPECT 는 참값 AD 가 비껴가는데 PATROL 은 경로 추종뿐이라 부딪혔다.

그래서 SUSPECT 가 쓰는 것과 **같은 모듈**을 여기서도 돌린다. 다른 회피기를 쓰면
두 차의 거동이 갈려, 수집한 영상 속 PATROL 시점과 참값 AD 의 주행이 서로 다른
규칙을 따르게 된다.

  · 횡방향  `ad/lattice.py` 의 회피 계획기(원본 `LatticePlanner` 를 감싼 것).
            경로 앞 `avoid_start_m` 만큼 잘라 후보를 만들고 막히지 않은 것을
            고른다. 차선 정보(`mgeo/lanes.py`)가 있을 때만 돈다 — 없으면 갓길과
            반대 차로를 구분하지 못한 채 벌린다
  · 종방향  원본 `AdaptiveCruiseControl`. 비껴갈 곳이 없으면 감속·정지한다.
            간격 제어가 낸 목표 속도를 ACC 에 넣어 **둘 중 낮은 쪽**이 이긴다.
            차선 정보가 없어도 이쪽은 돈다 — 못 피하면 서기라도 해야 한다

파라미터도 SUSPECT 와 같은 설정에서 읽는다 (`ad/driver.py:ad_config`).

**SUSPECT 는 회피 대상에서 뺀다.** 넣으면 따라가야 할 차를 장애물로 보고 옆으로
비껴가거나 그 앞에서 선다. SUSPECT 와의 거리는 지금까지처럼 간격 제어가 맡는다.

lattice 에 넘기는 목록은 `ad/obstacles.py` 로 한 번 거른다. **거르는 것은 이제
계획기 자신이다** (`ad/lattice.py`, S15P21A205-241) — 예전에는 이 파일에서만
걸렀고 SUSPECT 는 필터를 거치지 않았다. 여기서는 그 결과(`avoid_objects`)를
받아 속도 제한 해제 판정에 쓴다.
"""
from __future__ import annotations

import math

from ..ad import (AdaptiveCruiseControl, ForwardObjectDetector, Point,
                  VehicleState, obstacles)
from ..ad.driver import ad_config
from ..ad.lattice import ScenarioLatticePlanner

# 게인 기본값. collect_suspect 가 목표 간격 10 m 에서 쓰던 값이다.
#   kp_gap 은 수렴 시상수가 1/kp 라 0.12 는 8초로 너무 느렸다. 키우면 진동이 커진다.
DEFAULTS = {
    'kp_gap': 0.30,        # 간격 오차 [m] -> 속도 [1/s]
    'kd_gap': 0.8,         # 접근 속도 -> 속도. 벌어진 간격을 좁힐 때 과하게 붙는 것을 막는다
    'kp_speed': 0.25,      # 속도 오차 [m/s] -> throttle
    'ki_speed': 0.08,
    'ld_base': 4.0,        # 전방주시거리 하한 [m]
    'ld_gain': 0.55,       # 속도 비례분 [s]
    'ld_min': 5.0,
    'ld_max': 18.0,
    'max_speed_kmh': 80.0,  # 프로파일 상한. 실제 목표는 간격에서 나온다
    'wheelbase': 2.845,
    # ACC 가 정지 거리를 잴 때 쓴다. 조회값으로 덮어쓰는 것이 원칙이고 이건
    # 예비값이다 (`sim/world.py:vehicle_spec`). GV70 실측 4.667.
    'vehicle_length': 4.667,
}

# 정지 상태에서 조향 지령이 포화되면 제자리에서 핸들만 꺾인다. 이 속도 아래에서
# 비례 감쇠한다 (follow_drunk 실측).
STEER_FADE_KMH = 5.0
# 선행차가 아직 못 나갔을 때 제동 대신 타력주행으로 기다릴 간격 [m].
# 제동하면 브레이크등이 켜진 채 두 대가 같이 서 있게 된다.
COAST_GAP_RATIO = 0.8

# 회피를 시작할 거리 [m] 의 기본값. 관리 페이지의 `avoid_start_m` 이 이걸 덮어쓴다.
# 참값 AD 의 local_path 와 **같은 값이어야 한다** (`ad/driver.py` 의 local_path_size).
# 두 차의 회피 시작 시점이 달라지면 PATROL 만 뒤늦게 급감속해 간격이 무너진다.
# 램프 상한(transition_distance 40 m)보다 넉넉해야 계획한 램프가 창 안에서 끝난다.
LOCAL_PATH_M = 50.0
# 장애물이 속도를 지배한다고 볼 차이 [km/h]. 이보다 크게 깎이면 타력주행을 그만두고
# 제동으로 넘어간다 — 선행차를 기다리느라 굴러가다 장애물을 들이받으면 안 된다.
OBSTACLE_TAKEOVER_KMH = 0.5


class PatrolFollower:
    """경로 하나를 SUSPECT 와 함께 타면서 간격을 유지한다."""

    def __init__(self, path_points, cumulative, gap_m, params=None,
                 avoid=False, lane_map=None, sampling_rate=30.0,
                 avoid_start_m=LOCAL_PATH_M):
        self.path = path_points
        self.cum = cumulative
        self.gap = float(gap_m)
        self.cfg = dict(DEFAULTS)
        if params:
            self.cfg.update({k: v for k, v in params.items()
                             if k in DEFAULTS and v is not None})
        self.integral = 0.0
        self.s_hint = 0.0
        self.last_gap = None

        # ── 회피 ──
        # lattice 는 차선 정보가 있을 때만 돈다 (모듈 머리말). ACC 는 없어도 돈다.
        self.lane_map = lane_map
        self.avoid_start_m = float(avoid_start_m)
        self.local_count = self._local_count()
        self.lattice = None
        self.acc = None
        self.detector = None
        if avoid:
            # 회피·ACC 파라미터는 SUSPECT 와 **같은 설정**에서 읽는다. 두 차의
            # 회피 시작 시점이 갈리면 PATROL 만 뒤늦게 급감속해 간격이 무너진다.
            ad = ad_config()
            self.lattice = ScenarioLatticePlanner(
                sampling_rate=sampling_rate, **ad['planning']['lattice_planner'])
            self.detector = ForwardObjectDetector([])
            self.acc = AdaptiveCruiseControl(
                vehicle_length=self.cfg['vehicle_length'],
                **ad['planning']['adaptive_cruise_control'])

    @property
    def avoiding(self):
        """회피가 켜져 있는가. 차선 정보가 없으면 종방향(ACC)만 돈다."""
        return self.acc is not None

    def _local_count(self):
        """회피 시작 거리를 덮는 점 개수. 경로 간격은 맵·설정마다 다르다."""
        if not self.cum or len(self.cum) < 2 or self.cum[-1] <= 0:
            return 3
        spacing = self.cum[-1] / (len(self.cum) - 1)
        return max(3, int(round(self.avoid_start_m / max(spacing, 1e-3))))

    # ── 경로 투영 ───────────────────────────────────────────
    def project(self, x, y, window=30.0):
        """직전 위치 주변만 훑는다. 경로가 자기 근처를 지나갈 때 s 가 뒤로 튀는 것을 막는다."""
        n = len(self.path)
        if n == 0:
            return 0.0, 0
        lo, hi = 0, n
        if self.cum and window:
            lo = self._index_at(self.s_hint - window)
            hi = self._index_at(self.s_hint + window) + 1
        best_i, best_d = lo, float('inf')
        for i in range(max(0, lo), min(n, hi)):
            px, py = self.path[i]
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best_d:
                best_i, best_d = i, d
        # 창 안에서 너무 멀면 경로를 놓친 것이다. 전역으로 다시 찾는다.
        if best_d > 100.0:
            for i in range(n):
                px, py = self.path[i]
                d = (px - x) ** 2 + (py - y) ** 2
                if d < best_d:
                    best_i, best_d = i, d
        self.s_hint = self._interpolate(best_i, x, y)
        return self.s_hint, best_i

    def _interpolate(self, index, x, y):
        """가장 가까운 **점**이 아니라 **선분 위**의 위치를 돌려준다.

        점에 스냅하면 s 가 경로 간격(0.5 m)만큼 계단으로 뛴다. 그 계단이 접근속도
        `(last_gap - gap) / dt` 에 **±6~8 m/s 의 가짜 값**으로 실려서, kd_gap 항이
        목표 속도를 흔든다. 미분항을 쓰려면 s 가 연속이어야 한다.

        2026-09-15 실측 (`runs/20260915-152750-scenario` 재생) — 스냅 상태에서
        6.5 초 동안 목표가 0~77 km/h 를 오가고 스로틀·제동이 48 번 뒤집혔다.
        같은 기록을 보간해서 다시 돌리면 0~31 km/h 로 매끈해진다.
        """
        best_s, best_d = self.cum[index], float('inf')
        for a in (index - 1, index):
            if a < 0 or a + 1 >= len(self.path):
                continue
            ax, ay = self.path[a]
            ex = self.path[a + 1][0] - ax
            ey = self.path[a + 1][1] - ay
            length2 = ex * ex + ey * ey
            if length2 < 1e-12:
                continue
            u = max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / length2))
            d = (ax + u * ex - x) ** 2 + (ay + u * ey - y) ** 2
            if d < best_d:
                best_d = d
                best_s = self.cum[a] + u * math.sqrt(length2)
        return best_s

    def _index_at(self, s):
        if not self.cum:
            return 0
        lo, hi = 0, len(self.cum) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if self.cum[mid] < s:
                lo = mid + 1
            else:
                hi = mid
        return lo

    # ── 한 주기 ─────────────────────────────────────────────
    def step(self, patrol_state, suspect_s, suspect_speed_kmh, dt, objects=()):
        """PATROL 제어 지령을 돌려준다.

        patrol_state 는 gRPC ActorState 에서 뽑은 (x, y, yaw_deg, speed_kmh) 다.
        `suspect_s` 는 SUSPECT 의 경로상 위치, 즉 우리가 따라갈 목표 지점이다.
        `objects` 는 주변 차량(`ad/object_info.py` 의 ObjectInfo)이다. **SUSPECT 와
        자기 자신은 빼고 넘긴다** — 모듈 머리말 참고.
        """
        x, y, yaw_deg, speed_kmh = patrol_state
        s, index = self.project(x, y)

        # ── 종방향 ──
        # 간격은 **경로를 따라 잰다.** 직선거리로 재면 곡선에서 실제 추종거리와 어긋난다.
        gap = suspect_s - s
        gap_error = gap - self.gap
        closing = 0.0
        if self.last_gap is not None and dt > 0:
            closing = (self.last_gap - gap) / dt          # 양수면 붙는 중
        self.last_gap = gap

        target_kmh = (suspect_speed_kmh
                      + self.cfg['kp_gap'] * gap_error * 3.6
                      - self.cfg['kd_gap'] * closing * 3.6)
        target_kmh = max(0.0, min(self.cfg['max_speed_kmh'], target_kmh))

        # 선행차가 아직 못 나갔으면 제동 대신 타력주행으로 기다린다.
        coasting = (suspect_speed_kmh < 1.0 and gap > self.gap * COAST_GAP_RATIO)

        # ── 회피 ──
        # 간격 제어가 낸 목표를 넣고, 장애물이 그보다 낮춘 값을 받는다.
        plan = self._avoid(x, y, yaw_deg, speed_kmh, index, objects, target_kmh)
        if plan['target_kmh'] < target_kmh - OBSTACLE_TAKEOVER_KMH:
            # 장애물이 속도를 지배한다. 타력주행으로 기다릴 상황이 아니다 —
            # 굴러가는 채로 두면 선행차를 기다리다 장애물을 들이받는다.
            coasting = False
        target_kmh = min(target_kmh, plan['target_kmh'])

        throttle, brake = self._longitudinal(target_kmh, speed_kmh, dt, coasting)

        # ── 횡방향 ──
        steer = self._pure_pursuit(x, y, yaw_deg, speed_kmh, s, plan['path'])

        return {
            'throttle': throttle,
            'brake': brake,
            'steer_rad': steer,
            'gap': gap,
            's': s,
            'target_kmh': target_kmh,
            'coasting': coasting,
            'avoid': plan['state'],
        }

    # ── 회피 ────────────────────────────────────────────────
    def _avoid(self, x, y, yaw_deg, speed_kmh, index, objects, target_kmh):
        """비껴갈 경로와 그 상황에서 낼 수 있는 속도.

        회피가 꺼져 있으면 기준 경로와 받은 목표를 그대로 돌려준다. 그러면 `step`
        은 회피를 넣기 전과 똑같이 동작한다.
        """
        if not self.avoiding:
            return {'path': None, 'target_kmh': target_kmh, 'state': None}

        local_path = self._local_path(index)
        state = VehicleState(x, y, math.radians(yaw_deg), speed_kmh / 3.6)
        lane = (self.lane_map.window(index, self.local_count)
                if self.lane_map is not None else None)

        driving_path = local_path
        avoid_objects = ()
        if self.lattice is not None and lane is not None and len(local_path) >= 3:
            # 신호등 목록은 넘기지 않는다. PATROL 이 할 일은 SUSPECT 를 따라가는
            # 것이고 신호 판단은 앞선 SUSPECT 가 이미 했다 — 뒤차가 앞차와 다른
            # 판단을 하면 간격이 벌어져 그 구간의 수집 데이터가 쓸모없어진다.
            #
            # 후보 경로와 만날 수 없는 객체는 계획기가 스스로 뺀다. **SUSPECT 와
            # 같은 계획기다** — 두 차가 다른 기준으로 장애물을 보면 같은 상황에서
            # 거동이 갈린다 (`ad/lattice.py`).
            driving_path = self.lattice.plan(
                local_path, objects, state, lane=lane, go_signal=False)
            # 아래 속도 제한 해제 판정은 **실제로 넘어간 목록**을 봐야 한다.
            avoid_objects = self.lattice.avoid_objects

        # 선택된 경로로 판단해야 이미 비껴간 차량 때문에 불필요하게 감속하지 않는다.
        # ACC 에는 **전체 목록**을 넘긴다. 멀리 앞선 정체를 보고 미리 줄이는 것은
        # 종방향이 할 일이라, 위 필터를 여기까지 적용하면 안 된다.
        self.detector.dynamic_object_list = list(objects)
        self.acc.check_object(driving_path, self.detector.detect_object(state), None)
        limited = self.acc.get_target_velocity(state.velocity, target_kmh / 3.6)
        avoid_limit = None
        if self.lattice is not None:
            # 회피 중에는 그 기동을 감당할 수 있는 속도로 제한한다. ACC 는 선택된
            # 경로로 판단하는데 회피 경로에는 장애물이 없으므로 목표를 그대로 내준다.
            # **이미 비켜났으면 쓰지 않는다** — SUSPECT 와 같은 판정을 쓴다.
            # 뒤차인 PATROL 이 이 자리에서 제일 심하게 당했다 (`ad/obstacles.py`).
            avoid_limit = obstacles.speed_limit(self.lattice, local_path,
                                                avoid_objects, state)
            if avoid_limit is not None:
                limited = min(limited, avoid_limit)

        return {
            'path': driving_path,
            'target_kmh': max(0.0, limited * 3.6),
            'state': {
                'offset': self.lattice.selected_offset if self.lattice else 0.0,
                'blocked': bool(self.lattice.is_blocked) if self.lattice else False,
                # 플래너가 낸 값이 아니라 **실제로 건 값**이다. 해제했는데 원래
                # 값을 남기면 기록만 보고 원인을 거꾸로 짚게 된다.
                'speed_limit': avoid_limit,
                'lane': lane is not None,
            },
        }

    def _local_path(self, index):
        """경로 앞 구간을 lattice 가 받는 형태(Point 목록)로 자른다.

        **차량에 가장 가까운 점에서 시작한다.** lattice 는 첫 점을 기준으로 차량의
        현재 횡방향 위치를 재므로, 엉뚱한 데서 시작하면 램프가 어긋난다.
        """
        end = min(len(self.path), index + self.local_count)
        return [Point(p[0], p[1]) for p in self.path[index:end]]

    def _longitudinal(self, target_kmh, current_kmh, dt, coasting):
        """목표 속도를 스로틀·브레이크로. 적분은 **출력이 포화되면 멈춘다.**

        예전에는 `abs(error) < 5` 일 때만 쌓았다. 포화 중에 멈추려던 것인데, 목표가
        흔들리면 그 조건이 **가속하는 쪽 오차만 골라 쌓는다** — 큰 음의 오차(제동)는
        5 를 넘어 건너뛰고, 작은 양의 오차(가속)는 매번 쌓여 적분이 한 방향으로만
        부푼다. 그 결과 목표가 0 인데 스로틀이 1.0 으로 나갔다.

        2026-09-15 실측 (`runs/20260915-152750-scenario`) — SUSPECT 가 NPC 앞에서
        2 km/h 로 줄었는데 PATROL 은 목표 0 을 받고도 스로틀 0.6~1.0 을 내보내
        간격 10 m 지정에 2.0 m 까지 붙었다(추돌). 재생에서 이 조건을 고치면 같은
        구간에 브레이크 0.77~1.00 이 나간다.

        조건부 적분은 `ad/pid.py` 가 쓰는 것과 같은 규칙이다.
        """
        if coasting:
            self.integral = 0.0
            return 0.0, 0.0
        error = (target_kmh - current_kmh) / 3.6          # m/s
        raw = self.cfg['kp_speed'] * error + self.cfg['ki_speed'] * self.integral
        out = max(-1.0, min(1.0, raw))
        if raw == out:
            self.integral += error * max(dt, 1e-3)
        if out >= 0.0:
            return out, 0.0
        return 0.0, -out

    def _pure_pursuit(self, x, y, yaw_deg, speed_kmh, s, driving_path=None):
        lfd = self.cfg['ld_base'] + self.cfg['ld_gain'] * (speed_kmh / 3.6)
        lfd = max(self.cfg['ld_min'], min(self.cfg['ld_max'], lfd))
        # 회피 중이면 기준 경로가 아니라 **고른 경로**를 따라간다. 안 그러면 계획만
        # 비껴가고 조향은 장애물 쪽으로 나간다.
        target = (self._lookahead(driving_path, x, y, yaw_deg, lfd)
                  if driving_path else self._point_at(s + lfd))
        if target is None:
            return 0.0

        yaw = math.radians(yaw_deg)
        dx, dy = target[0] - x, target[1] - y
        # 차량 좌표계로 회전 (좌측이 +y)
        local_x = math.cos(-yaw) * dx - math.sin(-yaw) * dy
        local_y = math.sin(-yaw) * dx + math.cos(-yaw) * dy
        if local_x <= 0.1:
            return 0.0
        # delta = atan(2 L sin(a) / d) 이고 sin(a) = local_y / d 이므로 **분모는 d^2 이다.**
        # d 로 두면 지령이 d 배(전방주시거리 5~18 m)로 나간다. `ad/pure_pursuit.py` 가
        # 분모에 lfd 를 그대로 넣는 것과 같은 식이어야 한다 — SUSPECT 는 그쪽을 쓴다.
        #
        # 2026-09-16 실측 — 횡편차가 cm 단위인 경로 추종 중에는 10 배여도 1~2 도라
        # 드러나지 않다가, lattice 가 3.5 m 램프를 걸어 목표점이 미터 단위로 옆에
        # 놓이는 순간 지령이 풀 락으로 튀고 반대쪽으로 넘어가기를 반복했다.
        #   runs/20260916-* 8 개 중 회피가 안 걸린 1 개만 |steer| 최대 0.04 rad,
        #   나머지 7 개는 회피 구간에서 1.0 rad 에 물렸다 (pat_avoid_offset != 0 구간과 일치).
        #   자전거 모델 재현(50 km/h, 정지 NPC) — 최대 68.7 도 · 부호 반전 3 회로
        #   3.15 m 에서 못 벌리던 것이 22.9 도 · 0 회로 3.5 m 를 벌리고 복귀한다.
        dist = math.hypot(local_x, local_y)
        steer = math.atan2(2.0 * self.cfg['wheelbase'] * local_y, dist * dist)

        # 정지 상태에서 제자리 타각을 막는다
        if speed_kmh < STEER_FADE_KMH:
            steer *= max(0.0, speed_kmh / STEER_FADE_KMH)
        return steer

    @staticmethod
    def _lookahead(path, x, y, yaw_deg, lfd):
        """경로에서 전방 lfd 만큼 떨어진 첫 점. `ad/pure_pursuit.py` 와 같은 규칙이다.

        호길이가 아니라 **차량에서 잰 직선거리**로 고른다. 회피 경로는 기준 경로를
        횡으로 민 것이라 호길이가 그대로 남아 있어서, 호길이로 고르면 벌린 만큼
        앞을 덜 보게 된다.
        """
        yaw = math.radians(yaw_deg)
        cos_y, sin_y = math.cos(-yaw), math.sin(-yaw)
        for point in path:
            dx, dy = point[0] - x, point[1] - y
            if cos_y * dx - sin_y * dy <= 0.0:            # 뒤에 있는 점
                continue
            if math.hypot(dx, dy) >= lfd:
                return point
        return path[-1] if len(path) else None

    def _point_at(self, s):
        if not self.path:
            return None
        s = max(0.0, min(self.cum[-1], s))
        return self.path[self._index_at(s)]
