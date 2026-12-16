# -*- coding: utf-8 -*-
"""회피 계획에 넘길 장애물 고르기 — **SUSPECT 와 PATROL 이 같이 쓴다.**

부르는 자리는 회피 계획기 자신이다 (`ad/lattice.py`, S15P21A205-241). 한동안
PATROL 만 썼다 — SUSPECT 는 원본 `AutonomousDriving.execute()` 를 그대로 돌리고
(S15P21A205-198) 그 안에는 필터를 끼울 자리가 없었다. 같은 객체 목록을
ACC(종방향)도 보기 때문에 목록을 통째로 거르면 100 m 앞 정체를 보고 미리
감속하지 못한다. 계획기 쪽으로 올리면 그 문제가 없다 — 거르는 것은 횡방향
계획의 입력뿐이고, ACC 는 `execute()` 안에서 전체 목록을 그대로 받는다.

`lattice_planner.plan()` 은 받은 객체 중 전방에 있는 것을 전부 "장애물" 로 센다
(`_is_ahead` 는 차량 좌표계의 x 부호만 본다 — 거리 제한도 횡방향 제한도 없다).
그런데 그 목록이 비어 있는지 여부가 **기준 경로로 복귀할지를 결정한다.**

    if not obstacles:
        return self._return_to_path(local_path, vehicle_state)   # 복귀하는 유일한 통로

그래서 100 m 앞을 다른 차로로 달리는 NPC 한 대가 복귀를 영영 막는다. 그 뒤로는
후보 비용 비교만 도는데, 유지 비용(keep_cost_gain 2.0)이 오프셋 비용(1.0)보다
커서 **비어 있는 원래 차로로 돌아가는 것이 남의 차로에 머무는 것보다 두 배
비싸다.** 한 번 벌린 오프셋이 그대로 굳는다.

    2026-09-15 실측 (`runs/20260915-134459-scenario`)
      경로 246 m 중 s=34 m 에서 회피 시작, **s=242 m 까지 오프셋 3.5 유지**
      SUSPECT 실제 횡편차 3.46 m · PATROL 3.43 m 로 끝까지 좌측 차로 주행
      같은 날 `runs/20260915-130000-scenario` 는 앞이 비는 순간(t=18.4 s)
      오프셋이 0 으로 떨어지고 횡편차도 3.49 -> -0.03 m 로 복귀했다
      (복귀 로직 자체는 정상이다. 목록이 비지 않는 것이 문제다)

여기서 **후보 경로와 만날 수 없는 객체를 빼서** 그 목록을 정상으로 되돌린다.
판정은 플래너가 실제로 만드는 후보의 도달 범위로 한다 — 상수를 베껴 적지 않고
플래너에게 물어보므로, 후보 폭이 바뀌면 이 필터도 같이 바뀐다.

    도달 범위 = max(오프셋 비율) x 차선 폭 + 충돌 반경

국소 경로의 어느 점에서도 이보다 멀리 있는 객체는 어떤 후보 경로와도 충돌
판정이 날 수 없다(`_is_collision` 이 후보점과의 거리로만 판정한다). 그런 객체가
목록에 있어서 하는 일은 복귀를 막는 것뿐이다.

**회피 시작 시점은 이 필터로 달라지지 않는다.** 창(국소 경로) 밖 객체는 지금도
어떤 후보와도 충돌하지 않아 오프셋을 만들지 못한다. 실측에서도 회피는 장애물이
창에 들어온 바로 그 시점에 시작했다 — 정지 NPC 가 s=58.5 m, 첫 오프셋이
s=32.0 m 로 거리 26.5 m — 그때의 지평(25 m)과 같다.

**ACC 에는 전체 목록을 그대로 넘긴다.** 100 m 앞 정체를 보고 미리 감속하는 것은
종방향이 할 일이다. 여기서 거르는 것은 횡방향 계획의 입력뿐이다.

**이 필터만으로는 부족하다.** 목록이 비면 복귀하지만, 진짜 앞차가 있고 비껴갈
필요는 없는 경우에는 목록이 비지 않는다. 그때도 경로가 차의 현재 횡위치에
붙는 것을 `ad/lattice.py` 가 따로 막는다.

## 느린 것만 비껴간다

`lattice_planner` 는 장애물의 **속도를 보지 않는다.** 경로 위에 있으면 멈춰 선
차든 나와 같은 속도로 달리는 차든 똑같이 "막혔다" 로 보고 옆으로 나간다.

계획 지평이 25 m 였을 때는 ACC 가 먼저 감속해 버려서 이 성질이 잘 드러나지
않았다. 지평을 50 m 로 늘리자 **앞서 달리는 차까지 추월하기 시작한다** — 40 km/h
로 달리며 30 km/h 앞차를 만나면 오프셋 3.5 m 를 낸다(실측). 정상 주행 데이터에
추월이 섞이면 판별기가 그것을 정상으로 배운다.

그래서 **나보다 충분히 느린 것만** 회피 대상으로 넘긴다. 그보다 빠른 앞차는
목록에서 빠지고 ACC 가 뒤따른다. 실측으로 정지 NPC 회피는 그대로고(51 m 앞에서
시작, 29.6 km/h 로 통과) 30 km/h 앞차 추월만 사라진다.
"""
from __future__ import annotations

import math

import numpy as np

# 회피 대상으로 볼 상대 속도. 이보다 빠른 앞차는 비껴가지 않고 뒤따른다.
#   비율만 쓰면 내가 느릴 때(회피 직전 감속 중) 정지 차량까지 빠진다 —
#   0.5 x 2 km/h = 1 km/h 보다 빠른 것은 전부 제외되기 때문이다. 그래서 하한을 둔다.
SLOW_RATIO = 0.5
SLOW_ABS = 1.0          # m/s (3.6 km/h). 사실상 멈춘 것은 늘 회피 대상이다


def for_lattice(planner, local_path, objects, vehicle_state, lane=None):
    """`planner` 가 만들 후보 경로와 만날 수 있는, **나보다 느린** 객체만 남긴다.

    `local_path` 는 플래너에 넘길 그 경로여야 한다 — 다른 구간으로 판정하면
    거르는 범위가 어긋난다. `lane` 은 그 구간의 차선 정보(`mgeo/lanes.py`)로,
    없으면 플래너의 기본 폭을 쓴다(플래너의 후보 생성 규칙과 같다).
    """
    if not len(local_path) or not objects:
        return list(objects)

    width = lane.width if lane is not None else planner.default_lane_width
    reach = max(planner.lane_offset_ratios or [1.0]) * width + planner.collision_radius
    slow_enough = max(SLOW_ABS, SLOW_RATIO * abs(vehicle_state.velocity))

    path = np.asarray(local_path, dtype=float)
    out = []
    for obj in objects:
        if obj.velocity >= slow_enough:
            continue
        distance = np.min(np.hypot(path[:, 0] - obj.position.x,
                                   path[:, 1] - obj.position.y))
        if distance <= reach:
            out.append(obj)
    return out


def _lateral(path, x, y):
    """경로에 대한 부호 있는 횡방향 거리.

    **차체 기준으로 재면 안 된다.** 30 m 앞 장애물은 헤딩이 5 도만 틀어져도 차체
    기준 횡방향이 2.6 m 로 잡혀, 아직 제 차로에 있는데도 "비켰다" 가 된다
    (첫 구현에서 실제로 t=12.6 대신 t=11.2 에 풀렸다). 경로를 기준으로 재면
    헤딩과 무관하다.
    """
    best, best_d = 0.0, float('inf')
    for a in range(len(path) - 1):
        ax, ay = path[a][0], path[a][1]
        ex, ey = path[a + 1][0] - ax, path[a + 1][1] - ay
        length2 = ex * ex + ey * ey
        if length2 < 1e-12:
            continue
        u = max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / length2))
        px, py = ax + u * ex, ay + u * ey
        d = (px - x) ** 2 + (py - y) ** 2
        if d < best_d:
            best_d = d
            length = math.sqrt(length2)
            best = ((x - ax) * ey - (y - ay) * ex) / length
    return best


def speed_limit(planner, local_path, objects, vehicle_state):
    """회피가 걸어 둔 속도 상한. **이미 비켜났으면 None 이다.**

    `lattice_planner` 는 기동을 감당할 속도를 같이 내놓는다. 계산은

        상한 = 램프 길이 x sqrt(sharp_lateral_accel / (6 x 남은 횡방향))

    인데, 두 입력이 **장애물에 다가갈수록 함께 0 으로 수축한다.** 램프는 장애물
    앞에서 끝나야 하므로 남은 거리에 묶이고(`_transition_length`), 남은 횡방향은
    기동이 끝나면 추종 오차만 남는다. 그래서 다 비켜난 뒤에도 상한이 계속 나오고,
    그 값은 **추종 오차를 0 으로 나눈 것**이다.

        2026-09-15 실측 (`runs/20260915-171741-scenario`, 40 km/h, 정지 NPC 1대)
          t=12.15  남은 횡방향 0.03 m  <- 기동은 여기서 끝났다
          t=12.49  남은 0.20 m · 램프 0.80 m -> 상한  5.9 km/h
          t=12.65  남은 0.24 m · 램프 0.50 m -> 상한  3.3 km/h
          남은 값이 0 을 지나가느라 상한이 14.0 -> 39.1 -> 20.5 -> 5.9 로 튄다.

        SUSPECT 는 PID 가 느려 32.8 km/h 까지만 떨어졌지만 PATROL 은 끝까지 끌려가
        36 -> 5 km/h 로 뭉개졌고 추적 간격이 13.5 -> 34 m 로 벌어졌다.

    **비켜나는 일이 이미 끝났는지는 실제로 벌어진 거리로 판단한다.** 장애물까지의
    횡방향 거리가 플래너의 `collision_radius` 를 넘었으면 그 기동은 목적을 달성한
    것이다 — 남은 오프셋은 모양만 채우는 값이고, 그것 때문에 감속할 이유가 없다.
    판정에 쓰는 반경을 상수로 베껴 적지 않고 플래너에게 묻는 것은 `for_lattice`
    와 같은 이유다. 후보 폭이 바뀌면 이 판정도 같이 바뀐다.

    **종방향 거리는 보지 않는다.** 50 m 앞이든 1 m 앞이든, 옆으로 충분히 벌어졌다면
    기동은 끝난 것이다. 아직 덜 벌어졌으면(횡방향 < 반경) 상한은 그대로 나간다 —
    기동 도중에 가속해서 계획한 궤적을 못 따라가는 것을 막는 원래 목적이다.

    `objects` 는 lattice 에 넘긴 그 목록이어야 한다(`for_lattice` 의 결과).
    거기서 빠진 객체는 어떤 후보와도 충돌하지 않으므로 비켜날 대상이 아니다.
    """
    limit = planner.speed_limit
    if limit is None or not objects or len(local_path) < 2:
        return limit

    mine = _lateral(local_path, vehicle_state.position.x, vehicle_state.position.y)
    clearance = min(abs(mine - _lateral(local_path, o.position.x, o.position.y))
                    for o in objects)
    return None if clearance >= planner.collision_radius else limit
