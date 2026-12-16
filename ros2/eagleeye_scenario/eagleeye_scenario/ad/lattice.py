# -*- coding: utf-8 -*-
"""회피 계획기에 우리 규칙을 얹는다 — 원본을 고치지 않고 **감싸서**.

`reference/morai_standard` 는 손대지 않는다. 원본 `LatticePlanner` 를 상속해
`plan()` 앞뒤에만 우리 규칙을 붙이고, 그 안의 후보 생성·충돌 판정·복귀 램프는
전부 원본 것을 그대로 쓴다. 상수도 베껴 적지 않는다 — `RETURN_EPSILON` 처럼
판정에 쓰는 값은 원본 클래스에서 그대로 읽는다.

SUSPECT(`ad/driver.py`)와 PATROL(`runtime/patrol.py`)이 **같은 것을 쓴다.**
두 차가 다른 기준으로 장애물을 보면 같은 상황에서 거동이 갈린다.

## 무엇을 얹는가

### ① 후보 경로와 만날 수 없는 객체를 빼고 넘긴다 (`ad/obstacles.py`)

예전에는 이 필터를 PATROL 만 썼다. SUSPECT 는 원본 `AutonomousDriving.execute()`
를 그대로 돌리는데 **같은 객체 목록을 ACC(종방향)도 보기 때문에** 목록을 통째로
거를 수 없었다 (`backup/README.md`). 계획기 쪽으로 올리면 그 문제가 없다 —
거르는 것은 횡방향 계획의 입력뿐이고, ACC 는 `execute()` 안에서 전체 목록을
그대로 받는다.

### ② 실제로 비껴가는 중이 아니면 기준 경로를 그대로 돌려준다

원본 `plan()` 은 전방에 객체가 하나라도 있으면 회피를 하지 않더라도
(`best_offset == 0.0`) 후보 생성 경로를 탄다. 그 후보는

    _offset_path(local_path, ..., current_lateral, transition)

라서 **경로의 시작점이 기준선이 아니라 차가 지금 있는 자리다.** 지금 횡편차가
그대로 경로에 실려 나가고, pure pursuit 은 그 차이만큼을 오차로 보지 못한다.

전방주시거리(lfd)가 램프(transition) 안쪽에 있으면 보이는 비율은
`smoothstep(lfd / transition)` 뿐이다 — 40 km/h 에서 lfd 7.2 m · 램프 40 m 면
**9 %.** pure pursuit 에 적분항이 없으므로 지속 외란에 대한 정상상태 오차가
그대로 10 배가 된다.

    S15P21A205-241 재현 (원본 클래스 + 자전거 모델, 40 km/h)
        초기 오차 0.5 m 수렴        전방 차 없음 1.0 s   -> 있음 11.4 s
        조향 바이어스 0.3° 정상상태  0.047 m             -> 0.500 m

    실측 runs/20260924-194457-scenario (주입 이벤트 0건 = 정상 주행)
        t= 0 s  cte -0.001   전방에 NPC 둘 (횡 +19.7 m · +27.5 m — 다른 도로)
        t=20 s  cte -1.117   같은 둘이 계속 전방 반평면에 있다
        t=29 s  cte -0.214   전방 반평면이 비었다
        t=40 s  cte -0.151   그대로 안정

    화면에서는 차가 차선 중앙이 아니라 차선 경계선에 붙어 달리는 것으로 보인다.

①만으로도 대부분 사라지지만(멀리 있는 차가 목록에서 빠진다) ②를 같이 둔다.
**진짜 앞차가 있지만 비껴갈 필요는 없는 경우**가 남기 때문이다 — 그때도 회피를
하지 않는 이상 경로를 옆으로 밀 이유가 없다.

같은 이유로 `speed_limit` 도 턴다. 원본은 `best_offset == 0.0` 이어도
`best_offset - current_lateral` 로 상한을 계산하는데, 비껴가지 않는다면 그것은
**추종 오차를 기동 진폭으로 착각해 만든 상한**이다 (`ad/obstacles.py` 의
`speed_limit` 이 다루는 것과 같은 병이다).

### ③ 복귀 표시가 걸린 채 굳지 않게 한다

원본은 `returning` 을 `_return_to_path` 에서만 턴다. 그 자리는 전방이 비어야
닿으므로, 앞차가 계속 있으면 다 돌아온 뒤에도 표시가 남는다. 원본이 쓰는 그
문턱(`RETURN_EPSILON`)으로 같이 턴다 — 판정 규칙을 새로 만들지 않는다.
"""
from __future__ import annotations

import numpy as np

from . import LatticePlanner
from . import obstacles


class ScenarioLatticePlanner(LatticePlanner):
    """원본 회피 계획기 + 우리 규칙. 상태·설정은 전부 원본 것이다."""

    # `plan()` 이 실제로 넘긴 객체 목록. `obstacles.speed_limit` 이 이것을 받아야
    # 한다 — 거기서 빠진 객체는 어떤 후보와도 충돌하지 않아 비켜날 대상이 아니다.
    # 인스턴스가 만들어지기 전에 읽힐 수 있어 클래스 기본값을 둔다.
    avoid_objects = ()

    def plan(self, local_path, dynamic_object_list, vehicle_state,
             traffic_light_list=(), lane=None, go_signal=False):
        self.avoid_objects = obstacles.for_lattice(
            self, local_path, dynamic_object_list, vehicle_state, lane)
        path = super().plan(local_path, self.avoid_objects, vehicle_state,
                            traffic_light_list, lane=lane, go_signal=go_signal)

        if self.selected_offset != 0.0 or len(local_path) < 2:
            return path
        # 여기부터는 옆으로 벌린 것이 없다. 남은 것은 복귀 중인지뿐이다.
        if self.returning and self._lateral(local_path, vehicle_state) < self.RETURN_EPSILON:
            self.returning = False
        if self.returning:
            return path                 # 복귀 램프는 원본 것을 그대로 쓴다
        self.speed_limit = None
        return local_path

    @classmethod
    def _lateral(cls, local_path, vehicle_state):
        """기준 경로에서 얼마나 벗어나 있는가 [m]. 원본이 재는 것과 같은 방법이다.

        법선은 원본 `_frame` 에게 묻는다. 여기서 다시 구하면 원본이 경로 프레임을
        바꿀 때 두 값이 조용히 갈린다.
        """
        normals, _arc = cls._frame(local_path)
        return abs(float(np.dot(
            np.asarray(vehicle_state.position) - np.asarray(local_path[0]), normals[0])))
