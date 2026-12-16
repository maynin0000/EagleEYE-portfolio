# -*- coding: utf-8 -*-
"""신호 계획 — SUSPECT 가 다가오면 적색으로 바꾸고, 일정 시간 뒤 되돌린다.

시연 5단계가 이것이다. *"SUSPECT 는 이상주행을 하고, 그때 신호제어를 통해 모든
차들이 신호에서 대기, 교차로에서 추가 NPC 들이 지나가도록 한다."* 사람이 화면에서
색을 누르는 것(`runtime/signals.py`)으로는 **같은 장면이 두 번 나오지 않는다** —
누르는 시점이 매번 다르기 때문이다.

이 모듈은 **언제**만 정한다. 실제로 거는 것은 `SignalControl` 이고, 붙들고
되읽는 것도 그쪽이 이미 한다 (1 Hz 스레드). 여기서 새로 깔 배관은 없다.

## 이상주행 주입과 같은 자로 잰다

    설정   `config['signal_plan']`          `config['zones']`
    판정   여기                              `runtime/zones.ZoneRunner`
    실행   `SignalControl.set` / `.release`  `sim.world.inject`
    루프   `plan.step(s, kmh)`               `zones.step(s)`

**경로상 호길이 s 로 판정한다.** 좌표 거리로 하면 순환로에서 차가 같은 지점
근처를 두 번 지날 때 엉뚱하게 발동한다 (`zones.py` 와 같은 판단).

발동 지점은 사람이 찍지 않는다. 주 신호가 맡은 **정지선의 s** 에서 `lead_m` 을
뺀 값이다 (`resolve`). 정지선의 s 는 SUSPECT 신호 정지가 이미 계산해 둔다
(`ad/stoplines.py`, S15P21A205-232).

## 시간은 SUSPECT 가 **선 뒤부터** 잰다

발동 시점부터 재면 시연이 안 된다. 60 m 를 25 km/h 로 오는 데 8.6 초가 걸려,
10 초를 걸어 두면 차가 서자마자 초록이 된다 — 대기하는 그림이 안 나온다.
그래서 `from_stop` 이 기본이고, 안 서는 경우를 대비해 발동 뒤 `max_wait_sec`
상한을 둔다.

## 타이머를 끌 수 있다

`timer: false` 면 되돌리지 않고 적색을 계속 붙든다. 시나리오가 끝날 때
(`runner._shutdown` 의 `release`) 나 화면에서 `자동` 을 누를 때 풀린다. 차를
세워 둔 채 다른 것을 확인하거나, 되돌리는 시점을 사람이 정하고 싶을 때 쓴다.
**상한(`max_wait_sec`)도 걸지 않는다** — 끈 것은 사람의 뜻이다.

## 되돌린 색도 붙든다

`release` 하지 않고 녹색을 **걸어서** 붙든다. 풀어 주면 교차로 주기에 맡겨져
시연 후반에 다시 적색이 될 수 있다. 1분짜리 시연에서는 이쪽이 안정적이다.
시나리오가 끝날 때 `SignalControl.release()` 로 한꺼번에 푼다.
"""
from __future__ import annotations

import time

# 이 속도 아래면 "섰다" 로 본다 [km/h]. 기어 D 크리핑이 2 km/h 쯤이라
# (`runner.STALL_KMH` 와 같은 근거) 그보다 낮게 잡는다.
STOP_KMH = 1.0

# 상태.
ARMED = 'ARMED'        # 아직 발동하지 않았다
HELD = 'HELD'          # 적색을 걸어 두었다
DONE = 'DONE'          # 되돌렸다. 한 주행에 한 번만 발동한다


class SignalPlanRunner:
    """계획 목록을 들고 매 틱 "지금 할 것" 을 알려준다.

    시간은 주입한 쪽에서 받는다(테스트에서 고정하기 위해). `sim` 도 `SignalControl`
    도 모른다 — 돌려주는 dict 를 받은 쪽이 실행한다.
    """

    def __init__(self, plans, now=None):
        self.plans = []
        for index, plan in enumerate(plans or []):
            if plan.get('s_trigger') is None:
                continue                      # 경로 위에 정지선이 없는 계획은 건너뛴다
            self.plans.append({
                'index': index,
                'lights': [dict(light) for light in plan['lights']],
                's_trigger': float(plan['s_trigger']),
                'timer': bool(plan.get('timer', True)),
                'hold_sec': float(plan['hold_sec']),
                'max_wait_sec': float(plan['max_wait_sec']),
                'from_stop': bool(plan['from_stop']),
                'state': ARMED,
                'fired_at': None,
                'stopped_at': None,
            })
        self._now = now or time.monotonic

    def step(self, s, kmh):
        """경로상 위치 s · 속도에서 할 일을 돌려준다. 없으면 None.

        한 틱에 하나만 돌려준다. 계획 둘이 같은 틱에 걸릴 일은 사실상 없고,
        받는 쪽(주행 루프)이 gRPC 를 부르므로 한 틱에 여러 번 부르지 않는 편이
        낫다 — 다음 틱에 나머지가 나온다.
        """
        now = self._now()
        for plan in self.plans:
            if plan['state'] == ARMED:
                if s < plan['s_trigger']:
                    continue
                plan['state'] = HELD
                plan['fired_at'] = now
                return self._order(plan, 'RED', s)

            if plan['state'] != HELD:
                continue
            if plan['stopped_at'] is None and kmh is not None and kmh <= STOP_KMH:
                plan['stopped_at'] = now
            if not plan['timer']:
                # 타이머가 꺼져 있다. 시나리오가 끝나거나 사람이 `자동` 을 누를
                # 때까지 붙든다. 상한도 걸지 않는다 — 끈 것은 사람의 뜻이다.
                continue
            base = (plan['stopped_at'] if plan['from_stop'] else plan['fired_at'])
            held_enough = base is not None and now - base >= plan['hold_sec']
            timed_out = now - plan['fired_at'] >= plan['max_wait_sec']
            if not (held_enough or timed_out):
                continue
            plan['state'] = DONE
            order = self._order(plan, 'GREEN', s)
            # 안 서서 상한에 걸린 것인지 남긴다. 기록에서 "왜 벌써 초록이지" 를
            # 되짚을 수 있어야 한다.
            order['timed_out'] = bool(timed_out and not held_enough)
            return order
        return None

    def _order(self, plan, phase, s):
        key = 'red' if phase == 'RED' else 'green'
        return {
            'index': plan['index'],
            'phase': phase,
            'lights': [{'id': light['id'], 'color': light[key]}
                       for light in plan['lights']],
            's': s,
            'waited': (None if plan['stopped_at'] is None
                       else round(self._now() - plan['stopped_at'], 1)),
        }

    @property
    def active(self):
        """지금 적색을 걸어 둔 계획 index. 없으면 None. 기록에 남는다."""
        for plan in self.plans:
            if plan['state'] == HELD:
                return plan['index']
        return None

    def summary(self):
        return [{'index': p['index'], 'state': p['state'],
                 'lights': [light['id'] for light in p['lights']]}
                for p in self.plans]


def resolve(plans, stop_line_map, lights_on_route=None):
    """계획마다 발동 지점 `s_trigger` 를 채운다. **원본을 고치지 않는다.**

    주 신호(첫 번째)가 맡은 정지선을 찾아 그 `s` 에서 `lead_m` 을 뺀다. 경로 위에
    그 신호의 정지선이 없으면 `s_trigger` 는 None 이고, 화면이 그것을 표시한다
    (구간이 경로에서 벗어났을 때와 같은 처리다 — `app._fill_zone_geometry`).

    `lights_on_route` 를 주면 그 신호들만 정지선을 가진 것으로 본다. 테스트에서
    지도 없이 쓰기 위한 것이다.
    """
    out = []
    lines = list(getattr(stop_line_map, 'stop_lines', ()) or ())
    for plan in (plans or []):
        filled = dict(plan)
        filled['s_trigger'] = None
        filled['s_stop_line'] = None
        filled['off_route'] = True
        lights = plan.get('lights') or []
        if not lights:
            out.append(filled)
            continue
        primary = lights[0]['id']
        if lights_on_route is not None:
            found = lights_on_route.get(primary)
        else:
            found = next((line.s for line in lines
                          if primary in (line.light_ids or ())), None)
        if found is not None:
            filled['s_stop_line'] = round(float(found), 2)
            # 경로 시작보다 앞이면 0 으로 붙인다. 출발하자마자 발동한다 —
            # 발동하지 않는 것보다 낫다. 화면은 s_stop_line 으로 알 수 있다.
            filled['s_trigger'] = round(
                max(0.0, float(found) - float(plan['lead_m'])), 2)
            filled['off_route'] = False
        out.append(filled)
    return out
