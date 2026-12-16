# -*- coding: utf-8 -*-
"""차량 큐 — 언제 어느 NPC 에 무엇을 시킬지 (S15P21A205-227).

시연 5단계가 이것이다. *"신호제어를 통해 모든 차들이 신호에서 대기, 교차로에서
추가 NPC 들을 생성해 신호 대기하는 동안 지나가도록 한다."* 지금까지 NPC 는
시나리오가 뜰 때 한꺼번에 출발했고 그 뒤에 손댈 수 있는 곳은 도착 판정 하나뿐이라
(`runtime/npc.py`), **그 장면의 시점을 맞출 수가 없었다.**

구간 주입 · 신호 계획과 같은 모양이다. 새로 깔 배관은 외부 신호 하나뿐이다.

    설정   `config['cues']`         `config['zones']`    `config['signal_plan']`
    판정   여기                      `runtime/zones`      `runtime/signal_plan`
    실행   `runtime/npc` 의 go/halt  `sim.world.inject`   `SignalControl.set`
    루프   `cues.step(...)`          `zones.step(s)`      `plans.step(s, kmh)`

## 트리거는 **(기준 사건, 지연)** 한 쌍이다

'신호' 와 '외부' 를 종류로 나누는 안을 접었다. 그러면 "외부 신호가 온 뒤 2초" 를
적을 자리가 없다 — POLICE 가 팝업 확정 직후가 아니라 조금 뒤에 출발해야 장면이
자연스러운데 그게 안 써진다. 기준 사건 네 가지에 지연을 곱하는 편이 같은 칸 수로
더 많은 장면을 덮는다.

    AT_S           SUSPECT 가 경로상 그 지점을 지났다      7단계 차선 변경 옆 NPC
    AFTER_SIGNAL   신호 계획 N 이 적색을 건 그 틱          5단계 교차 NPC
    AFTER_STOP     SUSPECT 가 섰다                        5단계 (이쪽이 확실하다)
    AFTER_ZONE     SUSPECT 가 주입 구간을 빠져나왔다        시연 — 첫 구간 끝에 추적(TRACK_SUSPECT)
    EXTERNAL       밖에서 켰다                            10단계 POLICE 출동

`AFTER_SIGNAL` 과 `AFTER_STOP` 을 둘 다 두는 까닭은 `SignalPlanRunner` 가
`from_stop` 을 둔 까닭과 같다. 적색을 건 시점부터 재면 SUSPECT 가 아직 60 m 밖이라
교차 차량이 **빈 교차로를 지나간다** (60 m · 25 km/h = 8.6초).

## 한 틱의 사건은 그 틱에 **전부** 본다

명령은 한 틱에 하나만 내보낸다 (`SignalPlanRunner.step` 과 같은 까닭 — 받는 쪽이
gRPC 를 부른다). 그런데 기준 사건까지 하나만 보면 안 된다. 외부 신호와 신호 계획
발동은 **그 틱에만 들어오고 다음 틱에는 없기** 때문이다. 먼저 걸린 큐 하나를
내보내고 돌아가면 같은 신호를 기다리던 나머지 큐는 영영 안 걸린다.

그래서 ① 기준 사건을 전부 보아 시계를 켜고, ② 그중 지연이 지난 것 하나를 낸다.
나머지는 다음 틱에 나간다.

## `AFTER_STOP` 은 **한 번 움직인 뒤부터** 본다

주행 루프 첫 틱의 SUSPECT 속도는 0 이다. 그대로 두면 모든 `AFTER_STOP` 큐가
출발도 하기 전에 걸려, 교차 차량이 시나리오 시작과 함께 지나가 버린다. 그래서
`MOVING_KMH` 를 한 번 넘긴 뒤에야 정지를 본다.

## 한 주행에 한 번만 발동한다

`ZoneRunner` 와 달리 되풀이하지 않는다. 큐는 장면을 만드는 것이고, 같은 차에 같은
명령이 두 번 나가면 두 번째는 대개 아무 일도 하지 않거나(이미 달리는 차에 GO)
장면을 망친다(지나간 차를 다시 세움).
"""
from __future__ import annotations

import time

# 이 속도 아래면 "섰다" 로 본다 [km/h]. `runtime/signal_plan.STOP_KMH` 와 같은
# 값이고 같은 근거다 — 기어 D 크리핑이 2 km/h 쯤이라 그보다 낮게 잡는다.
STOP_KMH = 1.0

# `AFTER_STOP` 이 정지를 보기 시작하려면 한 번 이만큼 넘겨야 한다 [km/h].
# 크리핑(2 km/h)을 "움직였다" 로 세면 안 되므로 넉넉히 위에 둔다.
MOVING_KMH = 5.0

# 상태.
ARMED = 'ARMED'        # 기준 사건을 기다린다
WAITING = 'WAITING'    # 사건이 났다. 지연을 세는 중
FIRED = 'FIRED'        # 내보냈다. 한 주행에 한 번이다


class CueRunner:
    """큐 목록을 들고 매 틱 "지금 할 것" 을 알려준다.

    시간은 주입한 쪽에서 받는다(테스트에서 고정하기 위해). `sim` 도 `NpcTraffic`
    도 모른다 — 돌려주는 dict 를 받은 쪽이 실행한다.
    """

    def __init__(self, cues, now=None):
        self.cues = []
        for index, cue in enumerate(cues or []):
            self.cues.append({
                'index': index,
                # SUSPECT 에 거는 동작(TRACK_SUSPECT)은 대상 NPC 가 없다 — None 그대로 둔다.
                'target': None if cue.get('target') is None else int(cue['target']),
                'trigger': cue['trigger'],
                's': cue.get('s'),
                'plan': cue.get('plan'),
                'name': cue.get('name'),
                'zone': cue.get('zone'),
                'delay_sec': float(cue.get('delay_sec') or 0.0),
                'action': cue['action'],
                'speed_kmh': cue.get('speed_kmh'),
                'state': ARMED,
                'armed_at': None,
                'fired_at': None,
            })
        self._now = now or time.monotonic
        self._moved = False          # SUSPECT 가 한 번이라도 움직였는가

    def step(self, s, kmh, signal_order=None, external=(), zone_exits=()):
        """할 일 하나를 돌려준다. 없으면 None.

            s              SUSPECT 의 경로상 위치. 주입 구간과 같은 자(`base_s`)
            kmh            SUSPECT 속도
            signal_order   이번 틱에 `SignalPlanRunner.step` 이 낸 명령 (없으면 None)
            external       이번 틱에 들어온 외부 신호 이름들
            zone_exits     이번 틱에 빠져나온 주입 구간 번호들(`ZoneRunner.exited`)

        돌려주는 dict 를 그대로 실행하면 된다 (`runner._run_cue`).
        """
        now = self._now()
        if kmh is not None and kmh >= MOVING_KMH:
            self._moved = True

        # ① 기준 사건을 **전부** 본다. 머리말의 까닭.
        for cue in self.cues:
            if cue['state'] != ARMED:
                continue
            if self._triggered(cue, s, kmh, signal_order, external, zone_exits):
                cue['state'] = WAITING
                cue['armed_at'] = now

        # ② 그중 지연이 지난 것 하나를 낸다. 나머지는 다음 틱이다.
        for cue in self.cues:
            if cue['state'] != WAITING:
                continue
            if now - cue['armed_at'] < cue['delay_sec']:
                continue
            cue['state'] = FIRED
            cue['fired_at'] = now
            return self._order(cue, s, now)
        return None

    def _triggered(self, cue, s, kmh, signal_order, external, zone_exits=()):
        trigger = cue['trigger']
        if trigger == 'AT_S':
            return s is not None and cue['s'] is not None and s >= cue['s']
        if trigger == 'AFTER_SIGNAL':
            return bool(signal_order
                        and signal_order.get('phase') == 'RED'
                        and signal_order.get('index') == cue['plan'])
        if trigger == 'AFTER_STOP':
            # 출발 전의 0 km/h 를 정지로 세지 않는다. 머리말의 까닭.
            return self._moved and kmh is not None and kmh <= STOP_KMH
        if trigger == 'EXTERNAL':
            return cue['name'] in (external or ())
        if trigger == 'AFTER_ZONE':
            # 구간 빠져나옴도 그 틱에만 있다 — 외부 신호와 같은 까닭으로 ① 에서 전부 본다.
            return cue['zone'] in (zone_exits or ())
        return False

    def _order(self, cue, s, now):
        return {
            'index': cue['index'],
            'target': cue['target'],
            'zone': cue['zone'],
            'action': cue['action'],
            'speed_kmh': cue['speed_kmh'],
            'trigger': cue['trigger'],
            's': s,
            # 기준 사건부터 실제로 나가기까지 걸린 시간. 지연을 그대로 적지 않는
            # 까닭은 30 Hz 틱이라 늘 조금 넘기 때문이다 — 기록에서 "몇 초 뒤에
            # 나갔나" 를 되짚을 때 쓰는 것은 이쪽이다.
            'waited': round(now - cue['armed_at'], 2),
        }

    @property
    def active(self):
        """지금 시계가 도는 큐 index. 없으면 None. 기록에 남는다."""
        for cue in self.cues:
            if cue['state'] == WAITING:
                return cue['index']
        return None

    def summary(self):
        """화면과 기록에 넘길 큐 상태 — 남은 시간까지 준다."""
        now = self._now()
        out = []
        for cue in self.cues:
            remain = None
            if cue['state'] == WAITING:
                remain = round(max(0.0, cue['delay_sec'] - (now - cue['armed_at'])), 1)
            out.append({'index': cue['index'], 'target': cue['target'],
                        'trigger': cue['trigger'], 'action': cue['action'],
                        'state': cue['state'], 'remain': remain})
        return out

    def external_names(self):
        """이 시나리오가 실제로 기다리는 외부 신호 이름들.

        화면이 버튼을 **걸린 것만** 그릴 수 있게 한다. 쓰지도 않는 신호 버튼이
        떠 있으면 눌러 놓고 왜 아무 일도 안 나는지 찾게 된다.
        """
        return sorted({cue['name'] for cue in self.cues
                       if cue['trigger'] == 'EXTERNAL' and cue['name']})
