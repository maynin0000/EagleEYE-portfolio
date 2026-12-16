# -*- coding: utf-8 -*-
"""이상주행 주입 구간 — 언제 어떤 외란을 쏠지 정한다.

**판정은 경로상 호길이(s)로 한다.** 좌표 거리로 하면 순환로에서 차가 같은 지점
근처를 두 번 지날 때 엉뚱하게 발동한다. s 는 경로를 따라 단조 증가하므로 그런 일이
없다.

구간 안에 있는 동안 `interval` 초마다 펄스를 한 발씩 쏜다. 구간 길이가 0 이면
(시작과 끝을 같은 곳에 찍은 경우) 그 지점을 지날 때 한 발만 나간다.

사행은 **부호를 번갈아** 쏜다. 한쪽으로만 주면 사행이 아니라 이탈이 된다.

**구간을 빠져나온 틱을 알린다**(`exited`). 차량 큐의 `AFTER_ZONE` 이 이것을 기준 사건으로 쓴다 — 시연에서
첫 주입 구간이 끝나는 때에 SUSPECT 추적을 건다. 한 번 들어갔다가 **앞으로**(s 가 끝을 넘어) 나갈 때 한 번만
나온다. 뒤로 물러나 나가는 것은 세지 않고, 출발부터 이미 지나 있던 구간도 세지 않는다. 정상 주행(NONE)
구간은 쏘지는 않아도 빠져나옴은 센다 — 장면의 기준으로만 찍은 구간일 수 있다.
"""
from __future__ import annotations

import time

from .config import DISTURBANCE_TYPES

# 길이 0 인 구간을 지나칠 때 놓치지 않기 위한 여유 [m].
# 30 Hz 로 40 km/h 면 한 틱에 0.37 m 를 간다. 그보다 넉넉히 둔다.
POINT_ZONE_TOLERANCE = 2.0


class ZoneRunner:
    """구간 목록을 들고 매 틱 "지금 쏠 것" 을 알려준다.

    시간은 주입한 쪽에서 받는다(테스트에서 고정하기 위해).
    """

    def __init__(self, zones, now=None):
        self.zones = []
        # 빠져나옴을 세는 구간 — 쏘지 않는 정상 주행(NONE)도 넣는다. index → {'s_start', 's_end', 'entered', 'passed'}
        self.bounds = {}
        self.exited = []                      # 이번 틱에 앞으로 빠져나온 구간 index
        for index, zone in enumerate(zones or []):
            if zone.get('s_start') is None:
                continue                      # 경로에 투영되지 않은 구간은 건너뛴다
            self.bounds[index] = {'s_start': float(zone['s_start']), 's_end': float(zone['s_end']),
                                  'entered': False, 'passed': False}
            spec = DISTURBANCE_TYPES[zone['type']]
            if spec['situation'] is None:
                continue                      # 정상 주행(NONE)은 메시지를 만들지 않는다
            self.zones.append({
                'index': index,
                'type': zone['type'],
                'situation': spec['situation'],
                'alternating': spec['alternating'],
                'magnitude': float(zone['magnitude']),
                'duration': float(zone['duration']),
                'interval': float(zone['interval']),
                's_start': float(zone['s_start']),
                's_end': float(zone['s_end']),
                'last_fired': None,
                'sign': 1.0,
                'count': 0,
            })
        self.active = None                    # 지금 들어가 있는 구간 index
        self._now = now or time.monotonic

    def inside(self, zone, s):
        """길이 0 인 구간은 지나칠 때 놓치지 않게 여유를 준다."""
        if zone['s_end'] - zone['s_start'] < POINT_ZONE_TOLERANCE:
            mid = 0.5 * (zone['s_start'] + zone['s_end'])
            return abs(s - mid) <= POINT_ZONE_TOLERANCE
        return zone['s_start'] <= s <= zone['s_end']

    def step(self, s):
        """경로상 위치 s 에서 쏠 것을 돌려준다. 없으면 None.

        돌려주는 dict 를 그대로 `sim.world.inject` 에 넘길 수 있다.
        """
        now = self._now()
        self.active = None
        self._exits(s)
        for zone in self.zones:
            if not self.inside(zone, s):
                zone['last_fired'] = None     # 나갔다 다시 들어오면 즉시 한 발
                continue
            self.active = zone['index']
            if (zone['last_fired'] is not None
                    and now - zone['last_fired'] < zone['interval']):
                continue
            zone['last_fired'] = now
            zone['count'] += 1
            magnitude = zone['magnitude'] * (zone['sign'] if zone['alternating'] else 1.0)
            if zone['alternating']:
                zone['sign'] *= -1.0
            return {
                'index': zone['index'],
                'type': zone['type'],
                'situation': zone['situation'],
                'magnitude': magnitude,
                'duration': zone['duration'],
                's': s,
                'count': zone['count'],
            }
        return None

    def _exits(self, s):
        """이번 틱에 앞으로 빠져나온 구간을 `exited` 에 담는다. 쏠 것을 찾는 루프는 한 발에서 멈추므로 따로 본다."""
        self.exited = []
        for index, b in self.bounds.items():
            if b['passed']:
                continue
            if self.inside(b, s):
                b['entered'] = True
                continue
            if s <= b['s_end']:
                continue
            b['passed'] = True
            # 들어간 적 없이 끝을 넘었으면 출발부터 지나 있던 구간이다. 30 Hz 한 틱은 0.4 m 남짓이라 구간을
            # 통째로 건너뛰는 일은 없다(점 구간은 ±POINT_ZONE_TOLERANCE 로 넓혀 본다).
            if b['entered']:
                self.exited.append(index)

    def summary(self):
        return [{'index': z['index'], 'type': z['type'], 'fired': z['count']}
                for z in self.zones]
