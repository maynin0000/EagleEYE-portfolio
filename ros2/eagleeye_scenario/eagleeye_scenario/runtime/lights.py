# -*- coding: utf-8 -*-
"""앞 신호의 색을 읽어 참값 AD 에 넘길 목록으로 만든다 — **차 한 대에 하나씩.**

SUSPECT 하나만 몰던 동안에는 이 상태가 실행기에 붙어 있었다. 동행 차량이
생기면서 차마다 따로 들어야 한다 (`runtime/escorts.py`) — 한 벌을 나눠 쓰면
**남의 신호 색을 물려받는다.** 참값 AD 는 신호 id 로 정지선을 되찾으므로
엉뚱한 id 를 받으면 맡은 정지선을 못 찾고 **그냥 지나간다.** 화면에는 "그 차만
적색을 무시했다" 로 보이고, 까닭은 아무 데도 안 남는다.

그래서 실행기에서 떼어 내 클래스로 둔다. 판정은 한 군데이고, 쓰는 쪽이 차마다
하나씩 만든다.

## 설 정지선이 앞에 있을 때만 묻는다

매 틱 물으면 주행 명령이 같은 `SimClient` 락에서 밀린다. 차가 늘면 그만큼
곱해지므로 (`test/probe_escort.py` 가 재는 것이 이 비용이다) 아래 두 가지를
지킨다 —

  · 앞에 정지선이 없으면 아예 안 묻는다 (`stoplines.next_light_id`)
  · 같은 신호는 `POLL_HZ` 로만 다시 묻는다. **물은 신호로 주기를 잰다** —
    들고 있는 답으로 재면, 답이 비었을 때 그 조건이 거짓이라 같은 신호를
    30 Hz 로 다시 묻는다

## 색을 모르면 넘기지 않는다

`read_traffic_light` 는 신호를 알면서 색은 모를 때 비트가 **None** 이다
("못 읽었다" 와 다른 경우다). 참값 AD 는 목록이 비어 있지 않기만 하면 색을
숫자로 읽으므로(`stop_line_planner.update` 의 `int(traffic_light[1])`) `[id, None]`
을 주면 그 자리에서 TypeError 가 나 **주행 루프가 통째로 죽는다**
(2026-09-25 Sangam 실측 — `runs/20260925-204643-scenario`, 한 틱 만에 끝났다).

빈 목록으로 돌려주는 것은 "앞에 설 신호가 없다" 와 같은 뜻이 된다. **모르는
색을 적색으로 꾸며 넘기지는 않는다** — 시뮬레이터가 알려 주지 않은 것을 기록에
사실처럼 남기게 된다.
"""
from __future__ import annotations

import time

from ..ad import stoplines
from ..sim import world as W

# 같은 신호를 다시 묻는 주기 [Hz]. 신호가 바뀌면 기다리지 않고 바로 묻는다.
POLL_HZ = 4.0
# 이만큼 연달아 못 읽으면 그 신호는 그만 묻는다. 시뮬레이터가 모르는 id 를
# 30 Hz 로 계속 물으면 주행 명령이 그만큼 밀린다.
GIVE_UP = 3


class LightReader:
    """한 대가 앞 신호를 읽는다. `read()` 가 참값 AD 에 그대로 넘길 목록이다."""

    def __init__(self, sim, log=print, label=''):
        self.sim = sim
        self.log = log
        # 로그에 어느 차인지 적는다. 동행 차량이 여럿이면 어느 차가 신호를
        # 못 읽었는지가 안 적히면 로그만으로 가릴 수 없다.
        self.label = label
        self.reset()

    def reset(self):
        self._light = []
        self._at = 0.0              # 마지막으로 읽은 시각 (monotonic)
        self._asked = None          # 그때 물은 신호 id. 주기를 이것으로 잰다
        self._misses = {}           # 신호 id -> 연달아 못 읽은 횟수
        self._unknown = set()       # 색을 모른다고 한 번 적은 신호

    def read(self, driver, x, y):
        """`driver` 가 이 자리에서 볼 신호. 읽을 것이 없으면 빈 목록."""
        light_id = stoplines.next_light_id(driver, x, y)
        if light_id is None:
            self._light = []
            return self._light
        # **다른 신호의 색을 물려주지 않는다.** 들고 있던 것이 지금 볼 신호가
        # 아니면 버린다 — 참값 AD 는 id 로 정지선을 되찾으므로 엉뚱한 id 를 주면
        # 맡은 정지선을 못 찾고 그냥 지나간다.
        self._light = self._light if self._light[:1] == [light_id] else []
        if self._misses.get(light_id, 0) >= GIVE_UP:
            return self._light      # 시뮬레이터가 모르는 신호다. 그만 묻는다
        now = time.monotonic()
        if self._asked == light_id and now - self._at < 1.0 / POLL_HZ:
            return self._light
        ok, bits = W.read_traffic_light(self.sim, light_id)
        self._asked = light_id
        self._at = now
        if not ok:
            misses = self._misses.get(light_id, 0) + 1
            self._misses[light_id] = misses
            if misses == GIVE_UP:
                self._say('신호 %s 를 %d 번 읽지 못해 그만 묻는다'
                          % (light_id, misses))
            return self._light
        self._misses[light_id] = 0
        if bits is None:
            if light_id not in self._unknown:
                self._unknown.add(light_id)
                self._say('신호 %s 의 색을 시뮬레이터가 알려 주지 않는다. '
                          '그 정지선은 없는 것으로 달린다' % light_id)
            self._light = []
            return self._light
        self._light = [light_id, bits]
        return self._light

    def _say(self, text):
        self.log('%s%s' % ('%s — ' % self.label if self.label else '', text))
