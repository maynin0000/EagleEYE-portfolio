# -*- coding: utf-8 -*-
"""NPC 교통 — 관리 페이지에서 지도에 찍어 놓은 주변 차량을 운용한다.

세 종류다.

    STOPPED   지정한 지점에 세워 둔다. 내장 AI 를 켜지 않고 기어 P 로 둔다
    DRIVING   출발점에서 도착점까지 내장 AI 가 몬다. 도착하면 정차하거나 사라진다
    WAITING   도착점을 들고 세워 둔다. **큐가 `go()` 를 부를 때 출발한다**

## 시점은 큐가 정한다 (S15P21A205-227)

`WAITING` 과 아래 `go` · `halt` · `set_speed` · `remove` 가 그것이다. 판정은
`runtime/cues.py` 가 하고 여기는 실행만 한다.

**미리 띄워 두고 출발만 시킨다.** 이벤트 시점에 새로 띄우는 안을 접었는데,
아래 실측 규약의 마지막 줄이 까닭이다 — 스폰 지점이 막혀 있으면 `SpawnVehicle`
이 성공을 돌려주고도 차를 안 만든다. 시연 한복판에서 그러면 장면이 조용히
빠진다. 게다가 `_clear_spot` 이 반경 6 m 의 `npc_*` 를 치우므로 교차로에 새로
띄우면 **신호 대기 중인 우리 차를 지운다.** 미리 띄우면 그 실패가 시작 시점에
드러나 다시 시작할 수 있다.

**실측으로 알아낸 규약** (2026-09-15)

  · `SetAI(enable=true)` 는 Ego 에는 거부되지만 **NPC 에는 먹는다.** 이것만으로
    차가 굴러가고, `SetVehicleDestination` 이 목적지를 정한다 (162 m 주행 확인)
  · **도착은 좌표로 판정해야 한다.** `is_pass_des_pos` 는 목적지를 4.7 m 앞에 두고도
    끝까지 False 였고, `remaining_link_count` 는 출발 직후 0 이 된다
  · 세우는 것은 `SetAI(false)` + 기어 P 다. 48.8 -> 0.0 km/h
  · 스폰 id 는 `client_key` 를 같이 보낼 때만 지켜진다. 빼면 시뮬레이터가 0,1,2…
    를 매겨 PATROL·SUSPECT 와 겹친다
  · 스폰 지점이 막혀 있으면 `SpawnVehicle` 이 **성공을 돌려주고도 차를 안 만든다**

## 차종과 색은 NPC 마다 고른다

관리 페이지에서 NPC 를 놓을 때 고르고, 대량 수집은 섞어서 놓는다
(`runtime/traffic.py`). 고를 수 있는 것은 `runtime/config.py` 의 표다.

**고른 차종이 거부될 수 있다.** 표의 차종이 전부 실측된 것은 아니라
(`config.NPC_MODELS` 의 `verified`), 거부되면 기본 차종으로 한 번 더 띄우고
그 사실을 `roster()` 에 남긴다 — 자리가 비는 것보다 낫고, 기록에 남으므로
사후에 그 run 을 가려낼 수 있다.

## 경로와 속도를 지정한다

**주행 NPC 는 밟을 링크 목록을 받는다.** 대량 수집은 자리마다 코리도를
(`runtime/traffic.py`), 관리 페이지는 사람이 찍은 출발·경유·도착점을 이어
(`runtime/app._route_npc`) 정한다. 목적지만 주면 경로는 시뮬레이터가 짜고
**run 마다 다른 길로 간다** — 수집에서는 run 도중에 도착해 트래픽이 사라지는
것으로, 시연에서는 매번 다른 장면이 나오는 것으로 드러난다.

**속도는 관리 페이지에서 놓을 때도 고른다.** 차종·색과 같은 자리에서
고르고, 비우면 지금까지처럼 내장 AI 에 맡긴다.

`SetVehicleDynamicsSpeedLimit` 은 **먹는다 — 단위가 m/s 다** (2026-09-24 실측,
`test/probe_npc.py --cruise`). `sim/world.py:set_speed_limit` 이 km/h 를 받아
바꿔 보낸다.

`SetVehicleRoute` 는 **2026-09-25 까지 한 번도 나간 적이 없다** — 링크를
문자열 목록으로 보내 직렬화에서 깨졌고 `soft` 가 그 예외를 삼켰다
(`sim/world.py:set_route`). 모양은 고쳤고 **요청이 나가는 것까지는 디스크립터로
확인했다.** 시뮬레이터가 그 길을 끝까지 따라가는지는 `test/probe_npc.py --route`
로 본다. 그래서 여기는 여전히 **먹었는지를 보고** 안 먹었으면 목적지만 준다.

무엇이 먹었는지는 `roster()` 를 거쳐 `meta.json` 에 남는다. **그 칸은 RPC 가
에러를 안 냈다는 뜻일 뿐이다** — 건 속도가 그 도로의 AI 속도보다 높으면
수락되고도 아무 일이 일어나지 않는다.
"""
from __future__ import annotations

import math
import time

from ..sim import world as W
from ..sim.client import ACTOR, SimError, link_of, speed_kmh, xy_of
from . import config as cfgmod

# 도착 판정 반경. 실측에서 decision_range 5.0 으로 4.7 m 까지 들어왔다.
ARRIVAL_RADIUS = 8.0
# 목적지를 지나쳐 멀어지는 경우. 한 번이라도 이만큼 가까이 갔다가 멀어지면 도착으로 본다.
OVERSHOOT_NEAR = 20.0
OVERSHOOT_AWAY = 6.0
# 스폰 지점을 막은 액터를 치울 반경
CLEAR_RADIUS = 6.0
# id 앞머리. PATROL(0) · SUSPECT(1) 와 겹치지 않아야 한다.
ID_PREFIX = 'npc_'


def vehicle_id(index):
    """설정 `npcs` 의 번호 -> 스폰 id. **한 군데서만 매긴다.**

    큐는 대상을 설정의 번호로 들고 있고(`runtime/cues.py`), 스폰은 id 로 한다.
    두 곳에서 따로 매기면 한쪽만 1 부터 세는 순간 큐가 옆 차를 몬다.
    """
    return '%s%d' % (ID_PREFIX, int(index) + 1)


class NpcTraffic:
    """시나리오 한 번의 NPC 전부. 스폰 · 도착 감시 · 정리를 맡는다."""

    def __init__(self, sim, log=print):
        self.sim = sim
        self.log = log
        self.cars = []          # [{id, kind, goal, on_arrival, done, near}]

    # ── 스폰 ────────────────────────────────────────────────
    def spawn(self, specs, ground_z=0.0):
        """설정의 NPC 목록을 실제로 띄운다. 실패한 것은 건너뛰고 계속한다.

        한 대가 실패해도 시나리오 전체를 막지 않는다 — 스폰 지점이 도로 밖이거나
        다른 차에 막힌 경우가 흔하다.
        """
        for i, spec in enumerate(specs or []):
            vid = vehicle_id(i)
            start = spec.get('start')
            if not start:
                self.log('NPC %s 에 위치가 없다. 건너뛴다' % vid)
                continue
            try:
                self._spawn_one(vid, spec, start, ground_z)
            except SimError as exc:
                self.log('NPC %s 스폰 실패 — %s' % (vid, exc))
        if self.cars:
            self.log('NPC %d 대 — %s' % (len(self.cars),
                                         ', '.join('%s(%s)' % (c['id'], c['kind'])
                                                   for c in self.cars)))
        return self.cars

    def _spawn_one(self, vid, spec, start, ground_z):
        self._clear_spot(start)
        heading = float(spec.get('heading') or 0.0)
        model, fell_back = self._spawn_body(vid, spec, start, ground_z, heading)
        W.activate(self.sim, vid, log=lambda *a: None)

        kind = spec.get('kind', 'STOPPED')
        goal = spec.get('goal') if kind in cfgmod.DRIVING_KINDS else None
        routed, limited, started = False, False, False
        if goal and kind != 'WAITING':
            routed, limited = self._launch(vid, goal, spec.get('route_links'),
                                           spec.get('speed_kmh'))
            started = True
        else:
            # 정지 차량과 **대기 차량**. AI 를 켜지 않고 기어 P 로 둔다 — D 로
            # 두면 경사에서 흐른다. 대기 차량은 큐가 `go()` 를 부를 때 비로소
            # 출발한다 (`runtime/cues.py`).
            W.release(self.sim, vid)

        self.cars.append({
            'id': vid, 'kind': kind, 'goal': list(goal) if goal else None,
            'on_arrival': spec.get('on_arrival', 'STOP'),
            'done': not started and goal is None,   # 정지 차량은 처음부터 할 일이 없다
            # 출발했는가. **대기 차량은 아직이다** — 도착 감시는 이 칸을 보고
            # 건너뛴다. 안 그러면 출발점이 도착점에서 8 m 안일 때 출발도 전에
            # "도착" 이 나서 그 차가 영영 안 움직인다.
            'started': started,
            'near': float('inf'),
            # 무엇으로 몰고 있는가. `meta.json` 에 남는다 — 속도·경로 지정이
            # 안 먹은 run 과 먹은 run 은 트래픽의 성격이 다르다.
            'slot': spec.get('slot'),
            'speed_kmh': spec.get('speed_kmh'),
            'route_links': list(spec.get('route_links') or []),
            'routed': bool(routed),
            'speed_limited': bool(limited),
            # 겉모습. **띄운 차종을 적는다** — 고른 것이 거부돼 기본 차종으로
            # 되받은 run 과 그대로 뜬 run 은 화면에 같은 차가 아니다.
            'model': model,
            'model_asked': spec.get('model') or None,
            'model_fallback': bool(fell_back),
            'color': spec.get('color') or cfgmod.NPC_COLOR_DEFAULT,
        })

    def _launch(self, vid, goal, route_links, speed_kmh):
        """길과 속도를 걸고 내장 AI 를 켠다 — (경로를 걸었나, 속도를 걸었나).

        **속도를 경로보다 먼저 건다.** AI 를 켠 뒤에 걸면 그 사이에 차가 제
        속도로 출발했다가 감속하는 구간이 기록 첫머리에 남는다.

        스폰과 큐(`go`)가 같이 쓴다. 나누어 적으면 한쪽만 고쳐져 **대기 차량만
        다른 순서로 출발하는** 일이 난다.
        """
        limited = False
        if speed_kmh is not None:
            limited = W.set_speed_limit(self.sim, vid, speed_kmh)
        # 주행 NPC 는 밟을 링크를 들고 온다 — 대량 수집은 `runtime/traffic.py`,
        # 관리 페이지는 `runtime/app._route_npc` 다. 시뮬레이터가 그 길을
        # 끝까지 따라가는지는 아직 실측 전이라 **먹었는지를 보고** 안 먹었으면
        # 지금까지처럼 목적지만 준다 (`sim/world.py:set_route`).
        routed = W.set_route(self.sim, vid, route_links)
        if not routed:
            W.set_destination(self.sim, vid, goal)
        W.set_ai(self.sim, vid, True)
        return routed, limited

    def _spawn_body(self, vid, spec, start, ground_z, heading):
        """차를 띄운다 — (실제로 띄운 차종, 되받았는가).

        **고른 차종이 거부되면 기본 차종으로 한 번 더 띄운다.** 목록의 차종이
        전부 실측된 것은 아니고(`config.NPC_MODELS` 의 `verified`), 여기서 그냥
        실패로 두면 대량 수집이 걸어 둔 대수만큼 차가 서지 않는데 그 run 은
        기록에 "트래픽 있음" 으로 남는다. 되받은 사실은 `roster()` 를 거쳐
        `meta.json` 에 남으므로 사후에 그 run 을 가려낼 수 있다.
        """
        model = cfgmod.npc_model_name(spec.get('model'))
        color = cfgmod.npc_color_rgba(spec.get('color'))
        position = [start[0], start[1], ground_z]
        try:
            W.spawn_npc(self.sim, vid, position, heading, model=model, color=color)
            return model, False
        except SimError as exc:
            if model == cfgmod.NPC_MODEL_DEFAULT:
                raise
            self.log('NPC %s — 차종 %s 를 띄우지 못했다(%s). 기본 차종으로 띄운다'
                     % (vid, model, exc))
        W.spawn_npc(self.sim, vid, position, heading,
                    model=cfgmod.NPC_MODEL_DEFAULT, color=color)
        return cfgmod.NPC_MODEL_DEFAULT, True

    def _clear_spot(self, xy):
        """스폰 지점을 막은 액터를 치운다. PATROL·SUSPECT 는 건드리지 않는다."""
        for vid, state in self.sim.states().items():
            if not vid.startswith(ID_PREFIX):
                continue
            if math.dist(xy_of(state), (xy[0], xy[1])) < CLEAR_RADIUS:
                self.log('스폰 지점을 막은 %s 를 지운다' % vid)
                self.sim.soft(ACTOR + 'DestroyActor', self.sim.actor(vid))
                time.sleep(0.5)

    # ── 도착 감시 ───────────────────────────────────────────
    def step(self, states):
        """주행 NPC 가 목적지에 닿았는지 보고, 닿았으면 지정한 동작을 한다.

        도착 판정을 좌표로 하는 이유는 모듈 머리말에 적었다. 지나쳐 멀어지는
        경우까지 봐야 목적지를 살짝 비껴간 차가 영영 안 멈춘다.
        """
        events = []
        for car in self.cars:
            # 아직 출발하지 않은 대기 차량은 보지 않는다 (`_spawn_one` 의 까닭).
            if car['done'] or not car['started']:
                continue
            state = states.get(car['id'])
            if state is None:
                car['done'] = True          # 누가 지웠다
                continue
            distance = math.dist(xy_of(state), car['goal'])
            car['near'] = min(car['near'], distance)
            overshot = (car['near'] < OVERSHOOT_NEAR
                        and distance > car['near'] + OVERSHOOT_AWAY)
            if distance > ARRIVAL_RADIUS and not overshot:
                continue

            car['done'] = True
            self._arrive(car)
            events.append({'id': car['id'], 'action': car['on_arrival'],
                           'distance': round(distance, 1),
                           'speed_kmh': round(speed_kmh(state), 1)})
        return events

    def _arrive(self, car):
        if car['on_arrival'] == 'DESTROY':
            self.sim.soft(ACTOR + 'DestroyActor', self.sim.actor(car['id']))
            car['gone'] = True
            self.log('NPC %s 도착 — 사라짐' % car['id'])
            return
        W.set_ai(self.sim, car['id'], False)
        W.release(self.sim, car['id'])
        self.log('NPC %s 도착 — 정차' % car['id'])

    # ── 큐가 부르는 자리 ────────────────────────────────────
    #
    # 판정은 `runtime/cues.py` 가 하고 실행은 여기다. **전부 "했는가" 를
    # 돌려준다** — 주행 루프가 기록에 그대로 남기고, 안 먹은 명령이 성공으로
    # 적히면 나중에 장면이 안 나온 까닭을 기록에서 찾을 수 없다.
    def car(self, vid):
        """스폰 id 로 찾는다. 없으면 None.

        **자리로 찾으면 안 된다.** 스폰에 실패한 차는 목록에 없어서
        (`spawn` 이 건너뛴다) 설정의 번호와 `self.cars` 의 자리가 어긋난다.
        """
        for car in self.cars:
            if car['id'] == vid:
                return car
        return None

    def go(self, vid, speed_kmh=None):
        """대기 중인 차를 출발시킨다. 이미 달리고 있으면 아무 일도 하지 않는다."""
        car = self.car(vid)
        if car is None or car['started'] or not car['goal']:
            return False
        speed = car.get('speed_kmh') if speed_kmh is None else speed_kmh
        routed, limited = self._launch(vid, car['goal'],
                                       car.get('route_links'), speed)
        car['started'] = True
        car['done'] = False
        car['routed'] = bool(routed)
        car['speed_limited'] = bool(limited)
        if speed is not None:
            car['speed_kmh'] = speed
        return True

    def halt(self, vid):
        """그 자리에 세운다. 도착한 것과 같은 처리다 — AI 를 끄고 기어 P."""
        car = self.car(vid)
        if car is None or car['done']:
            return False
        W.set_ai(self.sim, vid, False)
        W.release(self.sim, vid)
        car['done'] = True
        return True

    def set_speed(self, vid, kmh):
        """달리는 중에 최고 속도를 바꾼다. **상한이라** 그 도로의 AI 속도보다
        높게 걸면 수락되고도 아무 일이 일어나지 않는다 (`sim/world.py`)."""
        car = self.car(vid)
        if car is None:
            return False
        limited = W.set_speed_limit(self.sim, vid, kmh)
        car['speed_kmh'] = kmh
        car['speed_limited'] = bool(limited)
        return bool(limited)

    def remove(self, vid):
        """차를 지운다. `cleanup` 이 두 번 지워도 안전하다 (`sim.soft`)."""
        car = self.car(vid)
        if car is None or car.get('gone'):
            return False
        self.sim.soft(ACTOR + 'DestroyActor', self.sim.actor(vid))
        car['done'] = True
        car['gone'] = True
        return True

    # ── 정리 ────────────────────────────────────────────────
    def cleanup(self):
        """이 시나리오가 만든 NPC 를 전부 지운다. 두 번 불려도 안전하다."""
        for car in self.cars:
            self.sim.soft(ACTOR + 'DestroyActor', self.sim.actor(car['id']))
        if self.cars:
            self.log('NPC %d 대를 지웠다' % len(self.cars))
        self.cars = []

    def snapshot(self):
        """관리 페이지에 보낼 현재 상태."""
        return [{'id': c['id'], 'kind': c['kind'], 'done': c['done'],
                 'started': c['started'],
                 'model': c.get('model'), 'color': c.get('color')}
                for c in self.cars]

    # ── 기록 ────────────────────────────────────────────────
    def roster(self):
        """`meta.json` 에 남길 명부 — 이 run 에 무엇을 어떻게 놓았는가.

        **지령을 같이 남긴다.** 자리와 속도만 적으면, 속도 지정이 안 먹어
        NPC 가 제멋대로 달린 run 과 먹은 run 이 기록에서 구분되지 않는다
        (`sim/world.py:set_speed_limit`).
        """
        return [{'id': c['id'], 'kind': c['kind'], 'slot': c.get('slot'),
                 'goal': c['goal'], 'on_arrival': c['on_arrival'],
                 'speed_kmh': c.get('speed_kmh'),
                 'links': len(c.get('route_links') or []),
                 'routed': c.get('routed', False),
                 'speed_limited': c.get('speed_limited', False),
                 # 겉모습도 남긴다. 차종·색을 섞은 run 과 한 가지로 띄운 run 은
                 # 카메라에 담기는 그림이 다르다 (`runtime/traffic.py` 의 섞기).
                 'model': c.get('model'), 'color': c.get('color'),
                 'model_fallback': c.get('model_fallback', False)}
                for c in self.cars]

    def observed(self, states):
        """기록기에 넘길 이번 틱의 NPC — [{id, kind, slot, done, link, kmh, state}].

        **사라진 차는 뺀다.** `DESTROY` 로 지워진 NPC 는 상태가 없고, 빈 상태를
        넣으면 좌표 0,0 짜리 행이 쌓여 "원점에 차가 있었다" 가 된다.

        속도와 링크를 **여기서 뽑아 넘긴다.** 기록기는 시뮬레이터 모듈을 모르고
        (그래서 시뮬레이터 없이 시험할 수 있다), SUSPECT·PATROL 도 같은 방식으로
        들어간다 (`runtime/runner.py:_record`).
        """
        out = []
        for car in self.cars:
            state = states.get(car['id'])
            if state is None:
                continue
            out.append({'id': car['id'], 'kind': car['kind'],
                        'slot': car.get('slot'), 'done': car['done'],
                        'link': link_of(state), 'kmh': speed_kmh(state),
                        'state': state})
        return out
