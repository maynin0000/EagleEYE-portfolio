# -*- coding: utf-8 -*-
"""동행 차량 — **우리 참값 AD 가 모는** 주변 차량 (S15P21A205-239).

시나리오 4단계의 *SUSPECT 와 함께 달리는 차들* 이다. `runtime/npc.py` 와 형제이고,
다른 것은 **모는 주체 하나**다.

              NPC                          동행 차량
    스폰      `multi_ego=false`            `multi_ego=true`
    모는 것   시뮬레이터 내장 AI            우리 참값 AD (`ad/driver.py`)
    경로      링크열을 걸어 준다            점열을 그대로 따라간다 (SUSPECT 와 같다)
    신호      내장 AI 가 알아서             `StopLinePlanner` 가 선다 — 우리가 먹인다
    속도      상한만 건다                   목표 속도를 우리가 낸다

## 왜 NPC 로는 안 되는가

내장 AI 는 `SetVehicleRoute` 로 길을 걸어 줘도 **그 길을 얼마나 지키는지가 우리
손 밖에 있다.** 4단계는 이 차들이 SUSPECT 와 나란히, PATROL 순찰경로와 겹쳐 달리는
그림이라 차선과 시점이 맞아야 한다. 7단계에서 PATROL 이 *다른 차량을 피해* 차선을
바꾸는 장면도 이 차들이 제자리에 있어야 성립한다.

## 틱 예산이 이 기능의 한계다

한 틱은 상태 조회 한 번(실행기가 이미 한다)에 **차마다** 참값 AD 한 주기와
`ControlVehicle` 한 번이다. 전부 같은 `SimClient` 락에 직렬화되므로, 30 Hz 면
33 ms 안에 다 끝나야 하고 넘으면 **SUSPECT 주행부터** 흔들린다. 그래서 —

  · 대수를 `config.MAX_ESCORTS` 로 끊는다
  · **회피와 추월을 끈다.** 정해진 길을 그대로 달리는 것이 이 차들의 일이다.
    차선 정보를 안 넘기므로 어차피 꺼진다 (`ad/driver.py:_gate_avoidance`)
  · 신호는 설 정지선이 앞에 있을 때만, 4 Hz 로만 묻는다 (`runtime/lights.py`)

실측은 `test/probe_escort.py` 가 낸다 — `차 한 대당 ms` 로 몇 대까지 되는지가
산술로 나온다.

## 스폰이 SUSPECT 를 지우지 않게 한다

`world.spawn_suspect` 는 반경 6 m 의 액터를 **지운다.** 동행 차량은 정의상 다른
차 옆에 서므로 그대로 쓰면 SUSPECT 나 먼저 놓은 동행 차량이 사라진다. 여기서는
지우지 않고 **건너뛰고 로그에 남긴다** — 스폰 지점이 막혀 있으면 `SpawnVehicle`
이 성공을 돌려주고도 차를 안 만들므로(`sim/world.py` 머리말), 응답이 아니라
액터 목록으로 확인한다.

## 도착하면 그 자리에 선다

NPC 의 `DESTROY` 에 해당하는 것이 없다. 시연 중에 차가 사라지면 장면이 비고,
이 차들은 SUSPECT 옆에서 끝까지 보여야 한다.
"""
from __future__ import annotations

import math

from ..ad import ObjectInfo, VehicleState, stoplines
from ..ad.driver import SuspectDriver
from ..mgeo.graph import MGeoError, resample_labeled, trim_bounds
from ..sim import world as W
from ..sim.client import (ACTOR, SimError, link_of, speed_kmh, type_of, xy_of,
                          yaw_of)
from . import config as cfgmod
from .lights import LightReader

# 도착 판정 반경 [m]. NPC 와 같은 값이다 (`runtime/npc.py:ARRIVAL_RADIUS`) —
# 두 종류가 같은 지점에서 다르게 멈추면 기록을 읽는 사람이 그 차이를 차종
# 탓으로 읽는다.
ARRIVAL_RADIUS = 8.0
# 경로 점 간격 [m]. 참값 AD 가 쓰는 경로와 같은 규약이다 (`graph.route_between`).
POINT_SPACING = 0.5
# id 앞머리. PATROL(0) · SUSPECT(1) · NPC(`npc_*`) 어느 것과도 겹치면 안 된다.
ID_PREFIX = 'escort_'


def vehicle_id(index):
    """설정 `escorts` 의 번호 -> 스폰 id. **한 군데서만 매긴다** (`npc.vehicle_id`)."""
    return '%s%d' % (ID_PREFIX, int(index) + 1)


def is_escort(vid):
    """동행 차량의 id 인가. 실행기가 PATROL 후보에서 뺄 때 쓴다."""
    return str(vid).startswith(ID_PREFIX)


class EscortTraffic:
    """시나리오 한 번의 동행 차량 전부. 스폰 · 주행 · 정리를 맡는다.

    **상태는 실행기가 준다.** 매 틱 `step(states)` 를 부르면 그 한 벌로 모든
    차를 몬다 — 차마다 상태를 따로 받으면 대수만큼 gRPC 왕복이 늘어난다.
    """

    def __init__(self, sim, graph=None, rate_hz=30.0, log=print):
        self.sim = sim
        self.graph = graph
        self.rate = float(rate_hz)
        self.log = log
        self.cars = []

    # ── 스폰 ────────────────────────────────────────────────
    def spawn(self, specs, ground_z=0.0, default_kmh=None):
        """설정의 동행 차량을 띄우고 몰 준비까지 한다.

        `default_kmh` 는 속도를 안 고른 차가 따라갈 값이다 — 그 run 의 SUSPECT
        목표 속도를 준다. 나란히 달리는 것이 이 차들의 일이라 기본값을 따로
        박아 두면 금세 뒤처지거나 앞선다.

        정지선 지도는 **차마다 제 경로에서 만든다** (`_stop_lines`). SUSPECT 의
        것을 물려주면 안 된다 — `StopLineMap` 은 **그 경로 위의 호길이**로
        정지선을 재므로, 다른 길을 가는 차가 받으면 엉뚱한 자리에서 선다.

        한 대가 실패해도 시나리오를 막지 않는다. 실패한 자리는 로그에 남는다.
        """
        for i, spec in enumerate(specs or []):
            vid = vehicle_id(i)
            try:
                self._spawn_one(vid, spec, ground_z, default_kmh)
            except (SimError, MGeoError, ValueError) as exc:
                self.log('동행 차량 %s 를 세우지 못했다 — %s' % (vid, exc))
        if self.cars:
            self.log('동행 차량 %d 대 — %s'
                     % (len(self.cars),
                        ', '.join('%s(%.0f km/h)' % (c['id'], c['kmh'])
                                  for c in self.cars)))
        return self.cars

    def _spawn_one(self, vid, spec, ground_z, default_kmh):
        points, labels = self._path(spec)
        start = spec.get('start') or points[0]
        heading = float(spec.get('heading') or 0.0)
        model = cfgmod.npc_model_name(spec.get('model'))
        color = cfgmod.npc_color_rgba(spec.get('color'))

        W.spawn_multi_ego(self.sim, vid, [start[0], start[1], ground_z], heading,
                          model=model, color=color)
        # **응답이 아니라 액터 목록으로 확인한다.** 스폰 지점이 막혀 있으면
        # 성공을 돌려주고도 차를 안 만든다 (`sim/world.py` 머리말).
        if vid not in self.sim.states():
            raise SimError('응답은 성공인데 차가 없다 — 스폰 지점이 막혔거나 '
                           'multi_ego 한도다')
        W.activate(self.sim, vid, log=lambda *a: None)

        kmh = spec.get('max_velocity_kmh') or default_kmh or 40.0
        spec_dims = W.vehicle_spec(self.sim, vid) or {}
        driver = SuspectDriver(None, {
            'sampling_rate': self.rate,
            'max_velocity': kmh,
            'is_closed_path': False,
            # 회피·추월은 끈다 (머리말의 틱 예산).
            'avoid': False,
            'overtake': False,
            **{k: v for k, v in spec_dims.items()},
        })
        driver.set_path(points, is_closed_path=False,
                        stop_line_map=self._stop_lines(vid, points, labels))
        self.cars.append({
            'id': vid, 'kind': 'ESCORT', 'driver': driver,
            'goal': [points[-1][0], points[-1][1]],
            'kmh': float(kmh), 'model': model,
            'color': spec.get('color') or cfgmod.NPC_COLOR_DEFAULT,
            'spec': spec_dims,
            # 앞 신호는 **차마다 따로 읽는다.** 한 벌을 나눠 쓰면 남의 신호
            # 색을 물려받고, 그 차는 적색을 그냥 지나간다 (`runtime/lights.py`).
            'lights': LightReader(self.sim, log=self.log, label=vid),
            'done': False,          # 도착해서 세웠는가
            'near': float('inf'),   # 도착점에 가장 가까웠던 거리
            'gone': False,          # 누가 지웠는가
        })

    def _stop_lines(self, vid, points, labels):
        """이 차의 경로 위 정지선. 못 만들면 None 이고 신호 정지가 꺼진다.

        **SUSPECT 것을 물려받으면 안 된다.** `StopLineMap` 은 경로 위의 호길이로
        정지선을 재는데(`ad/stoplines.next_light_id` 의 `position_s`), 다른 길을
        가는 차가 그 지도를 받으면 남의 경로에서 잰 거리로 선다 — 화면에는
        "저 차가 아무 데서나 섰다" 로 보인다.

        신호가 없어도 주행은 그대로 간다. 여기서 예외를 올리면 정지선 하나
        때문에 그 차가 아예 안 놓인다.
        """
        folder = self.graph.dir if self.graph is not None else None
        if not folder:
            return None
        try:
            smap = stoplines.build(folder, points, labels, is_closed=False)
        except Exception as exc:            # noqa: BLE001 — 신호는 없어도 달린다
            self.log('동행 차량 %s 의 정지선을 찾지 못했다 (%s). '
                     '신호를 지키지 않고 달린다' % (vid, exc))
            return None
        if not smap.stop_lines:
            self.log('동행 차량 %s 경로 위에 정지선이 없다' % vid)
        return smap

    def _path(self, spec):
        """그 차가 달릴 (점열, 점마다의 링크 id). 밟을 링크에서 되살린다.

        **저장에는 좌표만 남는다** (`config.ESCORT_DEFAULTS`). 링크열은 관리
        페이지가 찍은 점에서 짚어 두고(`runtime/app._route_escort`), 여기서
        그것을 이어 붙여 참값 AD 가 쓸 점열로 만든다 — 탐색은 하지 않는다.
        """
        links = spec.get('route_links')
        if not links:
            raise MGeoError('밟을 링크가 없다. 관리 페이지에서 길을 다시 찍을 것')
        if self.graph is None:
            raise MGeoError('지도가 없다')
        points, labels = self.graph.join_links(list(links))
        # **제 자리에서 시작해 도착점에서 끝나는 길을 준다.** 링크는 통째로
        # 세지만 차는 링크 중간에서 출발한다. 뒤에서 시작하는 경로를 주면
        # 원본이 경로 첫머리부터 훑고 되돌아가려 들 수 있다.
        #
        # **꼬리표도 같이 자른다.** 한 칸만 밀려도 엉뚱한 링크의 신호가 정지선에
        # 붙는다 (`mgeo/graph.trim_bounds`).
        i, j = trim_bounds(points, spec.get('start'), spec.get('goal'))
        points, labels = resample_labeled(points[i:j + 1], POINT_SPACING,
                                          labels[i:j + 1])
        if len(points) < 2:
            raise MGeoError('경로에 점이 부족하다')
        return points, labels

    # ── 주행 ────────────────────────────────────────────────
    def step(self, states):
        """한 틱. 모든 동행 차량을 몰고, 도착한 차를 세운다.

        돌려주는 것은 이번 틱에 생긴 사건뿐이다 — 기록은 실행기가 남긴다
        (`runtime/runner.py:_record`).
        """
        events = []
        for car in self.cars:
            state = states.get(car['id'])
            if state is None:
                if not car['gone']:
                    car['gone'] = True
                    self.log('동행 차량 %s 가 사라졌다' % car['id'])
                continue
            x, y = xy_of(state)
            kmh = speed_kmh(state)
            distance = math.dist((x, y), car['goal'])
            car['near'] = min(car['near'], distance)
            if not car['done'] and distance <= ARRIVAL_RADIUS:
                car['done'] = True
                events.append({'id': car['id'], 'distance': round(distance, 1),
                               'speed_kmh': round(kmh, 1)})
            if car['done']:
                # **도착해도 지우지 않는다.** 그 자리에 세워 둔다 — 시연 중에
                # 차가 사라지면 장면이 빈다 (머리말).
                W.control(self.sim, car['id'], throttle=0.0, brake=1.0,
                          steer_rad=0.0)
                continue
            control, _local = car['driver'].execute(
                VehicleState(x, y, math.radians(yaw_of(state)), kmh / 3.6),
                self._objects(states, car['id']),
                car['lights'].read(car['driver'], x, y))
            W.control(self.sim, car['id'], throttle=control.accel,
                      brake=control.brake, steer_rad=control.steering_angle)
        return events

    @staticmethod
    def _objects(states, vid):
        """그 차의 참값 AD 가 볼 주변 객체. **자기 자신만 뺀다.**

        안 빼면 제 위치에 장애물이 있다고 보고 급제동한다
        (`runtime/runner.py:_objects` 와 같은 규약이고, 종류도 시뮬레이터가 준
        대로 넣는다 — ACC 가 그 값으로 정지 거리를 고른다).

        **SUSPECT 와 PATROL 은 뺄 것이 아니다.** 앞차로 보고 서야 4단계에서
        나란히 달리고 5단계에서 같이 선다.
        """
        out = []
        for other, state in states.items():
            if other == vid:
                continue
            x, y = xy_of(state)
            out.append(ObjectInfo(x, y, speed_kmh(state) / 3.6, type_of(state),
                                  name=other))
        return out

    # ── 정리 ────────────────────────────────────────────────
    def cleanup(self):
        """이 시나리오가 만든 동행 차량을 전부 지운다. 두 번 불려도 안전하다."""
        for car in self.cars:
            self.sim.soft(ACTOR + 'DestroyActor', self.sim.actor(car['id']))
        if self.cars:
            self.log('동행 차량 %d 대를 지웠다' % len(self.cars))
        self.cars = []

    # ── 밖으로 내보내는 것 ──────────────────────────────────
    def snapshot(self):
        """관리 페이지에 보낼 현재 상태."""
        return [{'id': c['id'], 'done': c['done'], 'kmh': c['kmh'],
                 'model': c.get('model'), 'color': c.get('color')}
                for c in self.cars]

    def roster(self):
        """`meta.json` 에 남길 명부 — 이 run 에 무엇을 어떻게 놓았는가."""
        return [{'id': c['id'], 'kind': c['kind'], 'goal': c['goal'],
                 'max_velocity_kmh': c['kmh'], 'model': c.get('model'),
                 'color': c.get('color'), 'vehicle_spec': c.get('spec') or {}}
                for c in self.cars]

    def observed(self, states):
        """기록기에 넘길 이번 틱의 동행 차량.

        **NPC 와 같은 모양으로 낸다** (`runtime/npc.py:observed`). `npc_gt/gt.csv`
        의 `npc_kind` 가 `ESCORT` 로 적히므로, 사후에 **우리가 몬 차와 내장 AI 가
        몬 차를 가릴 수 있다** — 판별기가 배우는 거동이 다르다.
        """
        out = []
        for car in self.cars:
            state = states.get(car['id'])
            if state is None:
                continue
            out.append({'id': car['id'], 'kind': car['kind'], 'slot': None,
                        'done': car['done'], 'link': link_of(state),
                        'kmh': speed_kmh(state), 'state': state})
        return out
