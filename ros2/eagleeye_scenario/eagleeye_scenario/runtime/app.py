# -*- coding: utf-8 -*-
"""관리 페이지의 뒤편 — 설정·경로·시나리오 상태를 한곳에서 들고 있다.

웹 서버는 이 객체만 호출한다. 시뮬레이터(gRPC)와 ROS 는 `runner` 로 주입하고,
없으면 `None` 이다. 그래서 **시뮬레이터도 ROS 도 없이 관리 페이지 전체를 띄워
확인할 수 있다.** 지도·경로 탐색·구간 지정·설정 저장은 전부 그 상태에서 동작한다.

스레드 — HTTP 는 요청마다 스레드를 쓰고 주행 루프는 별도 스레드다. 설정과 상태를
만지는 곳은 전부 `self.lock` 아래에 둔다.
"""
from __future__ import annotations

import collections
import os
import threading
import time

from ..mgeo.graph import (DEFAULT_MAP, LinkGraph, MGeoError, cumulative_length,
                         lane_change_length, polyline_length, project_on_path,
                         trim_path)
from ..ad import stoplines
from ..mgeo.render import map_payload, thin_points
from . import config as cfgmod
from . import control_link as linkmod
from . import escorts as escortmod
from . import patrol_courses as patrolmod
from . import signal_plan as planmod
from . import signals as signalsmod
from .tracking_view import TrackingView

# 시나리오 상태
IDLE = 'IDLE'           # 아무것도 안 하고 있다
READY = 'READY'         # 경로가 잡혀 시작할 수 있다
STARTING = 'STARTING'   # 스폰·배치·환경 적용 중
RUNNING = 'RUNNING'     # 주행 중
STOPPING = 'STOPPING'   # 정지·정리 중
FAILED = 'FAILED'       # 기동에 실패했다


class ScenarioApp:

    def __init__(self, mgeo_dir=None, presets_dir=None, runner=None,
                 map_name=DEFAULT_MAP, courses_dir=None):
        self.lock = threading.RLock()
        self.mgeo_dir = mgeo_dir
        self.runner = runner
        self._graphs = {}
        self._map_cache = {}

        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.presets = cfgmod.PresetStore(
            presets_dir or os.path.join(os.path.dirname(here), 'presets'))

        self.config = cfgmod.new_config()
        self.config['map'] = map_name
        self.route = None          # route_between 결과 (점열 포함)
        self.route_cum = None      # 경로 누적 호길이
        # SUSPECT 전용 경로. 옆 차선 주행에서만 채워진다 (`runtime/kinds.py`).
        # 수동으로 경로를 찍으면 해제된다 — 두 차가 같은 경로를 탄다.
        self.suspect_route = None
        # 경로·구간이 바뀔 때마다 오르는 번호. **화면이 이것만 보고 다시 받는다.**
        # 대량 수집은 run 마다 경로를 갈아끼우는데, 브라우저가 그 사실을 알 길이
        # 없어 배치 중에는 차량만 움직이고 경로는 빈 채로 남아 있었다. 매번
        # `/api/route` 를 다시 받게 하면 바뀌지 않은 run 중에도 점열을 계속
        # 실어 나른다 — 바뀐 순간에만 한 번 받게 한다.
        self.route_rev = 0
        # 정지선 지도 기억. 신호 계획의 발동 지점을 여기서 얻는다. 경로가 바뀌면
        # 버린다 — `route_rev` 가 그 신호다.
        self._stop_lines_cache = None
        self._stop_lines_rev = -1
        # NPC 가 갈 길 기억. (맵, 출발, 도착) -> 점열 또는 None.
        # 설정을 볼 때마다 NPC 수만큼 Dijkstra 를 돌릴 이유가 없다 (`_npc_path`).
        self._npc_paths = {}
        # 대량 수집 슈퍼바이저. dry-run 에서도 만든다 — 후보 카탈로그와 미리보기는
        # 시뮬레이터 없이 확인할 수 있어야 한다 (시작만 막힌다).
        self.batch = None          # 아래에서 만든다 (import 순서 때문에 지연)
        self.status = IDLE
        self.message = ''
        self.events = collections.deque(maxlen=300)
        self.started_at = None
        self.run_dir = None

        from .batch import BatchSupervisor
        self.batch = BatchSupervisor(self)

        # 신호등 제어(S15P21A205-226). 시뮬레이터는 주행기가 들고 있으므로 함수로
        # 넘긴다 — 관리 페이지는 시뮬레이터 없이도 떠야 한다.
        self.signals = signalsmod.SignalControl(
            lambda: getattr(self.runner, 'sim', None), self.graph, self.log)
        # 신호 계획이 이것으로 신호를 건다(S15P21A205-232 뒤). 실행기가 먼저
        # 만들어지므로 여기서 건네준다 — **사람이 누르는 것과 같은 객체여야 한다.**
        # 따로 만들면 붙들어 둔 목록이 둘로 갈려 화면에 절반만 보인다.
        if self.runner is not None:
            self.runner.signals = self.signals

        # PATROL 순찰 루트 편집기(S15P21A205-136). 판단 노드로 보내는 발행 함수는 scenario_node 가
        # 넣는다 — dry-run 이면 비어 있어 저장만 된다.
        self.patrol_courses = patrolmod.PatrolCourses(self.graph, self.log, courses_dir)
        if self.runner is not None:
            self.patrol_courses.mover = self._move_patrol
        # 관제 연동(4단계) — 모니터링 채널을 구독해 시연 큐를 움직인다. 기본은 꺼져 있다. 주소와 차량
        # 코드는 scenario_node 가 파라미터로 바꾼다.
        self.control_link = linkmod.ControlLink(self)
        # 추적 카드 — 판단 노드가 누구를 쫓는지. `scenario_node` 가 ROS 구독으로 채운다(없으면 신호 없음으로 보인다).
        self.tracking = TrackingView()

        self.log('info', '관리 페이지 준비됨')

    def _move_patrol(self, xy, heading_deg):
        """PATROL 을 (x, y) · 방향으로 옮긴다 — 순찰 루트의 출발 위치(`runtime/patrol_courses.py`).

        **시나리오가 도는 동안은 옮기지 않는다.** 주행 루프가 그 차를 몰거나(수집) 시나리오가 무대를 깐 뒤다.
        순찰 스택이 모는 차를 순찰 중에 옮기면 코스를 돌던 차가 튄다 — 그래서 관제 연동은 순찰 시작(CREATED)
        때 옮긴다. 높이는 지금 차 높이를 쓴다(지면 아래로 파묻히거나 떨어지지 않게).
        """
        from ..sim import world as W
        from ..sim.client import z_of
        with self.lock:
            if self.status in (STARTING, RUNNING):
                raise cfgmod.ConfigError('시나리오가 도는 중이다 — 멈춘 뒤에 옮긴다')
        runner = self.runner
        pid = runner.resolve_patrol()
        if not pid:
            raise cfgmod.ConfigError('시뮬레이터에서 PATROL 을 찾지 못했다')
        state = runner.sim.states().get(pid) or {}
        z = z_of(state) if state else patrolmod.PLACE_Z
        W.place(runner.sim, pid, [float(xy[0]), float(xy[1]), float(z)], float(heading_deg))
        return 'id=%s' % pid

    # ── 로그 ────────────────────────────────────────────────
    def log(self, kind, text):
        with self.lock:
            self.events.appendleft({
                'at': time.strftime('%H:%M:%S'),
                'kind': kind,
                'text': text,
            })

    # ── 지도 ────────────────────────────────────────────────
    def graph(self, map_name=None):
        name = map_name or self.config['map']
        with self.lock:
            if name not in self._graphs:
                self._graphs[name] = LinkGraph(name, self.mgeo_dir)
            return self._graphs[name]

    def map_data(self, map_name=None):
        name = map_name or self.config['map']
        with self.lock:
            if name not in self._map_cache:
                self._map_cache[name] = map_payload(self.graph(name))
            return self._map_cache[name]

    def available_maps(self):
        base = self.mgeo_dir
        if not base:
            from ..mgeo.graph import default_mgeo_dir
            base = default_mgeo_dir()
        if not base or not os.path.isdir(base):
            return [self.config['map']]
        return sorted(d for d in os.listdir(base)
                      if os.path.isfile(os.path.join(base, d, 'link_set.json')))

    # ── 경로 ────────────────────────────────────────────────
    def touch_route(self):
        """경로나 구간이 바뀌었음을 알린다. 락 안에서 부른다.

        구간도 같이 센다 — 화면은 구간을 `route_view()` 로 받으므로, 구간만
        바뀐 것도 경로가 바뀐 것과 똑같이 다시 받아야 한다.
        """
        with self.lock:
            self.route_rev += 1
            return self.route_rev

    def set_route(self, start_xy, goal_xy):
        """지도에서 찍은 두 점을 잇는다 (`경로 지정` 모드). 실패하면 MGeoError.

        **경유 경로와 다른 길이다.** 이쪽은 차선 변경을 만들지 않는다 — 두 점만
        찍는 모드의 동작은 지금까지와 한 점도 달라지지 않아야 한다.
        """
        return self._seat_route(self.graph().route_between(start_xy, goal_xy),
                                start_xy, goal_xy, [])

    def set_via_route(self, marks):
        """찍은 점들을 순서대로 모두 지나는 경로 (`경유 경로` 모드).

        `marks` 는 [시작점, 경유점..., 도착점] 이고 두 개 이상이어야 한다.
        **점이 둘뿐이어도 경유 경로로 만든다** — 화면은 찍을 때마다 지금까지의
        점을 통째로 보내므로 두 번째 클릭은 늘 점 두 개다. 여기서 두 점 경로로
        넘기면 그 클릭에서만 차선 변경이 빠진다 (`graph.route_through` 머리말).

        차선 변경 전이 거리는 **설정된 SUSPECT 속도**에서 뽑는다. 관리 페이지에서
        속도를 바꾸고 경로를 다시 찍으면 그 속도에 맞는 전이가 나온다.
        """
        marks = [[float(m[0]), float(m[1])] for m in (marks or [])]
        if len(marks) < 2:
            raise cfgmod.ConfigError('경로에는 점이 두 개 이상 필요하다')
        route = self.graph().route_through(
            marks,
            change_m=lane_change_length(self.config['suspect']['max_velocity_kmh']))
        return self._seat_route(route, marks[0], marks[-1], marks[1:-1])

    def _seat_route(self, route, start_xy, goal_xy, vias):
        """만들어진 경로를 앉히고 화면에 보낼 모양으로 돌려준다."""
        with self.lock:
            self.config['route']['start'] = [float(start_xy[0]), float(start_xy[1])]
            self.config['route']['goal'] = [float(goal_xy[0]), float(goal_xy[1])]
            self.config['route']['vias'] = [list(v) for v in vias]
            self.route = route
            self.route_cum = cumulative_length(route['points'])
            self.suspect_route = None
            # 경로가 바뀌면 예전 구간의 호길이는 뜻을 잃는다. 좌표는 남아 있으므로
            # 다시 투영한다. 경로에서 멀어진 구간은 사용자가 지우게 표시만 한다.
            self._reproject_zones()
            self.touch_route()
            if self.status in (IDLE, READY, FAILED):
                self.status = READY
        changes = route.get('lane_changes') or []
        self.log('ok', '경로 %d m · 링크 %d개%s%s (스냅 출발 %.1f m · 도착 %.1f m)'
                 % (round(route['length']), len(route['link_path']),
                    ' · 경유 %d개' % len(vias) if vias else '',
                    ' · 차선 변경 %d회' % len(changes) if changes else '',
                    route['start']['snap_distance'], route['goal']['snap_distance']))
        for change in changes:
            self.log('info', '  %.0f m 지점에서 %s 쪽으로 %.0f m 에 걸쳐 차선 변경'
                     % (change['start_s'],
                        '좌' if change.get('side') == 'left' else '우',
                        change['length_m']))
        return self.route_view()

    def set_route_object(self, route, suspect_route=None):
        """이미 만들어진 경로를 그대로 앉힌다. 대량 수집이 쓴다.

        `set_route` 는 좌표 두 개로 **탐색까지** 한다. 배치는 유형이 이미 탐색을
        끝냈으므로(`runtime/kinds.py`) 같은 탐색을 두 번 할 이유가 없고, 회전
        후보처럼 좌표를 다시 스냅하면 다른 경로가 나올 수 있다.
        """
        with self.lock:
            self.route = route
            self.route_cum = cumulative_length(route['points'])
            self.suspect_route = suspect_route
            start = route.get('start') or {}
            goal = route.get('goal') or {}
            self.config['route'] = {
                'start': list(start.get('position') or route['points'][0]),
                'goal': list(goal.get('position') or route['points'][-1]),
                # 배치가 만든 경로는 경유점으로 찍은 것이 아니다. 남겨 두면
                # 프리셋으로 저장했을 때 지난 경로의 경유점이 딸려 나간다.
                'vias': [],
            }
            self._reproject_zones()
            self.touch_route()
            if self.status in (IDLE, READY, FAILED):
                self.status = READY
        return self.route_view()

    def clear_route(self):
        with self.lock:
            self.route = None
            self.route_cum = None
            self.suspect_route = None
            self.config['route'] = {'start': None, 'goal': None, 'vias': []}
            self.touch_route()
            if self.status in (READY, FAILED):
                self.status = IDLE
        self.log('info', '경로를 지웠다')

    def route_view(self):
        """브라우저에 보낼 경로. 점열은 그리기용으로만 쓰므로 솎아 보낸다."""
        with self.lock:
            route = self.route
            if not route:
                return None
            return {
                'start': route['start'],
                'goal': route['goal'],
                'length': round(route['length'], 1),
                'links': route['link_path'],
                'points': thin_points(route['points']),
                'point_count': len(route['points']),
                # 경유 경로에만 있다. 화면이 마커와 차선 변경 구간을 그린다.
                'vias': route.get('vias') or [],
                'lane_changes': route.get('lane_changes') or [],
                'zones': self._zone_views(),
                # 주변 NPC. **구간과 같은 길로 싣는다** — 대량 수집은 run 마다
                # 이것을 갈아끼우는데, 설정 응답으로만 나가면 배치가 도는 동안
                # 화면에 지난 run 의 NPC 가 남는다.
                'npcs': self._npc_views(),
                # SUSPECT 가 다른 길을 타는 유형(옆 차선 주행)에서만 채워진다.
                # 없으면 두 차가 같은 경로를 탄다는 뜻이라 `null` 이다.
                'suspect_points': (thin_points(self.suspect_route['points'])
                                   if self.suspect_route else None),
                # 이 응답이 **몇 번째 경로인가.** 화면은 이 값을 기억해 두고
                # `/api/state` 의 것과 다를 때만 다시 받는다. 상태에 실린 값을
                # 그대로 기억하면 두 요청 사이에 run 이 바뀐 경우 한 세대를
                # 건너뛰어, 화면에 지난 run 의 경로가 남는다.
                'rev': self.route_rev,
            }

    def reachable_links(self, xy):
        return sorted(self.graph().reachable_links_from(xy[0], xy[1]))

    # ── 이상주행 구간 ───────────────────────────────────────
    def _project(self, xy):
        if not self.route:
            raise MGeoError('경로를 먼저 지정할 것')
        return project_on_path(self.route['points'], xy, self.route_cum)

    def _reproject_zones(self):
        for zone in self.config['zones']:
            self._fill_zone_geometry(zone)

    def _fill_zone_geometry(self, zone):
        """구간의 좌표를 현재 경로에 투영해 호길이를 채운다.

        구간 판정을 좌표 거리로 하면 순환로에서 차가 같은 지점 근처를 두 번
        지날 때 오작동한다. 경로상 위치 s 로 판정하면 그런 일이 없다.
        """
        if not self.route or not zone.get('start'):
            zone['s_start'] = zone['s_end'] = None
            zone['off_route'] = False
            return
        a = project_on_path(self.route['points'], zone['start'], self.route_cum)
        b = (project_on_path(self.route['points'], zone['end'], self.route_cum)
             if zone.get('end') else a)
        s0, s1 = sorted((a['s'], b['s']))
        zone['s_start'] = round(s0, 2)
        zone['s_end'] = round(s1, 2)
        zone['position'] = a['position']
        zone['position_end'] = b['position']
        # 경로에서 반차선 넘게 떨어졌으면 다른 길을 찍은 것이다
        zone['off_route'] = max(a['distance'], b['distance']) > 2.0

    def _zone_views(self):
        out = []
        for i, zone in enumerate(self.config['zones']):
            view = dict(zone)
            view['index'] = i
            view['label'] = cfgmod.DISTURBANCE_TYPES[zone['type']]['label']
            out.append(view)
        return out

    def add_zone(self, raw):
        zone = cfgmod.normalize_zone(raw)
        if not zone['start']:
            raise cfgmod.ConfigError('구간 시작 좌표가 없다')
        if not zone['end']:
            # b안 — 구간이 아니라 한 지점. 길이 0 인 구간으로 다룬다.
            zone['end'] = list(zone['start'])
        with self.lock:
            self._fill_zone_geometry(zone)
            self.config['zones'].append(zone)
            self.touch_route()
        spec = cfgmod.DISTURBANCE_TYPES[zone['type']]
        length = (zone.get('s_end') or 0) - (zone.get('s_start') or 0)
        self.log('ok', '주입 구간 추가 — %s · %.0f~%.0f m (%.0f m) · %.1f초 간격'
                 % (spec['label'], zone.get('s_start') or 0,
                    zone.get('s_end') or 0, length, zone['interval']))
        return self._zone_views()

    def remove_zone(self, index):
        with self.lock:
            if not (0 <= index < len(self.config['zones'])):
                raise cfgmod.ConfigError('없는 구간이다: %s' % index)
            zone = self.config['zones'].pop(index)
            # 큐가 구간 번호를 들고 있다(AFTER_ZONE). 신호 계획과 같은 까닭으로 따라 밀고, 지운 구간을 기다리던 큐는 버린다.
            kept = []
            for cue in self.config['cues']:
                if cue['trigger'] == 'AFTER_ZONE' and cue['zone'] is not None:
                    if cue['zone'] == index:
                        continue
                    if cue['zone'] > index:
                        cue['zone'] -= 1
                kept.append(cue)
            dropped = len(self.config['cues']) - len(kept)
            self.config['cues'] = kept
            self.touch_route()
        self.log('info', '주입 구간 삭제 — %s'
                 % cfgmod.DISTURBANCE_TYPES[zone['type']]['label'])
        if dropped:
            self.log('warn', '그 구간을 기다리던 큐 %d개도 같이 지웠다' % dropped)
        return self._zone_views()

    def set_zones(self, raws):
        """구간 목록을 통째로 바꾼다. 대량 수집이 유형별 주입 설정을 넣는다."""
        zones = [cfgmod.normalize_zone(z) for z in (raws or [])]
        with self.lock:
            for zone in zones:
                if not zone.get('end'):
                    zone['end'] = list(zone['start'])
                self._fill_zone_geometry(zone)
            self.config['zones'] = zones
            dropped = self._prune_cues()
            self.touch_route()
        if dropped:
            self.log('warn', '주입 구간이 바뀌어 큐 %d개를 지웠다' % dropped)
        return self._zone_views()

    def clear_zones(self):
        with self.lock:
            self.config['zones'] = []
            dropped = self._prune_cues()
            self.touch_route()
        self.log('info', '주입 구간을 모두 지웠다')
        if dropped:
            self.log('warn', '구간을 기다리던 큐 %d개도 같이 지웠다' % dropped)
        return []

    # ── NPC 교통 ────────────────────────────────────────────
    #
    # 구간과 달리 **경로에 투영하지 않는다.** NPC 는 SUSPECT 경로와 상관없이
    # 어디든 놓을 수 있어야 한다. 대신 도로에 스냅한다 — 찍은 그대로 띄우면
    # 차가 밭에 서거나 엉뚱한 방향을 보고, 그 방향으로 내장 AI 가 출발한다.
    def _snap_to_road(self, xy, what):
        snapped = self.graph().snap(xy[0], xy[1])
        if snapped is None:
            raise MGeoError('%s 근처에 도로가 없다' % what)
        if snapped['distance'] > 30.0:
            # 조사가 붙지 않는 형태로 쓴다. 뒤에 오는 말이 '위치'·'도착점' 처럼
            # 받침 유무가 달라 '이/가' 를 고를 수 없다.
            raise MGeoError('%s — 도로에서 %.0f m 떨어져 있다. 도로 위를 찍을 것'
                            % (what, snapped['distance']))
        return snapped

    def _npc_path(self, npc):
        """출발점에서 도착점까지 **도로를 따라가는** 점열. 못 찾으면 None.

        화면이 직선으로만 그리면 어디로 갈지가 보이지 않는다. 교차로를 돌아
        들어가는 POLICE 는 직선과 실제 길이 전혀 다르고, 교차 NPC 도 어느 접근로로
        나오는지가 직선으로는 안 보인다 (`runtime/cues.py` 의 시연 5 · 10단계).

        **밟을 링크를 들고 있으면 그것을 잇는다.** 이제 손으로 놓은 NPC 도
        그렇고(`_route_npc`) 대량 수집이 놓은 NPC 도 그렇다
        (`runtime/traffic.py`). 그 목록이 `SetVehicleRoute` 로 나가는 바로 그
        길이라 탐색보다 정확하고, **Dijkstra 를 한 번도 돌리지 않는다** — run
        마다 14대를 갈아끼우는 배치에서 이 차이가 크다.

        **링크가 없으면 그것은 짚어 본 길일 뿐이다.** 길을 못 찾아 도착점만 준
        NPC 가 그렇고(`_route_npc` 의 경고), 그 차는 `SetVehicleDestination` 만
        받아 경로를 시뮬레이터가 짠다. 화면은 그 경우를 점선으로 가른다
        (`web/static/app.js`).

        **결과를 캐시한다.** `_npc_views` 는 설정을 볼 때마다 불린다. 좌표는 놓을
        때 도로에 스냅돼 고정되므로(`add_npc`) 좌표 자체를 열쇠로 쓸 수 있다.
        """
        if not npc.get('goal') or not npc.get('start'):
            return None
        key = (self.config['map'], tuple(npc['start']), tuple(npc['goal']),
               tuple(npc.get('route_links') or ()))
        if key in self._npc_paths:
            return self._npc_paths[key]
        try:
            points = self._npc_path_points(npc)
            path = {'points': thin_points(points, limit=400),
                    # **도로를 따라간 거리다.** 좌표 사이 직선거리로는 그 차가
                    # 제 시간에 도착할지 가늠할 수 없다 — 교차 NPC 는 SUSPECT 가
                    # 서 있는 동안 교차로를 지나야 한다 (`runtime/cues.py`).
                    'length': round(polyline_length(points), 1)}
        except Exception:                       # noqa: BLE001 — 화면은 살아 있어야 한다
            path = None                         # 길이 없으면 화면이 직선으로 그린다
        self._npc_paths[key] = path
        return path

    def _npc_path_points(self, npc):
        links = npc.get('route_links')
        if links:
            points, _labels = self.graph().join_links(list(links))
            return trim_path(points, npc.get('start'), npc.get('goal'))
        return self.graph().route_between(npc['start'], npc['goal'])['points']

    def _npc_views(self):
        out = []
        for i, npc in enumerate(self.config['npcs']):
            view = dict(npc)
            view['index'] = i
            # 도로를 따라가는 길. 못 찾으면 None 이고 화면이 직선으로 떨어진다.
            found = self._npc_path(npc)
            view['path'] = (found or {}).get('points')
            view['path_m'] = (found or {}).get('length')
            # 이 길이 **정해진 길인가, 짚어 본 길인가.** 링크를 들고 있으면
            # 그대로 `SetVehicleRoute` 로 나가고(`runtime/npc.py`), 없으면
            # 시뮬레이터가 제 길을 짠다. 화면이 실선과 점선으로 가른다.
            view['fixed'] = bool(npc.get('route_links'))
            view['label'] = cfgmod.NPC_KINDS[npc['kind']]['label']
            view['action_label'] = cfgmod.ARRIVAL_ACTIONS[npc['on_arrival']]['label']
            # 겉모습. **이름표와 색을 여기서 풀어 준다** — 저장에는 고르지 않은
            # 것이 빈 칸으로 남으므로(`config.NPC_DEFAULTS`), 화면이 기본값을
            # 다시 알아내게 두면 두 곳에 같은 기본값이 생긴다.
            model = npc.get('model') or cfgmod.NPC_MODEL_DEFAULT
            color = npc.get('color') or cfgmod.NPC_COLOR_DEFAULT
            view['model_label'] = cfgmod.NPC_MODELS[model]['label']
            view['color_label'] = cfgmod.NPC_COLORS[color]['label']
            view['color_hex'] = cfgmod.npc_color_hex(color)
            out.append(view)
        return out

    def _route_npc(self, npc):
        """이 NPC 가 **밟을 링크**를 정한다. `route_links` 를 채운다.

        도착점만 주면 경로는 시뮬레이터가 짜고, 그래서 **run 마다 다른 길로
        간다** — 같은 시나리오를 두 번 돌려도 NPC 가 다른 갈림길로 빠진다.
        SUSPECT 는 우리가 경로를 쥐고 몰기 때문에 그런 일이 없고
        (`ad/driver.py`), NPC 도 같아야 시연과 수집이 재현된다.

        길은 SUSPECT 경유 경로와 **같은 함수로** 짚는다
        (`graph.route_through`). 경유점을 안 찍었으면 점이 둘뿐인 경유 경로이고,
        그래도 여기를 거친다 — 두 점짜리 길도 링크열이 정해져야 고정된다.

        **출발·도착·경유점을 경로가 앉힌 자리로 바꾼다.** 스냅 결과가 두 벌
        있으면(클릭 좌표 하나, 경로 위 좌표 하나) 차는 한쪽에 서고 길은 다른
        쪽에서 시작한다. 방위도 경로에서 가져와야 차가 제 길을 보고 선다.

        **사람이 찍은 경유점은 조용히 버리지 않는다.** 경유점이 있는데 길을 못
        찾으면 올린다 — 그 NPC 를 놓아 봐야 찍은 대로 안 간다. 두 점짜리는
        지금까지처럼 목적지만 주고 넘어간다 (경고는 남긴다).
        """
        marks = ([list(npc['start'])]
                 + [list(v) for v in (npc.get('vias') or [])]
                 + [list(npc['goal'])])
        # 차선 변경 전이 거리는 **그 차의 속도**에서 뽑는다. 안 골랐으면 내장
        # AI 에 맡긴 것이라 SUSPECT 속도를 대신 쓴다 (`set_via_route` 와 같다).
        with self.lock:
            speed = (npc.get('speed_kmh')
                     or self.config['suspect']['max_velocity_kmh'])
        try:
            route = self.graph().route_through(marks,
                                               change_m=lane_change_length(speed))
        except MGeoError as exc:
            if npc.get('vias'):
                raise
            npc['route_links'] = None
            self.log('warn', 'NPC 가 갈 길을 못 찾았다 (%s). 도착점만 준다 —'
                             ' 그 차는 run 마다 다른 길로 갈 수 있다' % exc)
            return
        _seat_on_route(npc, route)

    def _route_escort(self, escort):
        """동행 차량이 달릴 길. NPC 와 **같은 방식으로** 짚는다 (`_route_npc`).

        다른 것 둘 —

          · **길이 없으면 언제나 올린다.** NPC 는 두 점짜리면 목적지만 주고
            넘어갈 수 있지만(내장 AI 가 알아서 간다), 동행 차량은 우리가 그
            점열을 따라 몰기 때문에 길이 없으면 **놓을 수가 없다**
          · 차선 변경 전이 거리를 그 차의 **목표 속도**에서 뽑는다. 상한이
            아니라 실제로 낼 속도라 전이 거리가 그 값에 맞아야 한다
        """
        marks = ([list(escort['start'])]
                 + [list(v) for v in (escort.get('vias') or [])]
                 + [list(escort['goal'])])
        with self.lock:
            speed = (escort.get('max_velocity_kmh')
                     or self.config['suspect']['max_velocity_kmh'])
        route = self.graph().route_through(
            marks, change_m=lane_change_length(speed))
        _seat_on_route(escort, route)

    def _reroute_npcs(self):
        """불러온 설정의 NPC 에게 밟을 링크를 다시 짚어 준다.

        **저장에는 좌표만 남기면 된다.** 링크열은 좌표와 맵에서 다시 나오므로,
        이 손질 하나로 이 기능이 생기기 전에 저장한 설정도 고정 경로가 된다.

        여기서는 **하나도 올리지 않는다.** 설정을 불러오는 일이 NPC 한 대
        때문에 통째로 실패하면 안 된다 — 다른 맵에서 저장한 것일 수도 있다.
        """
        failed = []
        with self.lock:
            for i, npc in enumerate(self.config['npcs']):
                if not npc.get('goal'):
                    continue
                try:
                    self._route_npc(npc)
                except MGeoError as exc:
                    npc['route_links'] = None
                    failed.append((i + 1, exc))
            self._npc_paths.clear()
        # 로그는 **락 밖에서** 남긴다. 로그 한 줄이 구독자에게 나가는 동안
        # 설정을 붙들고 있으면 화면 요청이 그만큼 기다린다.
        for number, exc in failed:
            self.log('warn', 'N%d 의 길을 다시 짚지 못했다: %s' % (number, exc))

    def add_npc(self, raw):
        npc = cfgmod.normalize_npc(raw)
        if not npc['start']:
            raise cfgmod.ConfigError('NPC 위치가 없다')
        start = self._snap_to_road(npc['start'], 'NPC 위치')
        npc['start'] = [round(v, 2) for v in start['position']]
        npc['heading'] = round(start['heading'], 2)
        npc['link'] = start['link']

        if npc['kind'] == 'DRIVING':
            if not npc['goal']:
                raise cfgmod.ConfigError('주행 NPC 는 도착점이 필요하다')
            goal = self._snap_to_road(npc['goal'], 'NPC 도착점')
            npc['goal'] = [round(v, 2) for v in goal['position']]
        if npc['goal']:
            self._route_npc(npc)

        with self.lock:
            self.config['npcs'].append(npc)
        spec = cfgmod.NPC_KINDS[npc['kind']]
        looks = '%s %s' % (
            cfgmod.NPC_COLORS[npc.get('color') or cfgmod.NPC_COLOR_DEFAULT]['label'],
            cfgmod.NPC_MODELS[npc.get('model') or cfgmod.NPC_MODEL_DEFAULT]['label'])
        # 속도는 **건 것만** 적는다. 안 걸면 내장 AI 가 링크 제한속도로 몰고,
        # 그 값은 도로마다 달라 여기서 알 수 없다 — 기본값을 찍어 넣으면 걸지
        # 않은 run 이 기록에서는 걸린 것처럼 보인다.
        pace = (' · %.0f km/h' % npc['speed_kmh']) if npc.get('speed_kmh') else ''
        # 밟을 링크 수를 같이 적는다. **길을 쥔 차와 못 쥔 차는 다른 차다** —
        # 못 쥐면 run 마다 다른 길로 간다 (`_route_npc`).
        road = ''
        if npc.get('route_links'):
            road = ' · 링크 %d개' % len(npc['route_links'])
            if npc.get('vias'):
                road += '(경유 %d개)' % len(npc['vias'])
        if npc['kind'] == 'DRIVING':
            self.log('ok', 'NPC 추가 — %s · %s%s%s · (%.0f, %.0f) -> (%.0f, %.0f) · 도착시 %s'
                     % (spec['label'], looks, pace, road,
                        npc['start'][0], npc['start'][1],
                        npc['goal'][0], npc['goal'][1],
                        cfgmod.ARRIVAL_ACTIONS[npc['on_arrival']]['label']))
        else:
            self.log('ok', 'NPC 추가 — %s · %s · (%.0f, %.0f)'
                     % (spec['label'], looks, npc['start'][0], npc['start'][1]))
        return self._npc_views()

    def remove_npc(self, index):
        with self.lock:
            if not (0 <= index < len(self.config['npcs'])):
                raise cfgmod.ConfigError('없는 NPC 다: %s' % index)
            npc = self.config['npcs'].pop(index)
            dropped = self._shift_cue_targets(index)
        self.log('info', 'NPC 삭제 — %s' % cfgmod.NPC_KINDS[npc['kind']]['label'])
        if dropped:
            self.log('warn', '그 차를 몰던 큐 %d개도 같이 지웠다' % dropped)
        return self._npc_views()

    def _shift_cue_targets(self, removed):
        """NPC 하나가 빠졌다. 큐가 가리키는 번호를 따라 민다 — 지운 것은 버린다.

        **안 밀면 큐가 옆 차를 몬다.** 번호는 목록의 자리이고 스폰 id 도 그
        자리에서 나오므로(`npc.vehicle_id`), 앞의 차가 빠지면 뒤의 큐가 전부 한
        칸씩 어긋난다. 지운 차를 몰던 큐는 가리킬 데가 없으니 같이 버린다 —
        남겨 두면 주행 중에 조용히 아무 일도 하지 않는다.

        **락은 부르는 쪽이 잡는다.**
        """
        kept, dropped = [], 0
        for cue in self.config['cues']:
            if cue['target'] is None:
                kept.append(cue)                # SUSPECT 에 거는 큐(TRACK_SUSPECT) — NPC 와 무관하다
                continue
            if cue['target'] == removed:
                dropped += 1
                continue
            if cue['target'] > removed:
                cue['target'] -= 1
            kept.append(cue)
        self.config['cues'] = kept
        return dropped

    def set_npcs(self, raws):
        """NPC 목록을 통째로 바꾼다. 대량 수집이 run 마다 주변 트래픽을 넣는다.

        **이미 도로 위에서 뽑은 자리는 다시 스냅하지 않는다.** 배치가 넘기는
        좌표는 MGeo 링크 위의 점이고 방위도 그 링크에서 나온 값이다
        (`runtime/traffic.py`). 여기서 또 스냅하면 옆 차선에 놓은 자리가
        `snap` 의 최근접 판정에 끌려 기준 차선으로 되돌아갈 수 있다 —
        `graph.snap` 은 가장 가까운 링크를 고르는데 차선 폭이 3.5 m 다.
        """
        npcs = [cfgmod.normalize_npc(n) for n in (raws or [])]
        with self.lock:
            for npc in npcs:
                if npc.get('heading') is not None and npc.get('link'):
                    continue
                spot = self._snap_to_road(npc['start'], 'NPC 위치')
                npc['start'] = [round(v, 2) for v in spot['position']]
                npc['heading'] = round(spot['heading'], 2)
                npc['link'] = spot['link']
            self.config['npcs'] = npcs
            # 목록을 통째로 갈았으니 큐가 가리키던 자리의 뜻이 달라졌다. 못
            # 가리키게 된 것만 버린다 (대량 수집은 큐를 쓰지 않으므로 보통 0개다).
            dropped = self._prune_cues()
            # 화면이 경로를 다시 받는 계기다. 알리지 않으면 배치가 도는 동안
            # 지도에 지난 run 의 NPC 가 남는다 (`set_zones` 와 같은 까닭).
            self.touch_route()
        if dropped:
            self.log('warn', 'NPC 목록이 바뀌어 큐 %d개를 지웠다' % dropped)
        return self._npc_views()

    def _prune_cues(self):
        """가리킬 데가 없어진 큐를 버린다 — 버린 개수. **락은 부르는 쪽이 잡는다.**"""
        kept = []
        for cue in self.config['cues']:
            try:
                cfgmod.check_cue(cue, self.config['npcs'],
                                 self.config['signal_plan'], zones=self.config['zones'])
            except cfgmod.ConfigError:
                continue
            kept.append(cue)
        dropped = len(self.config['cues']) - len(kept)
        self.config['cues'] = kept
        return dropped

    def clear_npcs(self):
        with self.lock:
            self.config['npcs'] = []
            # 큐는 NPC 를 가리키는 것뿐이라 NPC 가 없으면 뜻이 없다.
            dropped, self.config['cues'] = len(self.config['cues']), []
        self.log('info', 'NPC 를 모두 지웠다')
        if dropped:
            self.log('info', '큐 %d개도 같이 지웠다' % dropped)
        return []

    # ── 동행 차량 (S15P21A205-239) ──────────────────────────
    #
    # NPC 와 나란히 두되 **섞지 않는다.** 모는 주체가 다르고(`runtime/escorts.py`),
    # 차량 큐(`cues`)가 NPC 를 번호로 가리키므로 한 목록에 두면 번호가 엉킨다.
    def _escort_views(self):
        out = []
        for i, escort in enumerate(self.config['escorts']):
            view = dict(escort)
            view['index'] = i
            view['vehicle_id'] = escortmod.vehicle_id(i)
            found = self._escort_path(escort)
            view['path'] = (found or {}).get('points')
            view['path_m'] = (found or {}).get('length')
            model = escort.get('model') or cfgmod.NPC_MODEL_DEFAULT
            color = escort.get('color') or cfgmod.NPC_COLOR_DEFAULT
            view['model_label'] = cfgmod.NPC_MODELS[model]['label']
            view['color_label'] = cfgmod.NPC_COLORS[color]['label']
            view['color_hex'] = cfgmod.npc_color_hex(color)
            out.append(view)
        return out

    def _escort_path(self, escort):
        """지도에 그릴 길. **주행에 쓰는 것과 같은 점열이다.**

        `runtime/escorts.py` 가 달릴 때 만드는 것과 같은 방식으로 만든다 —
        링크를 잇고 출발·도착에서 자른다. 화면에 그려진 선이 곧 그 차가 갈
        길이어야 한다. NPC 와 달리 "짚어 본 길" 인 경우가 없다: 길이 없으면
        그 차는 아예 놓이지 않는다 (`_route_escort`).
        """
        links = escort.get('route_links')
        if not links:
            return None
        key = (self.config['map'], tuple(links),
               tuple(escort.get('start') or ()), tuple(escort.get('goal') or ()))
        if key in self._npc_paths:
            return self._npc_paths[key]
        try:
            points, _labels = self.graph().join_links(list(links))
            points = trim_path(points, escort.get('start'), escort.get('goal'))
            path = {'points': thin_points(points, limit=400),
                    'length': round(polyline_length(points), 1)}
        except Exception:                       # noqa: BLE001 — 화면은 살아 있어야 한다
            path = None
        self._npc_paths[key] = path
        return path

    def add_escort(self, raw):
        """지도에 찍은 점들로 동행 차량 한 대를 놓는다.

        **대수를 여기서 막는다.** 틱 예산이 정하는 한계라(`config.MAX_ESCORTS`)
        주행을 시작하고 나서 알면 늦다 — 그때는 SUSPECT 주행이 같이 흔들린다.
        """
        escort = cfgmod.normalize_escort(raw)
        if not escort['start'] or not escort['goal']:
            raise cfgmod.ConfigError('동행 차량은 출발점과 도착점이 필요하다')
        with self.lock:
            if len(self.config['escorts']) >= cfgmod.MAX_ESCORTS:
                raise cfgmod.ConfigError(
                    '동행 차량은 %d 대까지다. 한 대를 지우고 다시 놓을 것'
                    % cfgmod.MAX_ESCORTS)
        self._snap_to_road(escort['start'], '동행 차량 위치')
        self._snap_to_road(escort['goal'], '동행 차량 도착점')
        self._route_escort(escort)

        with self.lock:
            self.config['escorts'].append(escort)
        looks = '%s %s' % (
            cfgmod.NPC_COLORS[escort.get('color') or cfgmod.NPC_COLOR_DEFAULT]['label'],
            cfgmod.NPC_MODELS[escort.get('model') or cfgmod.NPC_MODEL_DEFAULT]['label'])
        pace = ('%.0f km/h' % escort['max_velocity_kmh']
                if escort.get('max_velocity_kmh') else 'SUSPECT 와 같은 속도')
        self.log('ok', '동행 차량 추가 — %s · %s · 링크 %d개%s · (%.0f, %.0f) -> (%.0f, %.0f)'
                 % (looks, pace, len(escort['route_links']),
                    '(경유 %d개)' % len(escort['vias']) if escort['vias'] else '',
                    escort['start'][0], escort['start'][1],
                    escort['goal'][0], escort['goal'][1]))
        return self._escort_views()

    def remove_escort(self, index):
        with self.lock:
            if not (0 <= index < len(self.config['escorts'])):
                raise cfgmod.ConfigError('없는 동행 차량이다: %s' % index)
            self.config['escorts'].pop(index)
        self.log('info', '동행 차량 삭제')
        return self._escort_views()

    def clear_escorts(self):
        with self.lock:
            self.config['escorts'] = []
        self.log('info', '동행 차량을 모두 지웠다')
        return []

    def _reroute_escorts(self):
        """불러온 설정의 동행 차량에게 길을 다시 짚어 준다 (`_reroute_npcs`).

        **길을 못 짚은 차는 목록에서 뺀다.** NPC 는 도착점만 들고도 달릴 수
        있지만 이 차들은 우리가 점열을 따라 몰기 때문에, 길 없이 남겨 두면
        시작할 때 조용히 빠진다 — 불러오는 자리에서 까닭과 함께 알리는 편이 낫다.
        """
        kept, dropped = [], []
        with self.lock:
            for i, escort in enumerate(self.config['escorts']):
                try:
                    self._route_escort(escort)
                    kept.append(escort)
                except (MGeoError, cfgmod.ConfigError) as exc:
                    dropped.append((i + 1, exc))
            self.config['escorts'] = kept
            self._npc_paths.clear()
        for number, exc in dropped:
            self.log('warn', '동행 차량 %d 의 길을 다시 짚지 못해 뺐다: %s'
                     % (number, exc))

    # ── 설정 ────────────────────────────────────────────────
    # ── 신호등 ──────────────────────────────────────────────
    #
    # 운용 모드로 가리지 않는다. 시연에서는 "적색에 선다" 를 보여 주는 수단이고,
    # 수집에서는 **정당한 급제동** 대조군을 재현 가능하게 만드는 수단이라 양쪽에
    # 다 쓸모가 있다. 판단은 `runtime/signals.SignalControl` 이 하고 여기서는
    # 지도 클릭을 신호로 옮기기만 한다.
    def signal_at(self, xy):
        """지도에서 찍은 자리의 신호. 가까운 신호가 없으면 알려 준다."""
        got = self.signals.pick(xy)
        if got is None:
            raise MGeoError('그 자리 %.0f m 안에 차량 신호가 없다. 정지선 근처를 찍을 것'
                            % signalsmod.PICK_RADIUS_M)
        return got

    def set_signal(self, light_id, color, sibling=False):
        return self.signals.set(light_id, color, sibling=sibling)

    def release_signal(self, light_id=None):
        return self.signals.release(light_id)

    def watch_signals(self, on):
        return self.signals.watch(on)

    def signals_view(self):
        return self.signals.view()

    # ── 신호 계획 (SUSPECT 근접으로 발동) ───────────────────
    #
    # 구간(`zones`)과 같은 모양이다. 다른 것은 **발동 지점을 사람이 찍지 않는다**
    # 는 점이다 — 주 신호가 맡은 정지선에서 `lead_m` 을 빼 얻는다
    # (`runtime/signal_plan.resolve`).
    def _stop_lines(self):
        """지금 경로의 정지선 지도. 만들 수 없으면 None. 경로가 바뀌면 다시 만든다."""
        with self.lock:
            route, rev = self.route, self.route_rev
        if not route:
            return None
        if self._stop_lines_rev != rev:
            self._stop_lines_cache = None
            try:
                self._stop_lines_cache = stoplines.build(
                    self.graph().dir, route['points'], route.get('link_of_point'),
                    is_closed=bool(route.get('closed')))
            except Exception as exc:           # noqa: BLE001 — 화면은 살아 있어야 한다
                self.log('warn', '정지선을 찾지 못해 신호 계획의 발동 지점을 '
                                 '모른다 (%s)' % exc)
            self._stop_lines_rev = rev
        return self._stop_lines_cache

    def _signal_plan_views(self):
        plans = planmod.resolve(self.config['signal_plan'], self._stop_lines())
        for index, view in enumerate(plans):
            view['index'] = index
        return plans

    def signal_plan_view(self):
        return self._signal_plan_views()

    def add_signal_plan(self, raw):
        plan = cfgmod.normalize_signal_plan(raw)
        with self.lock:
            self.config['signal_plan'].append(plan)
            self.touch_route()
        views = self._signal_plan_views()
        added = views[-1]
        ids = ' · '.join(light['id'] for light in plan['lights'])
        if added['s_trigger'] is None:
            self.log('warn', '신호 계획 추가 — %s. **경로 위에 %s 의 정지선이 없어 '
                             '발동하지 않는다**' % (ids, plan['lights'][0]['id']))
        else:
            back = ('%s 뒤 %.0f초에 복귀'
                    % ('정지' if plan['from_stop'] else '발동', plan['hold_sec'])
                    if plan['timer'] else '복귀 없음 (타이머 끔)')
            self.log('ok', '신호 계획 추가 — %s · %.0f m 지점에서 발동 (정지선 %.0f m) · %s'
                     % (ids, added['s_trigger'], added['s_stop_line'], back))
        return views

    def remove_signal_plan(self, index):
        with self.lock:
            if not (0 <= index < len(self.config['signal_plan'])):
                raise cfgmod.ConfigError('없는 신호 계획이다: %s' % index)
            plan = self.config['signal_plan'].pop(index)
            # 큐가 계획 번호를 들고 있다. NPC 와 같은 까닭으로 따라 민다.
            for cue in self.config['cues']:
                if cue['trigger'] != 'AFTER_SIGNAL' or cue['plan'] is None:
                    continue
                if cue['plan'] > index:
                    cue['plan'] -= 1
            dropped = self._prune_cues()
            self.touch_route()
        self.log('info', '신호 계획 삭제 — %s'
                 % ' · '.join(light['id'] for light in plan['lights']))
        if dropped:
            self.log('warn', '그 계획을 기다리던 큐 %d개도 같이 지웠다' % dropped)
        return self._signal_plan_views()

    def set_signal_plan(self, raws):
        """계획 목록을 통째로 바꾼다. 프리셋과 대량 수집이 쓴다."""
        plans = [cfgmod.normalize_signal_plan(p) for p in (raws or [])]
        with self.lock:
            self.config['signal_plan'] = plans
            dropped = self._prune_cues()
            self.touch_route()
        if dropped:
            self.log('warn', '신호 계획이 바뀌어 큐 %d개를 지웠다' % dropped)
        return self._signal_plan_views()

    def clear_signal_plan(self):
        with self.lock:
            self.config['signal_plan'] = []
            dropped = self._prune_cues()
            self.touch_route()
        self.log('info', '신호 계획을 모두 지웠다')
        if dropped:
            self.log('info', '그 계획을 기다리던 큐 %d개도 같이 지웠다' % dropped)
        return []

    # ── 차량 큐 ─────────────────────────────────────────────
    #
    # NPC 와 신호 계획을 **번호로 가리킨다.** 좌표를 찍는 것이 아니라 이미 놓은
    # 것을 고르는 것이라, 지도에 그릴 것도 스냅할 것도 없다 — 여기가 구간·NPC
    # 와 다른 점이다. 대신 가리키는 대상이 사라지면 뜻이 달라지므로
    # `remove_npc` · `remove_signal_plan` 이 큐를 같이 손본다.
    def _cue_views(self):
        views = []
        npcs = self.config['npcs']
        for index, cue in enumerate(self.config['cues']):
            view = dict(cue)
            view['index'] = index
            view['trigger_label'] = cfgmod.CUE_TRIGGERS[cue['trigger']]['label']
            view['action_label'] = cfgmod.CUE_ACTIONS[cue['action']]['label']
            # 대상 이름표. 화면이 NPC 목록을 따로 뒤지지 않게 여기서 풀어 준다.
            target = cue['target']
            if target is None:
                view['target_label'] = 'SUSPECT'
                view['target_missing'] = False
            else:
                view['target_label'] = (
                    'NPC %d · %s' % (target + 1,
                                     cfgmod.NPC_KINDS[npcs[target]['kind']]['label'])
                    if 0 <= target < len(npcs) else 'NPC %d (없음)' % (target + 1))
                view['target_missing'] = not 0 <= target < len(npcs)
            if cue['trigger'] == 'EXTERNAL':
                view['name_label'] = cfgmod.EXTERNAL_NAMES[cue['name']]['label']
            if cue['trigger'] == 'AFTER_ZONE':
                view['zone_label'] = self.zone_label(cue['zone'])
            views.append(view)
        return views

    def cue_view(self):
        return self._cue_views()

    def zone_label(self, index):
        """'구간 2 · 사행 (먼저 지남 1번째)' — 큐가 가리키는 주입 구간을 **주행 순서**와 함께 부른다.

        저장값은 설정 목록의 번호지만, 사람은 SUSPECT 가 지나는 순서로 생각한다(찍은 순서와 다를 수 있다 — 시연
        sc_test6 은 두 번째로 찍은 구간을 먼저 지난다). 경로에 투영되지 않은 구간은 순서를 모른다.
        """
        zones = self.config['zones']
        if not 0 <= index < len(zones):
            return '구간 %d (없음)' % (index + 1)
        zone = zones[index]
        label = '구간 %d · %s' % (index + 1, cfgmod.DISTURBANCE_TYPES[zone['type']]['label'])
        order = sorted((z['s_start'], i) for i, z in enumerate(zones) if z.get('s_start') is not None)
        rank = [i for _, i in order]
        if index in rank:
            return '%s (지나는 순서 %d번째)' % (label, rank.index(index) + 1)
        return '%s (경로 밖)' % label

    def add_cue(self, raw):
        cue = cfgmod.normalize_cue(raw)
        with self.lock:
            cfgmod.check_cue(cue, self.config['npcs'], self.config['signal_plan'],
                             zones=self.config['zones'])
            self.config['cues'].append(cue)
        added = self._cue_views()[-1]
        wait = (' · %.1f초 뒤' % cue['delay_sec']) if cue['delay_sec'] else ''
        detail = ''
        if cue['trigger'] == 'AT_S':
            detail = ' (%.0f m 지점)' % cue['s']
        elif cue['trigger'] == 'AFTER_SIGNAL':
            detail = ' (신호 계획 %d)' % (cue['plan'] + 1)
        elif cue['trigger'] == 'EXTERNAL':
            detail = ' (%s)' % added['name_label']
        elif cue['trigger'] == 'AFTER_ZONE':
            detail = ' (%s)' % added['zone_label']
        self.log('ok', '큐 추가 — %s%s%s → %s 에 %s'
                 % (added['trigger_label'], detail, wait,
                    added['target_label'], added['action_label']))
        return self._cue_views()

    def remove_cue(self, index):
        with self.lock:
            if not (0 <= index < len(self.config['cues'])):
                raise cfgmod.ConfigError('없는 큐다: %s' % index)
            self.config['cues'].pop(index)
        self.log('info', '큐 %d 삭제' % (index + 1))
        return self._cue_views()

    def set_cues(self, raws):
        """큐 목록을 통째로 바꾼다. 프리셋이 쓴다."""
        cues = [cfgmod.normalize_cue(c) for c in (raws or [])]
        with self.lock:
            for i, cue in enumerate(cues):
                cfgmod.check_cue(cue, self.config['npcs'],
                                 self.config['signal_plan'], '큐 %d' % (i + 1),
                                 zones=self.config['zones'])
            self.config['cues'] = cues
        return self._cue_views()

    def clear_cues(self):
        with self.lock:
            self.config['cues'] = []
        self.log('info', '큐를 모두 지웠다')
        return []

    def fire_cue(self, name):
        """외부 신호를 켠다 (`EXTERNAL` 트리거).

        **시연 9~10단계의 진입점이다.** 관리 페이지 버튼과 관제 연동(출동 확정 —
        `runtime/control_link.py`)이 부른다. 실행기는 이름만 받아 큐에 넣고
        주행 루프가 다음 틱에 집어 간다 (`runner.fire_external`).
        """
        if name not in cfgmod.EXTERNAL_NAMES:
            raise cfgmod.ConfigError('모르는 외부 신호다: %r' % (name,))
        label = cfgmod.EXTERNAL_NAMES[name]['label']
        if self.runner is None or not self.runner.fire_external(name):
            # 주행 중이 아닐 때 쌓아 두지 않는다 (`runner.fire_external`).
            self.log('warn', '외부 신호 %s — 주행 중이 아니라 보내지 않았다' % label)
            return {'fired': False, 'name': name}
        self.log('ok', '외부 신호 %s 를 보냈다' % label)
        return {'fired': True, 'name': name}

    def update_config(self, patch):
        """부분 갱신. 들어온 키만 덮어쓴다."""
        with self.lock:
            merged = _deep_merge(self.config, patch or {})
            # 구간과 NPC 는 전용 API 로만 바꾼다. 지도에 찍은 좌표라 부분 갱신으로
            # 덮어쓰면 스냅해 둔 위치와 방위가 날아간다.
            merged['zones'] = self.config['zones']
            merged['npcs'] = self.config['npcs']
            merged['escorts'] = self.config['escorts']
            # 큐도 전용 API 로만 바꾼다. NPC 를 번호로 가리키므로 부분 갱신으로
            # 덮어쓰면 화면이 보낸 옛 번호가 지금 목록의 엉뚱한 차를 가리킨다.
            merged['cues'] = self.config['cues']
            new = cfgmod.normalize(merged)
            new['zones'] = self.config['zones']
            new['npcs'] = self.config['npcs']
            new['escorts'] = self.config['escorts']
            new['cues'] = self.config['cues']
            map_changed = new['map'] != self.config['map']
            self.config = new
            if map_changed:
                self.route = None
                self.route_cum = None
                # 맵이 바뀌면 SUSPECT 전용 경로도 뜻을 잃는다. 남겨 두면 지난
                # 맵의 좌표가 새 지도 위에 그려진다.
                self.suspect_route = None
                self.config['route'] = {'start': None, 'goal': None, 'vias': []}
                self.status = IDLE
                # 지난 맵에서 찾아 둔 NPC 길은 뜻이 없다. 열쇠에 맵 이름이
                # 들어 있어 섞이지는 않지만, 쌓아 둘 까닭도 없다.
                self._npc_paths = {}
                # **동행 차량은 비운다.** 지난 맵의 링크를 들고 있어 새 지도에서
                # 그 길을 이을 수 없고, 길 없이 남으면 시작할 때 조용히 빠진다.
                if self.config['escorts']:
                    self.log('warn', '맵이 바뀌어 동행 차량 %d 대를 지웠다'
                             % len(self.config['escorts']))
                    self.config['escorts'] = []
                self.touch_route()
        if map_changed:
            # 지난 맵의 신호 id 를 들고 있으면 새 지도 위에서 엉뚱한 것을 다시 건다.
            self.signals.reset('맵이 바뀌었다')
            self.log('info', '맵을 %s 로 바꿨다. 경로를 다시 지정할 것' % new['map'])
        return self.config_view()

    def config_view(self):
        with self.lock:
            out = dict(self.config)
            out['zones'] = self._zone_views()
            out['npcs'] = self._npc_views()
            out['escorts'] = self._escort_views()
            out['cues'] = self._cue_views()
            plans = self.config['signal_plan']
        # 발동 지점을 채우려면 지도를 읽어야 한다. **앱 락 밖에서 한다** —
        # 신호 조회 스레드가 지도를 잡고 있으면 설정 응답이 여기서 막힌다.
        out['signal_plan'] = self._signal_plan_views() if plans else []
        return out

    # ── 저장 · 불러오기 ─────────────────────────────────────
    def save_preset(self, name):
        # 붙들어 둔 신호는 설정이 아니라 신호 제어가 들고 있다 — 저장할 때 옮겨 싣는다. 싣지 않으면 신호등 카드에서
        # 고정해 둔 색이 설정에서 빠져, 불러온 뒤 교차로 주기대로 돌았다.
        holds = self.signals.holds()
        with self.lock:
            self.config['signal_holds'] = holds
            saved = self.presets.save(name, self.config)
        self.log('ok', '설정 저장 — %s%s' % (saved['name'], ' · 붙든 신호 %d개' % len(holds) if holds else ''))
        return self.presets.list()

    def _apply_signal_holds(self, replace):
        """설정의 붙든 신호를 건다. replace 면 지금 붙들기를 먼저 푼다(설정을 불러올 때).

        시뮬레이터가 없으면 걸지 않고 설정에만 둔다 — 시작할 때(`start`) 다시 부른다. 하나가 안 걸려도 나머지는 건다.
        이미 같은 색으로 붙든 신호는 다시 걸지 않는다.
        """
        with self.lock:
            holds = list(self.config.get('signal_holds') or [])
        if replace and self.signals.holding():
            self.signals.release()
        if not holds:
            return
        if self.signals._sim_of() is None:
            self.log('info', '붙든 신호 %d개 — 시뮬레이터에 붙으면 시작할 때 건다' % len(holds))
            return
        held = self.signals.view()['held']
        done = 0
        for h in holds:
            if held.get(h['id'], {}).get('color') == h['color']:
                continue
            try:
                self.signals.set(h['id'], h['color'], sibling=h['sibling'])
                done += 1
            except Exception as exc:       # noqa: BLE001 — 하나가 안 걸려도 나머지는 건다
                self.log('warn', '붙든 신호 %s 를 다시 걸지 못했다 — %s' % (h['id'], exc))
        if done:
            self.log('ok', '설정의 붙든 신호 %d개를 걸었다' % done)

    def load_preset(self, name):
        loaded = self.presets.load(name)
        with self.lock:
            self.config = loaded
            self.route = None
            self.route_cum = None
            self.suspect_route = None
            self.status = IDLE
            self.touch_route()
        self.log('ok', '설정 불러옴 — %s' % name)
        # 저장된 NPC 와 동행 차량에게 길을 다시 짚어 준다.
        self._reroute_npcs()
        self._reroute_escorts()
        route = loaded['route']
        if route.get('start') and route.get('goal'):
            try:
                vias = route.get('vias') or []
                if vias:
                    self.set_via_route([route['start']] + vias + [route['goal']])
                else:
                    self.set_route(route['start'], route['goal'])
            except MGeoError as exc:
                self.log('error', '저장된 경로를 다시 만들지 못했다: %s' % exc)
        self._apply_signal_holds(replace=True)
        return self.config_view()

    def delete_preset(self, name):
        self.presets.delete(name)
        self.log('info', '설정 삭제 — %s' % name)
        return self.presets.list()

    # ── 시나리오 실행 ───────────────────────────────────────
    def start(self, run_dir=None, extra_meta=None, allow_batch=False, place_patrol=True):
        """시나리오 하나를 시작한다. 수동 실행과 대량 수집이 같은 길을 탄다.

        **실제 시연이면 PATROL 을 순찰 경로의 출발 위치로 옮긴다**(설정 `patrol_route` · 코스 표 `start_m`) — 관제에서
        순찰을 시작할 때와 같은 자리다. 관제 연동이 부르는 시작은 `place_patrol=False` 다 — 세션 CREATED 때 이미
        옮겼고, RUNNING 인 지금 다시 옮기면 코스를 돌던 차가 튄다. 옮기는 일은 실행기가 맵을 확인한 **뒤에** 한다
        (`runner._place_patrol`) — 맵을 다시 올리면 Ego 가 새로 생겨 먼저 옮긴 것이 사라진다.

        **같은 함수를 쓰는 것이 중요하다.** 배치가 따로 기동 절차를 갖게 되면
        수동으로 확인한 것과 자동으로 모은 것이 다른 코드를 타게 된다.
        """
        with self.lock:
            # **대량 수집 쪽을 먼저 본다.** 배치가 돌 때는 상태도 RUNNING 이라
            # 순서가 바뀌면 "이미 실행 중이다" 만 나와, 무엇이 점유하고 있는지
            # 알 수 없다.
            if not allow_batch and self.batch is not None and self.batch.busy:
                raise cfgmod.ConfigError(
                    '대량 수집이 돌고 있다. 멈춘 뒤에 수동으로 시작할 것')
            if self.status in (STARTING, RUNNING):
                raise cfgmod.ConfigError('이미 실행 중이다')
            if not self.route:
                raise cfgmod.ConfigError('경로를 먼저 지정할 것')
            if self.runner is None:
                raise cfgmod.ConfigError(
                    '시뮬레이터에 붙어 있지 않다 (dry-run). 화면 확인 전용이다')
            self.status = STARTING
            self.message = ''
            cfg = self.config_view()
            route = self.route
            suspect = self.suspect_route
        self.log('info', '시나리오 시작')
        patrol_start = self._patrol_start(cfg) if place_patrol else None
        try:
            self.run_dir = self.runner.start(
                cfg, route, graph=self.graph(), suspect_route=suspect,
                run_dir=run_dir, extra_meta=extra_meta, patrol_start=patrol_start)
            with self.lock:
                self.status = RUNNING
                self.started_at = time.time()
            self.log('ok', '주행 시작' + (' — 기록 %s' % self.run_dir
                                       if self.run_dir else ''))
            # 불러올 때 시뮬레이터가 없었으면 여기서 건다. 걸려 있으면 건너뛴다 — 맵을 다시 올려 색이 덮여도 붙들기
            # 스레드가 다시 건다(`signals.reassert`).
            self._apply_signal_holds(replace=False)
        except Exception as exc:           # noqa: BLE001 — 원인을 화면에 그대로 띄운다
            with self.lock:
                self.status = FAILED
                self.message = '%s: %s' % (type(exc).__name__, exc)
            self.log('error', '시작 실패 — %s' % self.message)
            raise
        return self.state()

    def _patrol_start(self, cfg):
        """실제 시연에서 PATROL 을 놓을 자리 — 순찰 경로의 저장된 출발 위치. 없으면 None(옮기지 않는다).

        못 찾아도 시작은 막지 않는다 — 기록에 까닭을 남기고 PATROL 을 그 자리에 둔다.
        """
        code = cfg.get('patrol_route')
        if cfg.get('mode') != cfgmod.MODE_DEMO or not code:
            return None
        try:
            at = self.patrol_courses.start_for(cfg['map'], code)
        except cfgmod.ConfigError as exc:
            self.log('warn', '순찰 경로 %s 의 출발 위치를 못 읽었다 — %s. PATROL 은 그 자리에서 출발한다' % (code, exc))
            return None
        if at is None:
            self.log('warn', '순찰 경로 %s 에 출발 위치가 없다 — 순찰 루트 카드에서 찍어 저장한다. '
                     'PATROL 은 그 자리에서 출발한다' % code)
        return at

    def stop(self):
        with self.lock:
            if self.status not in (RUNNING, STARTING, FAILED):
                return self.state()
            self.status = STOPPING
        self.log('info', '시나리오 종료 요청')
        try:
            if self.runner is not None:
                self.runner.stop()
        finally:
            with self.lock:
                self.status = READY if self.route else IDLE
                self.started_at = None
        self.log('ok', '정지 완료')
        return self.state()

    def state(self):
        with self.lock:
            elapsed = (time.time() - self.started_at) if self.started_at else 0.0
            out = {
                'status': self.status,
                'message': self.message,
                'elapsed': round(elapsed, 1),
                'connected': self.runner is not None,
                'run_dir': self.run_dir,
                # 화면이 경로를 다시 받을지 판단하는 유일한 근거다. 대량 수집은
                # run 마다 이 값을 올린다 (`runtime/batch.py` 가 경로를 갈아끼운다).
                'route_rev': self.route_rev,
                'events': list(self.events)[:60],
                'vehicles': None,
                'active_zone': None,
                'batch': None if self.batch is None else self.batch.state(),
            }
        # 앱 락 **밖에서** 채운다. 신호 조회 스레드가 지도를 읽느라 앱 락을 기다리는
        # 동안 상태 응답이 여기서 막히면 화면이 통째로 멎는다.
        out['signals'] = self.signals.view()
        out['link'] = self.control_link.view()
        # 판단 상태는 시뮬레이터 없이도 들어온다 — 실행기가 없어도 카드를 채운다(참값 · 힌트만 빈다).
        out['tracking'] = self._tracking_view({})
        if self.runner is not None:
            try:
                live = self.runner.snapshot()
            except Exception as exc:       # noqa: BLE001 — 화면이 죽으면 안 된다
                live = {'error': '%s: %s' % (type(exc).__name__, exc)}
            out.update(live or {})
            out['tracking'] = self._tracking_view(live or {})
            # 주행 루프가 스스로 끝났으면(경로 끝·이탈·실패) 화면 상태도 내린다.
            # 안 그러면 끝난 뒤에도 RUNNING 으로 남아 다시 시작할 수 없다.
            if getattr(self.runner, 'finished', False) and self.status == RUNNING:
                self._finish()
                out['status'] = self.status
        return out

    def _tracking_view(self, live):
        """추적 카드 — 판단 상태에 실행기의 참값 · 보낸 힌트 · 추적 큐 상태를 합친다."""
        vehicles = live.get('vehicles') or {}
        states = {c.get('index'): c for c in (live.get('cue_state') or [])}
        cues = []
        for index, cue in enumerate(self.config.get('cues') or []):
            if cue['action'] != 'TRACK_SUSPECT' and cue['action'] not in cfgmod.CUE_AI_STAGES:
                continue
            st = states.get(index) or {}
            when = cfgmod.CUE_TRIGGERS[cue['trigger']]['label']
            if cue['trigger'] == 'AFTER_ZONE':
                when = '%s 을 빠져나온 뒤' % self.zone_label(cue['zone'])
            if cue['delay_sec']:
                when += ' %.1f초' % cue['delay_sec']
            cues.append({'index': index, 'label': when, 'state': st.get('state') or 'ARMED',
                         'remain': st.get('remain'), 'action': cue['action'],
                         'action_label': cfgmod.CUE_ACTIONS[cue['action']]['label']})
        last_hint = getattr(self.runner, 'last_hint', None)
        out = self.tracking.view(vehicles.get('suspect'), vehicles.get('patrol'), last_hint, cues)
        demo_view = getattr(self.runner, 'demo_view', None)
        out['demo'] = demo_view() if demo_view is not None else None
        return out

    def track_now(self):
        """관리 페이지 「지금 SUSPECT 추적」 — 구간과 상관없이 힌트를 한 번 보낸다. 리허설 · 트리거가 빗나갔을 때."""
        if self.runner is None or not self.runner.track_now():
            self.log('warn', 'SUSPECT 추적 — 주행 중이 아니라 보내지 않았다')
            return {'sent': False}
        self.log('ok', 'SUSPECT 추적 지시 — 다음 틱에 판단 노드로 보낸다')
        return {'sent': True}

    def ai_stage(self, stage):
        """추적 카드 「AI 의심 · 확정」 — 모의 AI 단계를 구간과 상관없이 올린다. 리허설 · 트리거가 빗나갔을 때."""
        stage = str(stage or '')
        if stage not in cfgmod.CUE_AI_STAGES.values():
            raise cfgmod.ConfigError('모르는 AI 단계다: %r' % (stage,))
        label = '의심' if stage == 'SUSPECT' else '확정'
        ai_stage_now = getattr(self.runner, 'ai_stage_now', None)
        if ai_stage_now is None or not ai_stage_now(stage):
            self.log('warn', 'AI %s — 주행 중이 아니거나 모의 AI 가 꺼져 있다(demo_monitor:=true)' % label)
            return {'sent': False}
        self.log('ok', 'AI %s 지시 — 다음 틱에 올린다' % label)
        return {'sent': True}

    def _finish(self):
        with self.lock:
            self.status = READY if self.route else IDLE
            self.started_at = None
        self.log('ok', '주행이 끝났다')


def _seat_on_route(spec, route):
    """찍은 점들을 **경로가 앉힌 자리로** 바꾸고 밟을 링크를 넣는다.

    스냅 결과가 두 벌 있으면(클릭 좌표 하나, 경로 위 좌표 하나) 차는 한쪽에
    서고 길은 다른 쪽에서 시작한다. 방위도 경로에서 가져와야 차가 제 길을 보고
    선다 — 안 그러면 출발하자마자 길로 붙느라 한 번 휘청인다.

    NPC 와 동행 차량이 같이 쓴다 (`_route_npc` · `_route_escort`). 둘이 따로
    적으면 한쪽만 고쳐져 **같은 자리에 찍은 두 차가 다른 데 선다.**
    """
    spec['route_links'] = list(route['link_path'])
    spec['start'] = [round(v, 2) for v in route['start']['position']]
    spec['heading'] = round(route['start']['heading'], 2)
    spec['link'] = route['start']['link']
    spec['goal'] = [round(v, 2) for v in route['goal']['position']]
    spec['vias'] = [[round(c, 2) for c in v['position']]
                    for v in (route.get('vias') or [])]
    return spec


def _deep_merge(base, patch):
    """부분 갱신 — 들어온 키만 덮어쓴다.

    **`None` 은 "바꾸지 말라" 로 읽는다.** 그대로 덮어쓰면 뒤이은 `normalize` 가
    빈 값을 공장 기본값으로 채워, 사용자가 방금 바꾼 설정이 조용히 되돌아간다
    (실측 — 모드를 DEMO 로 바꾼 뒤 `{"mode": null}` 을 보내면 COLLECT 가 됐다).
    값을 지우는 일은 전용 API(`/api/route/clear` 등)로만 한다.
    """
    out = dict(base)
    for key, value in (patch or {}).items():
        if value is None:
            continue
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = value
    return out
