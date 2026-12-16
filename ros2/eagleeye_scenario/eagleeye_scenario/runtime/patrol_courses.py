# -*- coding: utf-8 -*-
"""PATROL 순찰 루트 편집기 — 찍은 점 → 링크 chain → 판단 노드 · 코스 표 (S15P21A205-136).

관제는 순찰 시작 명령에 경로 번호(`route_code`)만 싣고, 그 번호의 실제 코스는 판단 노드의 **코스 표**가
든다(`eagleeye_decision/course_table.py`). 이 모듈은 그 코스를 관리 페이지에서 짠다.

    찍은 점 ──build──▶ 링크 chain ──send──▶ /scenario/patrol_route   (달리는 판단에 바로 — 시험)
                                  └─save──▶ courses_<map>.yaml       (코스 표 파일 — 확정)

**받는 쪽이 계약이다.** 판단 노드가 받는 형식과 거부 규칙은 `eagleeye_decision/panel_route.py` 에 있고,
여기서는 그 모듈의 `to_course` 를 **그대로 불러** 보내기 전에 거른다. 같은 규칙을 두 곳에 적으면 조용히
갈라진다. 그래서 링크 맵도 판단과 같은 `eagleeye_common.route.LinkMap` 을 쓴다 — 관리 페이지의 `LinkGraph`
는 차선 변경 간선이 있어 판단이 받지 않는 chain 을 만든다(panel_route 머리말).

**보내기와 저장을 나눈다.** 판단은 받은 경로를 메모리에만 올린다(`CourseTable.add`) — 재기동하면 파일의
코스로 돌아간다. 그래서 발행은 TRANSIENT_LOCAL 로 하고(늦게 뜬 판단도 받는다), 확정한 코스는 파일에 적는다.
파일은 **소스 트리의** `ros2/eagleeye_decision/config/` 다 — git 에 남아 리뷰되고, `export_courses.py` 가
같은 파일을 읽어 관제 미리보기 SQL 을 낸다. 판단이 파일을 다시 읽으려면 `--symlink-install` 빌드 뒤
판단을 재기동한다.

**같은 번호는 덮기 전에 묻는다.** 판단은 지금 도는 번호의 경로가 오면 곧바로 새 chain 으로 갈아탄다
(decision_node `_panel_step`). 표에 있는 번호거나 이번에 보낸 적 있는 번호면 `CourseExists` 를 내고,
화면이 한 번 더 확인받은 뒤 `overwrite` 로 다시 보낸다.

**출발 위치**(`start_m`) — 코스마다 PATROL 이 출발할 자리를 chain 을 따라 잰 거리(m)로 적는다. 좌표가 아니라
거리라 맵이 갱신돼도 chain 과 함께 간다. 판단의 코스 표 로더는 모르는 키를 무시하므로 판단에는 영향이 없다 —
이 값은 관리 페이지가 차를 옮길 때만 쓴다(`place` · 관제 연동이 세션 CREATED 때 `place_code`). 전에는 PATROL 이
MORAI 가 둔 자리에서 출발했다(판단이 그 자리에서 코스로 올라탄다).

YAML 을 통째로 다시 쓰지 않는다. 표 파일에는 코스마다 실측 메모가 주석으로 달려 있어, 파서로 읽고 덤프하면
주석이 전부 사라진다. 그 번호의 블록만 글자 단위로 갈아끼운다(`upsert_block` · `remove_block`).
"""
from __future__ import annotations

import datetime
import importlib
import io
import json
import math
import os
import re
import sys
import threading

from . import config as cfgmod

# 코스 표 파일이 있는 곳을 바꾼다. 비우면 소스 트리의 eagleeye_decision/config 를 찾는다.
ENV_COURSES_DIR = 'EAGLEEYE_COURSES_DIR'

# 한 번 클릭에서 볼 링크 후보 수와 거리. 왕복 차로의 반대편 · 진출 링크가 섞이므로 하나만 보면 안 된다
# (`LinkGraph.nearest_links` 설명). 이어지는 조합은 아래 경로 탐색이 고른다.
CLICK_CANDIDATES = 6
CLICK_MAX_M = 30.0
# 찍은 두 점 사이를 잇는 길의 링크 수 상한. 판단이 받을 때 메우는 틈(panel_route.BRIDGE_MAX_LINKS=6)보다
# 넉넉하다 — 사람은 교차로마다 찍지 않는다. 여기서 이미 메워 보내므로 판단 쪽 틈 메움은 쓰일 일이 없다.
LEG_MAX_LINKS = 40
# 찍은 점에서 후보 링크까지 1 m 떨어질 때마다 길이에 얹는 벌점(m). 길이만 보면 **나란한 같은 방향 차로**를
# 구분하지 못한다 — 둘 다 이어지고 길이도 거의 같아서, 찍은 차로 옆 차로가 뽑혔다(상암 ROUTE_A 첫 링크
# A219AS318204 를 찍었는데 A219AS318203). 차로 폭 3.5 m 면 70 m 차이라 찍은 차로가 이긴다. 다른 차로로
# 돌아가야만 이어지면(수백 m) 그쪽이 이긴다.
SNAP_PENALTY = 20.0
# 차선 변경 연결 링크 하나마다 얹는 벌점(m). 상암은 그 링크가 전체의 45%라 링크 수로 가장 짧은 길(path_to)이
# 같은 차로를 두고 옆 차로로 건너갔다 오는 길이 된다 — 순찰차가 괜히 차선을 바꾼다(ROUTE_A 를 따라 찍었는데
# 80 링크 중 14 링크가 갈렸다). 같은 차로로 이어지면 그쪽을, 차선을 바꿔야만 이어지면 바꾸는 길을 고른다.
LANE_CHANGE_PENALTY = 50.0
# 지도에 그릴 점 간격(m). 주행용 0.5 m 는 화면에 너무 많다.
VIEW_SPACING = 2.0
# 출발 위치를 잴 점 간격(m) — 판단 · 제어가 코스를 만드는 간격과 같다(route.DEFAULT_SPACING).
START_SPACING = 0.5
# 출발 위치가 직선인지 볼 앞뒤 거리(m)와 허용 꺾임(도). 커브 한가운데에 놓으면 옮긴 직후 물리가 초기화된
# 상태에서 이미 돌고 있어 지그재그로 나간다(eagleeye_morai_io/scripts/place_on_route.py 설명). 막지는 않고 알린다.
STRAIGHT_WINDOW_M = 10.0
STRAIGHT_MAX_DEG = 8.0
# 옮길 때 지면 위로 띄울 높이(m). 현재 차 높이를 쓰고, 모르면 이 값이다.
PLACE_Z = 0.5

# route_code 에 쓸 수 있는 글자. 관제 patrol_routes.route_code 의 모양(ROUTE_A)과 YAML 키로 안전한 것.
CODE_RE = re.compile(r'^[A-Z0-9][A-Z0-9_-]{0,49}$')


class CourseExists(cfgmod.ConfigError):
    """같은 번호가 이미 있다 — 화면이 확인받고 `overwrite` 로 다시 보낸다."""

    def __init__(self, code, where):
        super().__init__('%s 가 이미 %s — 덮어쓰려면 한 번 더 확인한다' % (code, where))
        self.code = code


# ── 판단 패키지 불러오기 ─────────────────────────────────────
def _ros2_root():
    """eagleeye_decision · eagleeye_common 소스 폴더를 담은 ros2 디렉터리. 없으면 None.

    **realpath 로 시작한다** — `--symlink-install` 이면 설치 트리의 파일이 소스를 가리키는 링크다
    (`paths.find_upwards` 설명). 설치만 된 환경(심볼릭 링크 없음)에서는 None 이고, 그때는 패키지가
    설치 경로에서 그냥 import 된다.
    """
    from ..paths import ancestors
    for d in ancestors(os.path.realpath(__file__)):
        if os.path.isdir(os.path.join(d, 'eagleeye_decision', 'eagleeye_decision')):
            return d
    return None


def _import(name):
    """판단 · 공통 패키지 모듈. ROS 환경이면 설치된 것을, 아니면 소스 트리의 것을 쓴다.

    dry-run 과 시험은 colcon 환경 없이 돈다. 그때 `export_courses.py` 처럼 형제 소스 폴더를 경로에 넣는다.
    """
    try:
        return importlib.import_module(name)
    except ImportError:
        root = _ros2_root()
        if root is None:
            raise
        for pkg in ('eagleeye_common', 'eagleeye_decision'):
            path = os.path.join(root, pkg)
            if path not in sys.path:
                sys.path.insert(0, path)
        return importlib.import_module(name)


def default_courses_dir():
    """코스 표 파일 폴더. 환경변수 → 소스 트리 eagleeye_decision/config. 못 찾으면 None."""
    env = os.environ.get(ENV_COURSES_DIR)
    if env:
        return env
    root = _ros2_root()
    if root is None:
        return None
    path = os.path.join(root, 'eagleeye_decision', 'config')
    return path if os.path.isdir(path) else None


# ── 코스 표 YAML 블록 편집 — 파서 없이 글자로 ─────────────────
def _key_of(line):
    """`  ROUTE_A:` 모양이면 'ROUTE_A'. 코스 블록의 머리 줄이 아니면 None."""
    m = re.match(r'^  ([^\s#][^:]*):\s*(#.*)?$', line)
    return m.group(1).strip().upper() if m else None


def _block_span(lines, code):
    """courses 아래에서 code 블록이 차지하는 줄 범위 (start, end). 없으면 None.

    블록은 머리 줄부터 **들여쓰기 2칸 이하의 다음 글 줄** 앞까지다. 사이의 빈 줄 · 더 깊은 주석은 블록에
    든다. 블록 뒤에 딸린 빈 줄은 다음 블록과의 간격이라 남긴다.
    """
    start = next((i for i, ln in enumerate(lines) if _key_of(ln) == code), None)
    if start is None:
        return None
    end = len(lines)
    for i in range(start + 1, len(lines)):
        ln = lines[i]
        if ln.strip() and len(ln) - len(ln.lstrip(' ')) <= 2:
            end = i
            break
    while end - 1 > start and not lines[end - 1].strip():
        end -= 1
    return start, end


def _block_lines(code, name, chain, note, start_m=None):
    # 이름은 JSON 문자열로 적는다 — JSON 문자열은 YAML 의 큰따옴표 스칼라다. ':' · '#' 가 들어도 안전하다.
    out = ['  %s:' % code, '    name: %s' % json.dumps(name, ensure_ascii=False)]
    if start_m is not None:
        out.append('    start_m: %.1f' % float(start_m))
    if note:
        out.append('    # %s' % note)
    out.append('    chain:')
    out.extend('      - %s' % lid for lid in chain)
    return out


def _split(text):
    newline = '\r\n' if '\r\n' in text else '\n'
    lines = text.replace('\r\n', '\n').split('\n')
    if lines and lines[-1] == '':
        lines.pop()
    return lines, newline


def _join(lines, newline):
    return newline.join(lines) + newline


def new_table_text(map_name):
    """빈 코스 표. 머리 주석은 판단 패키지의 상암 표와 같은 뜻으로 적는다."""
    return _join([
        '# %s 순찰 코스 표 — 관제 순찰 경로 번호(route_code) → 우리가 실제로 도는 코스(링크 chain).' % map_name,
        '#',
        '# 관리 페이지 PATROL 루트 편집기가 만들었다(eagleeye_scenario/runtime/patrol_courses.py).',
        '# chain 은 **순환**이어야 한다(마지막 링크 끝 → 첫 링크 시작). 판단이 LinkMap 으로 확인한다.',
        'map_name: %s' % map_name,
        'courses:',
    ], '\n')


def upsert_block(text, map_name, code, name, chain, note='', start_m=None):
    """코스 표 글에 code 블록을 넣거나 갈아끼운 글. 다른 줄은 글자 그대로 둔다."""
    if not text.strip():
        text = new_table_text(map_name)
    lines, newline = _split(text)
    top = next((i for i, ln in enumerate(lines) if re.match(r'^courses:\s*(#.*)?$', ln)), None)
    if top is None:
        raise cfgmod.ConfigError('코스 표에 courses: 줄이 없다 — 파일을 손으로 고쳐야 한다')
    if re.search(r'^courses:\s*\{\s*\}', '\n'.join(lines), re.M):
        raise cfgmod.ConfigError('코스 표가 courses: {} 모양이다 — 블록 모양으로 바꿔야 한다')
    block = _block_lines(code, name, chain, note, start_m)
    span = _block_span(lines, code)
    if span is not None:
        lines[span[0]:span[1]] = block
    else:
        # 마지막 코스 블록 뒤(courses 아래 글 줄의 끝)에 붙인다.
        end = top + 1
        for i in range(top + 1, len(lines)):
            ln = lines[i]
            if ln.strip() and not ln.startswith(' '):
                break
            if ln.strip():
                end = i + 1
        lines[end:end] = block
    return _join(lines, newline)


def remove_block(text, code):
    """code 블록을 뺀 글. 없으면 ConfigError."""
    lines, newline = _split(text)
    span = _block_span(lines, code)
    if span is None:
        raise cfgmod.ConfigError('코스 표에 %s 가 없다' % code)
    del lines[span[0]:span[1]]
    return _join(lines, newline)


# ── 편집기 ──────────────────────────────────────────────────
class PatrolCourses:
    """관리 페이지의 PATROL 루트 편집기 뒤편. ROS 없이 돈다 — 발행은 `publisher` 로 주입한다.

    `graph(map_name)` 은 관리 페이지의 `LinkGraph` 다. 클릭 좌표 → 링크 후보(격자 색인)만 여기서 빌리고,
    이어짐 · 순환 · 꺾임은 판단과 같은 `LinkMap` 으로 본다.
    """

    def __init__(self, graph, log, courses_dir=None):
        self.graph = graph
        self.log = log
        self.courses_dir = courses_dir or default_courses_dir()
        # 발행 함수 — 글 하나를 받는다. scenario_node 가 넣는다. None 이면 보낼 수 없다(dry-run).
        self.publisher = None
        self.lock = threading.RLock()
        self._maps = {}
        # 이번 기동에 보낸 번호 → 이름. 판단의 표는 메모리라 여기서만 안다 — 덮기 확인에 쓴다.
        self.sent = {}
        # PATROL 을 옮기는 함수 — (x, y) · 방향(도)을 받아 한 줄 설명을 돌려준다. 앱이 넣는다(시뮬레이터가 있어야 한다).
        self.mover = None

    # ── 도구 ──
    def link_map(self, map_name):
        with self.lock:
            if map_name not in self._maps:
                route = _import('eagleeye_common.route')
                base = os.path.dirname(self.graph(map_name).dir)
                self._maps[map_name] = route.LinkMap(map_name, base)
            return self._maps[map_name]

    def table_path(self, map_name):
        if not self.courses_dir:
            return None
        return os.path.join(self.courses_dir, 'courses_%s.yaml' % map_name)

    def _table(self, map_name):
        path = self.table_path(map_name)
        table = _import('eagleeye_decision.course_table')
        if path is None:
            return table.CourseTable(map_name)
        try:
            return table.CourseTable.load(path, map_name)
        except ValueError as exc:
            raise cfgmod.ConfigError('코스 표를 읽을 수 없다 — %s' % exc)

    @staticmethod
    def _code(raw):
        code = str(raw or '').strip().upper()
        if not CODE_RE.match(code):
            raise cfgmod.ConfigError(
                '경로 번호는 영문 대문자 · 숫자 · _ · - 로 50자까지다 (예: ROUTE_A): %r' % (raw or ''))
        return code

    def _view(self, map_name, chain, notes=(), code='', name='', start=None):
        lm = self.link_map(map_name)
        from ..mgeo.render import thin_points
        points = [[round(x, 2), round(y, 2)] for x, y in lm.to_points(chain, VIEW_SPACING, closed=True)]
        if points:
            points.append(points[0])       # 순환이라 끝을 처음에 붙여 선을 닫는다
        turn, _a, _b = lm.worst_turn(chain, True)
        return {
            'map_name': map_name,
            'route_code': code,
            'name': name,
            'chain': list(chain),
            'links': len(chain),
            'meters': round(sum(lm.length(x) for x in chain), 1),
            'max_turn_deg': round(turn, 1),
            'points': thin_points(points),
            'notes': list(notes),
            'start': start,
        }

    # ── 출발 위치 ──
    def _starts(self, map_name):
        """코스 표의 출발 위치 {번호: start_m}. 판단의 로더(Course)는 이 키를 버리므로 파일을 따로 읽는다."""
        path = self.table_path(map_name)
        if not path or not os.path.isfile(path):
            return {}
        import yaml
        with io.open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        out = {}
        for code, body in ((data or {}).get('courses') or {}).items():
            if isinstance(body, dict) and isinstance(body.get('start_m'), (int, float)):
                out[str(code).strip().upper()] = float(body['start_m'])
        return out

    def start_at(self, map_name, chain, start_m=None, xy=None):
        """코스 위 출발 위치 — 거리(`start_m`)로 주거나 찍은 점(`xy`)을 코스에 붙여서.

        → {start_m, position, heading_deg, turn_deg, straight}. 방향은 코스 진행 방향이라 판단이 옮긴 차를
        곧바로 그 코스로 잡는다.
        """
        lm = self.link_map(map_name)
        pts = lm.to_points(chain, START_SPACING, closed=True)
        if len(pts) < 3:
            raise cfgmod.ConfigError('코스가 너무 짧다')
        n = len(pts)
        if xy is not None:
            x, y = float(xy[0]), float(xy[1])
            i = min(range(n), key=lambda k: (pts[k][0] - x) ** 2 + (pts[k][1] - y) ** 2)
            off = math.hypot(pts[i][0] - x, pts[i][1] - y)
            if off > 30.0:
                raise cfgmod.ConfigError('찍은 곳이 코스에서 %.0f m 떨어져 있다 — 코스 선 위를 찍는다' % off)
        else:
            s = float(start_m or 0.0)
            total = (n - 1) * START_SPACING
            if not 0.0 <= s <= total:
                raise cfgmod.ConfigError('출발 위치 %.0f m 가 코스 길이 %.0f m 밖이다' % (s, total))
            i = min(n - 1, int(round(s / START_SPACING)))
        w = max(1, int(round(STRAIGHT_WINDOW_M / START_SPACING)))

        def heading(a, b):
            pa, pb = pts[a % n], pts[b % n]
            return math.degrees(math.atan2(pb[1] - pa[1], pb[0] - pa[0]))

        here = heading(i, i + 4)
        turn = abs((heading(i, i + w) - heading(i - w, i) + 180.0) % 360.0 - 180.0)
        return {
            'start_m': round(i * START_SPACING, 1),
            'position': [round(pts[i][0], 2), round(pts[i][1], 2)],
            'heading_deg': round(here, 1),
            'turn_deg': round(turn, 1),
            'straight': turn <= STRAIGHT_MAX_DEG,
        }

    def pick_start(self, map_name, raw):
        """화면에서 찍은 점 → 그 코스의 출발 위치. 아무 데도 남기지 않는다 — 저장할 때 코스와 함께 적힌다."""
        chain = raw.get('chain')
        point = raw.get('point')
        if not isinstance(chain, list) or not chain:
            raise cfgmod.ConfigError('코스가 없다 — 먼저 코스를 짜거나 불러온다')
        if not isinstance(point, list) or len(point) < 2:
            raise cfgmod.ConfigError('좌표가 필요하다')
        return self.start_at(map_name, chain, xy=point)

    def place(self, map_name, raw):
        """PATROL 을 출발 위치로 지금 옮긴다 — 화면의 `PATROL 을 출발 위치로`. 코스는 chain 이나 번호로 준다."""
        chain, start_m = raw.get('chain'), raw.get('start_m')
        if raw.get('route_code') and not chain:
            code = self._code(raw.get('route_code'))
            course = self._table(map_name).get(code)
            if course is None:
                raise cfgmod.ConfigError('코스 표에 %s 가 없다' % code)
            chain, start_m = course.chain, self._starts(map_name).get(code)
        if not isinstance(chain, list) or not chain:
            raise cfgmod.ConfigError('코스가 없다 — 먼저 코스를 짜거나 불러온다')
        if start_m is None:
            raise cfgmod.ConfigError('출발 위치가 없다 — `출발 위치 찍기` 로 코스 위를 찍는다')
        return self._move(map_name, chain, start_m, 'PATROL 을 출발 위치로 옮겼다')

    def start_for(self, map_name, code):
        """그 번호의 저장된 출발 위치(`start_at` 모양). 코스나 출발 위치가 없으면 None."""
        code = str(code or '').strip().upper()
        course = self._table(map_name).get(code) if code else None
        start_m = self._starts(map_name).get(code) if course is not None else None
        if course is None or start_m is None:
            return None
        return dict(self.start_at(map_name, course.chain, start_m=start_m), route_code=code)

    def place_code(self, map_name, code):
        """관제 연동이 부른다 — 그 번호의 저장된 출발 위치로 옮긴다. 출발 위치가 없으면 None(옮기지 않는다)."""
        at = self.start_for(map_name, code)
        if at is None:
            return None
        course = self._table(map_name).get(at['route_code'])
        return self._move(map_name, course.chain, at['start_m'],
                          '순찰 경로 %s 의 출발 위치로 PATROL 을 옮겼다' % at['route_code'])

    def _move(self, map_name, chain, start_m, what):
        if self.mover is None:
            raise cfgmod.ConfigError('시뮬레이터에 붙어 있지 않다 — 차를 옮길 수 없다')
        at = self.start_at(map_name, chain, start_m=start_m)
        done = self.mover(at['position'], at['heading_deg'])
        warn = '' if at['straight'] else ' — 커브(%.0f°)라 지그재그로 나갈 수 있다' % at['turn_deg']
        self.log('ok' if at['straight'] else 'warn', '%s — %.0f m 지점 (%.1f, %.1f) %.0f°%s%s' % (
            what, at['start_m'], at['position'][0], at['position'][1], at['heading_deg'],
            ' · %s' % done if done else '', warn))
        return dict(at, moved=True)

    # ── 찍은 점 → chain ──
    def build(self, map_name, marks):
        """찍은 점(달리는 순서, **둘 이상**) → 판단이 받을 순환 chain 과 그림. 경유 경로와 같은 조작이다.

        점마다 링크 후보를 두고, 이어지는 조합 가운데 **가장 짧게 이어지는 것**을 고른다(아래 `_link_path`).
        마지막 점에서 첫 점으로 돌아오는 길은 판단 규칙(`panel_route.to_course`)이 붙여 순환으로 닫는다.

        **점 하나로는 짜지 않는다.** 전에는 그 자리 링크에서 순환을 찾았는데(`find_loop`) 상암에서는 탐색 상한에
        걸려 하나도 못 찾는 링크가 있었고(2026-09-26 A219AS319158 — 30만 번에서 끊김), 그러면 첫 점이 버려져
        더 찍을 수도 없었다. 순찰 코스는 사람이 달릴 길을 찍어 정한다.
        """
        marks = [list(map(float, m[:2])) for m in (marks or [])]
        if len(marks) < 2:
            raise cfgmod.ConfigError('점을 두 개 이상 찍어야 한다 — 달릴 순서대로 찍으면 마지막 점에서 첫 점으로 닫는다')
        lm = self.link_map(map_name)
        links = self._link_path(map_name, marks, lm)
        course, notes = self._check(map_name, 'DRAFT', '', links)
        return self._view(map_name, course.chain, notes)

    def _candidates(self, map_name, xy, lm, index):
        found = [(lid, d) for lid, _i, d in self.graph(map_name).nearest_links(
            xy[0], xy[1], k=CLICK_CANDIDATES, max_distance=CLICK_MAX_M) if lid in lm.L]
        if not found:
            raise cfgmod.ConfigError('%d번째 점 근처 %.0f m 안에 도로가 없다' % (index + 1, CLICK_MAX_M))
        return found

    def _link_path(self, map_name, marks, lm):
        """점마다 링크 후보 → 이어지는 링크 목록. 점 사이는 LinkMap.path_to 로 메운다.

        후보를 점마다 하나씩 먼저 고르면 첫 점에서 반대 차로를 물었을 때 뒤가 통째로 막힌다. 그래서 점 단위로
        **지금까지의 가장 짧은 길**을 후보마다 들고 간다(점 수 × 후보² 번의 탐색 — 점 20개면 720 번).
        길이에는 찍은 점에서 떨어진 만큼(`SNAP_PENALTY`), 차선 변경 링크마다(`LANE_CHANGE_PENALTY`) 벌점을 얹는다.
        """
        links = self.graph(map_name).links

        def cost_of(lid):
            return lm.length(lid) + (LANE_CHANGE_PENALTY if links.get(lid, {}).get('is_lane_change') else 0.0)

        first = self._candidates(map_name, marks[0], lm, 0)
        best = {lid: (d * SNAP_PENALTY + cost_of(lid) - lm.length(lid), [lid])     # 후보 → (비용, 여기까지 링크)
                for lid, d in first}
        for index in range(1, len(marks)):
            nxt = {}
            for cand, snap in self._candidates(map_name, marks[index], lm, index):
                for prev, (meters, path) in best.items():
                    leg = lm.path_to(prev, cand, max_links=LEG_MAX_LINKS)
                    if leg is None:
                        continue
                    cost = meters + sum(cost_of(x) for x in leg[1:]) + snap * SNAP_PENALTY
                    if cand not in nxt or cost < nxt[cand][0]:
                        nxt[cand] = (cost, path + leg[1:])
            if not nxt:
                raise cfgmod.ConfigError(
                    '%d번째 점으로 가는 길이 없다 — 진행 방향이 반대인 차로를 찍었거나, 옆 차로로 건너뛰는 '
                    '차선 변경이다(순찰 코스는 차선 변경 없이 짠다)' % (index + 1))
            best = nxt
        return min(best.values(), key=lambda t: t[0])[1]

    def _check(self, map_name, code, name, links):
        """판단이 받을 때와 같은 규칙으로 거른다 → (Course, 메모). 못 쓰면 ConfigError(판단이 댈 이유)."""
        panel = _import('eagleeye_decision.panel_route')
        route = panel.PanelRoute(code, name or code, map_name, list(links))
        try:
            return panel.to_course(route, self.link_map(map_name), map_name)
        except ValueError as exc:
            raise cfgmod.ConfigError('판단이 받지 않는 코스다 — %s' % exc)

    # ── 보내기 · 저장 ──
    def _ready(self, map_name, raw):
        code = self._code(raw.get('route_code'))
        name = str(raw.get('name') or '').strip() or code
        chain = raw.get('chain')
        if not isinstance(chain, list) or not chain or not all(isinstance(x, str) and x for x in chain):
            raise cfgmod.ConfigError('보낼 코스가 없다 — 지도에서 먼저 코스를 짠다')
        course, _notes = self._check(map_name, code, name, chain)
        return code, name, course

    def send(self, map_name, raw):
        """코스를 판단 노드에 보낸다 — 판단이 표에 올리고, 지금 도는 번호면 바로 갈아탄다."""
        code, name, course = self._ready(map_name, raw)
        if self.publisher is None:
            raise cfgmod.ConfigError('ROS 없이 떠 있어 판단에 보낼 수 없다 — scenario_node 로 띄운다')
        if not raw.get('overwrite'):
            if code in self.sent:
                raise CourseExists(code, '이번에 보낸 번호다')
            if self._table(map_name).get(code) is not None:
                raise CourseExists(code, '코스 표에 있다')
        body = json.dumps({'route_code': code, 'name': name, 'map_name': map_name,
                           'link_path': course.chain}, ensure_ascii=False)
        self.publisher(body)
        with self.lock:
            self.sent[code] = name
        self.log('info', '순찰 루트 %s (%s) 를 판단에 보냈다 — 링크 %d' % (code, name, len(course.chain)))
        return {'sent': code, 'courses': self.list(map_name)['courses']}

    def save(self, map_name, raw):
        """코스를 코스 표 파일에 적는다. 판단은 재기동할 때 읽는다."""
        code, name, course = self._ready(map_name, raw)
        path = self.table_path(map_name)
        if path is None:
            raise cfgmod.ConfigError(
                '코스 표 폴더를 못 찾았다 — 소스 트리에서 띄우거나 %s 로 지정한다' % ENV_COURSES_DIR)
        if not raw.get('overwrite') and self._table(map_name).get(code) is not None:
            raise CourseExists(code, '코스 표에 있다')
        start_m = raw.get('start_m')
        if start_m is not None:
            start_m = self.start_at(map_name, course.chain, start_m=start_m)['start_m']
        lm = self.link_map(map_name)
        note = '관리 페이지 저장 %s · 링크 %d · %.0f m' % (
            datetime.datetime.now().strftime('%Y-%m-%d %H:%M'), len(course.chain),
            sum(lm.length(x) for x in course.chain))
        with self.lock:
            text = _read(path)
            _write(path, upsert_block(text, map_name, code, name, course.chain, note, start_m))
            # 다시 읽어 판단이 읽을 수 있는지 본다. 못 읽으면 되돌린다 — 판단이 기동에서 죽는다.
            try:
                self._table(map_name)
            except cfgmod.ConfigError:
                if text:
                    _write(path, text)
                else:
                    os.remove(path)
                raise
        self.log('info', '순찰 루트 %s (%s) 를 코스 표에 적었다 — %s' % (code, name, os.path.basename(path)))
        return {'saved': code, 'courses': self.list(map_name)['courses']}

    # ── 목록 ──
    def list(self, map_name):
        path = self.table_path(map_name)
        table = self._table(map_name)
        starts = self._starts(map_name)
        courses = []
        for code in table.codes():
            c = table.get(code)
            courses.append({'route_code': c.code, 'name': c.name, 'links': len(c.chain),
                            'sent': c.code in self.sent, 'start_m': starts.get(c.code)})
        return {
            'map_name': map_name,
            'file': path,
            'file_exists': bool(path and os.path.isfile(path)),
            'can_send': self.publisher is not None,
            'can_save': path is not None,
            'can_place': self.mover is not None,
            'courses': courses,
            'sent_only': sorted(set(self.sent) - set(table.codes())),
        }

    def load(self, map_name, raw):
        code = self._code(raw.get('route_code'))
        course = self._table(map_name).get(code)
        if course is None:
            raise cfgmod.ConfigError('코스 표에 %s 가 없다' % code)
        bad = self._table(map_name).check(self.link_map(map_name)).get(code)
        notes = ['이 맵에서 쓸 수 없는 코스다 — %s' % bad] if bad else []
        start_m = self._starts(map_name).get(code)
        start = None
        if start_m is not None and not bad:
            try:
                start = self.start_at(map_name, course.chain, start_m=start_m)
            except cfgmod.ConfigError as exc:
                notes.append('저장된 출발 위치를 못 쓴다 — %s' % exc)
        return self._view(map_name, course.chain, notes, code=course.code, name=course.name, start=start)

    def delete(self, map_name, raw):
        code = self._code(raw.get('route_code'))
        path = self.table_path(map_name)
        if path is None or not os.path.isfile(path):
            raise cfgmod.ConfigError('코스 표 파일이 없다')
        with self.lock:
            _write(path, remove_block(_read(path), code))
        self.log('info', '순찰 루트 %s 를 코스 표에서 지웠다 — 판단은 재기동 전까지 들고 있다' % code)
        return {'deleted': code, 'courses': self.list(map_name)['courses']}


def _read(path):
    if not os.path.isfile(path):
        return ''
    with io.open(path, encoding='utf-8', newline='') as f:
        return f.read()


def _write(path, text):
    """반쯤 쓴 파일이 남지 않게 옆에 쓰고 바꿔 끼운다."""
    tmp = path + '.tmp'
    with io.open(tmp, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    os.replace(tmp, path)
