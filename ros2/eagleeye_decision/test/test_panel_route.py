# -*- coding: utf-8 -*-
"""관리 패널이 짠 순찰 경로를 받는다 — `panel_route` 가 계약이다(보내는 쪽이 여기에 맞춘다).

볼 것: 형식 읽기 · 이어지지 않는 이음매 메우기 · 순환으로 닫기 · 받지 않는 경로(차선 변경 · 다른 맵 · 없는 링크 ·
닫을 수 없음 · 반대 차선 이음매)는 이유와 함께 거절.
"""

import collections
import json

import pytest

from eagleeye_decision import panel_route
from eagleeye_decision.course_table import Course, CourseTable

MAP = 'R_KR_PR_Sangam_NoBuildings'


class FakeLinkMap:
    """방향 그래프만 흉내 낸다. 기본: 순환 A→B→C→D→A, B→X→C(우회), L1·L2 는 따로 떨어진 옆 차로."""

    def __init__(self, out=None, turns=None):
        self.out = out or {'A': ['B'], 'B': ['C', 'X'], 'X': ['C'], 'C': ['D'], 'D': ['A'],
                           'L1': [], 'L2': []}
        self.L = {k: {} for k in self.out}
        self.turns = turns or {}

    def successors(self, lid, max_turn=None):
        return [x for x in self.out.get(lid, []) if max_turn is None or self.turns.get((lid, x), 0.0) <= max_turn]

    def path_to(self, start, goal, max_links=40, max_turn=None):
        prev, queue, seen = {}, collections.deque([start]), {start}
        while queue:
            cur = queue.popleft()
            for nxt in self.successors(cur, max_turn):
                if nxt in seen:
                    continue
                prev[nxt] = cur
                if nxt == goal:
                    chain = [goal]
                    while chain[-1] != start:
                        chain.append(prev[chain[-1]])
                    chain.reverse()
                    return chain if len(chain) <= max_links else None
                seen.add(nxt)
                queue.append(nxt)
        return None

    def worst_turn(self, chain, closed):
        ring = chain + chain[:1] if closed else chain
        pairs = list(zip(ring, ring[1:]))
        worst = max(pairs, key=lambda p: self.turns.get(p, 0.0), default=(None, None))
        return self.turns.get(worst, 0.0), worst[0], worst[1]


def one(links, code='route_a', map_name=MAP, name='상암 순찰로'):
    return json.dumps({'route_code': code, 'name': name, 'map_name': map_name, 'link_path': links})


# ── 형식 ────────────────────────────────────────────────
def test_parse_single_and_list():
    got = panel_route.parse(one(['A', 'B']))
    assert got == [panel_route.PanelRoute('ROUTE_A', '상암 순찰로', MAP, ['A', 'B'])]
    many = json.dumps({'routes': [json.loads(one(['A'], 'r1')), json.loads(one(['C'], 'r2'))]})
    assert [r.code for r in panel_route.parse(many)] == ['R1', 'R2']


@pytest.mark.parametrize('text', [
    'not json', '[]', '{"routes": []}', '{"link_path": ["A"]}',                    # route_code 없음
    '{"route_code": "R", "link_path": []}', '{"route_code": "R", "link_path": [1, 2]}',
])
def test_parse_rejects_malformed(text):
    with pytest.raises(ValueError):
        panel_route.parse(text)


# ── 코스로 바꾸기 ──────────────────────────────────────
def course(links, lm=None, **kw):
    route = panel_route.parse(one(links, **kw))[0]
    return panel_route.to_course(route, lm or FakeLinkMap(), MAP)


def test_already_closed_loop_is_used_as_is():
    c, notes = course(['A', 'B', 'C', 'D'])
    assert c == Course('ROUTE_A', '상암 순찰로', ['A', 'B', 'C', 'D']) and notes == []


def test_one_way_route_is_closed_into_a_loop():
    """출발 → 도착 한 방향만 보내면 도착에서 출발로 돌아오는 길을 붙인다 — 순찰은 한 바퀴를 계속 돈다."""
    c, notes = course(['A', 'B'])
    assert c.chain == ['A', 'B', 'C', 'D']
    assert any('순환으로 닫음' in n for n in notes)


def test_missing_connector_is_bridged():
    """교차로 연결 링크 하나를 빠뜨린 정도는 메운다."""
    lm = FakeLinkMap(out={'A': ['B'], 'B': ['K'], 'K': ['C'], 'C': ['A']})
    c, notes = course(['A', 'B', 'C'], lm)
    assert c.chain == ['A', 'B', 'K', 'C'] and any('메움' in n for n in notes)


def test_consecutive_duplicates_are_folded():
    assert course(['A', 'A', 'B', 'B', 'C', 'D'])[0].chain == ['A', 'B', 'C', 'D']


@pytest.mark.parametrize('links, why', [
    (['A', 'L1'], '이어지지 않는다'),           # 옆 차로로 건너뛴 차선 변경
    (['A', 'NOPE'], '맵에 없다'),
    (['A', 'B', 'X', 'C', 'D', 'A', 'B'], '두 번 지난다'),
])
def test_rejected_routes_say_why(links, why):
    with pytest.raises(ValueError, match=why):
        course(links)


def test_other_map_is_rejected():
    with pytest.raises(ValueError, match='다르다'):
        course(['A', 'B'], map_name='R_KR_PG_KIAPI')


def test_route_that_cannot_be_closed_is_rejected():
    lm = FakeLinkMap(out={'A': ['B'], 'B': [], 'C': ['A']})
    with pytest.raises(ValueError, match='닫을 수 없다'):
        course(['A', 'B'], lm)


def test_u_turn_seam_is_rejected():
    lm = FakeLinkMap(turns={('D', 'A'): 175.0})
    with pytest.raises(ValueError, match='꺾인다'):
        course(['A', 'B', 'C', 'D'], lm)


# ── 표에 올리기 ────────────────────────────────────────
def test_panel_course_overrides_the_file_entry():
    table = CourseTable(MAP, [Course('ROUTE_A', '파일', ['X'])])
    assert table.add(Course('ROUTE_A', '패널', ['A', 'B'])) is True
    assert table.get('route_a').name == '패널'
    assert table.add(Course('ROUTE_B', '패널', ['C'])) is False


# ── 판단 노드가 받아 올리는 흐름 ─────────────────────────
import types  # noqa: E402

from eagleeye_decision import decision_node as dn  # noqa: E402


class Log:
    def __init__(self):
        self.said = []

    def info(self, text, **_):
        self.said.append(text)

    warn = error = info


def panel_node(course_code=''):
    fake = types.SimpleNamespace(
        _panel_seen=collections.OrderedDict(), _panel_inbox=collections.deque(maxlen=dn.PANEL_INBOX),
        link_map=FakeLinkMap(), map_name=MAP, courses=CourseTable(MAP), course_code=course_code,
        _course_request='', _course_retry_at=5.0, log=Log())
    fake.get_logger = lambda: fake.log
    return fake


def receive(fake, text):
    dn.DecisionNode.on_panel_route(fake, types.SimpleNamespace(data=text))


def test_node_registers_a_panel_route_on_the_next_tick():
    fake = panel_node()
    receive(fake, one(['A', 'B']))
    receive(fake, one(['A', 'B']))                          # 두 구독 · 재전송 — 한 번만
    assert len(fake._panel_inbox) == 1
    dn.DecisionNode._panel_step(fake)
    assert fake.courses.get('ROUTE_A').chain == ['A', 'B', 'C', 'D']
    assert any('관리 패널 경로 ROUTE_A' in t for t in fake.log.said)
    assert fake._course_request == '', '지금 코스가 아니면 관제 순찰 시작이 고를 때까지 기다린다'


def test_node_waits_for_the_link_map():
    fake = panel_node()
    fake.link_map = None
    receive(fake, one(['A', 'B']))
    dn.DecisionNode._panel_step(fake)
    assert fake.courses.codes() == [] and len(fake._panel_inbox) == 1


def test_route_for_the_current_course_is_reapplied():
    fake = panel_node(course_code='ROUTE_A')
    receive(fake, one(['A', 'B', 'C', 'D']))
    dn.DecisionNode._panel_step(fake)
    assert fake._course_request == 'ROUTE_A' and fake.course_code == '' and fake._course_retry_at == 0.0


def test_rejected_route_keeps_the_course_and_says_why():
    fake = panel_node(course_code='ROUTE_A')
    receive(fake, one(['A', 'L1']))                         # 차선 변경
    dn.DecisionNode._panel_step(fake)
    assert fake.courses.codes() == [] and fake.course_code == 'ROUTE_A'
    assert any('받지 않는다' in t and '이어지지 않는다' in t for t in fake.log.said)


def test_unreadable_text_is_logged():
    fake = panel_node()
    receive(fake, '{"route_code": ')
    dn.DecisionNode._panel_step(fake)
    assert any('읽을 수 없다' in t for t in fake.log.said)
