# -*- coding: utf-8 -*-
"""추적 경로를 **언제 다시 까는가** — 대상 링크가 흔들려도 길을 새로 깔지 않는다(S15P21A205-238).

2026-09-27 상암 sc_test6 — 참값 대상의 링크가 0.3 s 사이 `A219AS318610-A219AS318608` → `A219AS318610-A219AS318612`
→ `A219AS318610` 으로 바뀌었고(차로 변경 가상 링크 · 본 링크), 판단이 30 s 동안 추적 경로를 15 번 다시 깔았다. 깔 때마다
경로가 옆 차로로 2~5 m 옮겨져 조향이 −35.6° · +33.1° 로 끝까지 꺾였다.

      차로   A (왼) ─ B (가운데) ─ C (오른)       같은 도로 · 옆 차로는 lane_change_dst 로 이어져 있다
      가상   B-A · B-C                           B 시작에서 옆 차로 끝으로 긋는 두 점짜리 링크
      가지   X                                   다른 도로
"""

import types

from eagleeye_decision import decision_node as dn
from eagleeye_decision.chase import ChaseRules, lane_neighbors, on_route, real_link


def lane(left=None, right=None):
    return {'left_lane_change_dst_link_idx': left, 'right_lane_change_dst_link_idx': right, 'points': [[0, 0], [1, 0]]}


LINKS = {'A': lane(right='B'), 'B': lane(left='A', right='C'), 'C': lane(left='B'),
         'B-A': lane(), 'B-C': lane(), 'X': lane()}
MAP = types.SimpleNamespace(L=LINKS)


def test_real_link_maps_a_lane_change_link_to_its_own_lane():
    assert real_link(MAP, 'B-A') == 'B' and real_link(MAP, 'B') == 'B' and real_link(MAP, '') == ''
    assert real_link(MAP, 'Q-A') == 'Q-A'                  # 본 링크가 맵에 없으면 그대로


def test_lane_neighbors_walks_left_and_right_lanes():
    assert lane_neighbors(MAP, 'A', 1) == {'A', 'B'}
    assert lane_neighbors(MAP, 'A', 2) == {'A', 'B', 'C'}
    assert lane_neighbors(MAP, 'A', 0) == {'A'}


def test_an_adjacent_lane_of_the_route_is_on_the_route():
    assert on_route(MAP, ['B'], 'A') and on_route(MAP, ['B'], 'C')
    assert on_route(MAP, ['A'], 'C')                        # 두 칸 옆까지(same_road_lanes 2)
    assert not on_route(MAP, ['A'], 'C', ChaseRules(same_road_lanes=1))
    assert not on_route(MAP, ['B'], 'X')


class FakeLogger:
    def __init__(self):
        self.said = []

    def info(self, text, **_):
        self.said.append(text)

    warn = error = info


class Pose:
    x, y, yaw, v = 0.0, 0.0, 0.0, 10.0


def node(target_link, chain=('B',)):
    fake = types.SimpleNamespace(
        link_map=MAP, chain=list(chain), chase=ChaseRules(), fsm=types.SimpleNamespace(target=900000),
        _chase_link='', _chase_at=0.0, _chase_cand='', _chase_cand_at=0.0, logger=FakeLogger(), switched=[])
    fake.target = target_link
    fake._target_link = lambda: fake.target
    fake._ego_link = lambda pose: 'B'
    fake.get_logger = lambda: fake.logger
    fake._switch = lambda chain, kind, label: fake.switched.append(tuple(chain))
    return fake


def step(fake, now):
    dn.DecisionNode._chase_step(fake, now, Pose())


def test_lane_change_links_around_the_route_never_relay(monkeypatch):
    """sc_test6 — 경로 차로의 가상 링크 · 옆 차로를 오가도 길을 다시 깔지 않는다."""
    monkeypatch.setattr(dn, 'plan_chase', lambda *a, **k: ['B', 'X'])
    fake = node('B-A')
    for k, link in enumerate(['B-A', 'B-C', 'B', 'A', 'C', 'B-A'] * 5):
        fake.target = link
        step(fake, 100.0 + 0.1 * k)
    assert fake.switched == []


def test_a_new_link_off_the_road_waits_confirm_sec(monkeypatch):
    monkeypatch.setattr(dn, 'plan_chase', lambda *a, **k: ['B', 'X'])
    fake = node('X')
    step(fake, 100.0)
    step(fake, 100.0 + ChaseRules().confirm_sec - 0.1)
    assert fake.switched == []                              # 아직 확정 전
    step(fake, 100.0 + ChaseRules().confirm_sec + 0.1)
    assert fake.switched == [('B', 'X')]


def test_a_flicker_off_the_road_does_not_relay(monkeypatch):
    """가지 링크가 한두 틱 잡혔다 경로 차로로 돌아온다 — 확정 시계가 처음부터 다시 간다."""
    monkeypatch.setattr(dn, 'plan_chase', lambda *a, **k: ['B', 'X'])
    fake = node('X')
    t = 100.0
    for _ in range(10):
        fake.target = 'X'
        step(fake, t)
        fake.target = 'B'
        step(fake, t + 0.2)
        t += 0.4
    assert fake.switched == []
