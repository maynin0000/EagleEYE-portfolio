# -*- coding: utf-8 -*-
"""find_loop 탐색 상한 — 큰 맵에서 순환 탐색이 끝나지 않던 것(2026-09-26 상암, 링크에 따라 5 분 넘게).

판단 · 제어는 기동할 때 이 탐색을 틱 안에서 돌린다. 상한에 닿으면 그때까지 찾은 것 중 가장 긴 순환을 돌려주고,
하나도 없으면 build_circuit 이 단방향으로 물러선다 — 그 사실이 경로 한 줄 요약에 드러나야 한다.
"""

import json

from eagleeye_common import route
from eagleeye_common.route import LinkMap, build_circuit, describe_route


def ladder_links(steps):
    """갈림이 steps 번 있는 원 — 칸마다 두 갈래(A · B)가 다시 합친다."""
    links = []
    for k in range(steps):
        for name, mid in (('A', None), ('B', 3.0)):
            pts = [[k * 10.0, 0.0, 0.0], [k * 10.0 + 10.0, 0.0, 0.0]]
            if mid is not None:
                pts.insert(1, [k * 10.0 + 5.0, mid, 0.0])
            links.append({'idx': f'{name}{k}', 'from_node_idx': f'N{k}', 'to_node_idx': f'N{(k + 1) % steps}',
                          'points': pts})
    return links


def ladder(steps):
    lm = LinkMap.__new__(LinkMap)
    lm.L = {l['idx']: l for l in ladder_links(steps)}
    lm.out = {}
    for l in lm.L.values():
        lm.out.setdefault(l['from_node_idx'], []).append(l['idx'])
    return lm


def test_small_map_finds_the_longest_loop_without_hitting_the_cap():
    """순환은 링크만 겹치지 않으면 원을 두 바퀴 돌 수 있다 — 가장 긴 것은 A · B 를 모두 탄 두 바퀴다."""
    lm = ladder(6)
    loop = lm.find_loop('A0', max_steps=100_000)
    assert not lm.last_capped
    assert loop[0] == 'A0' and set(loop) == set(lm.L)


def test_cap_stops_the_search_and_returns_a_found_loop():
    lm = ladder(40)
    loop = lm.find_loop('A0', max_found=10**9, max_steps=5_000)     # max_found 로 먼저 끝나지 않게
    assert lm.last_capped and lm.last_steps <= 5_000
    assert loop is not None and loop[0] == 'A0', '상한에 닿아도 그때까지 찾은 순환을 돌려준다'
    ring = loop + loop[:1]
    assert all(b in lm.successors(a) for a, b in zip(ring, ring[1:])), '돌려준 것은 이어진 순환이어야 한다'


def test_zero_means_no_cap():
    lm = ladder(8)
    lm.find_loop('A0', max_steps=0)
    assert not lm.last_capped and lm.last_steps > 0


def test_default_cap_applies_when_not_given(monkeypatch):
    """build_circuit · plan_route 는 max_steps 를 주지 않는다 — 모듈 상한이 걸려야 한다."""
    monkeypatch.setattr(route, 'FIND_LOOP_MAX_STEPS', 50)
    lm = ladder(40)
    lm.find_loop('A0', max_found=10**9)
    assert lm.last_capped and lm.last_steps <= 50


def test_capped_without_any_loop_falls_back_to_one_way_and_says_so(tmp_path, monkeypatch):
    """상한 안에 순환을 하나도 못 찾으면 단방향 코스다 — 경로 요약에 끊겼다고 드러난다."""
    folder = tmp_path / 'LADDER'
    folder.mkdir()
    (folder / 'link_set.json').write_text(json.dumps(ladder_links(30)), encoding='utf-8')
    monkeypatch.setattr(route, 'FIND_LOOP_MAX_STEPS', 5)            # 첫 순환(31 번 확장)보다 적다
    points, info = build_circuit('A0', map_name='LADDER', mgeo_dir=str(tmp_path))
    assert info['closed'] is False and info['search_capped'] is True
    assert '끊겼다' in describe_route(points, info)


def test_uncapped_search_is_not_flagged(tmp_path):
    folder = tmp_path / 'LADDER'
    folder.mkdir()
    (folder / 'link_set.json').write_text(json.dumps(ladder_links(5)), encoding='utf-8')
    points, info = build_circuit('A0', map_name='LADDER', mgeo_dir=str(tmp_path))
    assert info['closed'] is True and info['search_capped'] is False
    assert '끊겼다' not in describe_route(points, info)
