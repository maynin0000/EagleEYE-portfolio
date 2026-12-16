"""route.path_to · build_chain — 대상이 순찰 코스를 벗어났을 때 깔 길(S15P21A205-163).

맵 데이터(192MB)는 리포에 없어서 가짜 MGeo 맵을 임시 디렉터리에 만든다. 한 변 100 m
정사각형 순환(L0~L3)에 N1 에서 밖으로 빠지는 가지(L4, L5)를 붙였다 — 대상이 교차로에서
코스를 벗어나는 모양이다.

      N3 ────L2──── N2
      │             ^
     L3             L1
      v             │
      N0 ────L0──── N1 ──L4── N4 ──L5── N5
"""

import json

import pytest

from eagleeye_common.route import DEFAULT_SPACING, LinkMap, build_chain, build_circuit

MAP = 'BRANCH'
NODES = {'N0': (0.0, 0.0), 'N1': (100.0, 0.0), 'N2': (100.0, 100.0), 'N3': (0.0, 100.0),
         'N4': (200.0, 0.0), 'N5': (300.0, 0.0)}


def _link(idx, a, b):
    (ax, ay), (bx, by) = NODES[a], NODES[b]
    points = [[ax + (bx - ax) * k / 100, ay + (by - ay) * k / 100, 0.0] for k in range(101)]
    return {'idx': idx, 'points': points, 'from_node_idx': a, 'to_node_idx': b}


@pytest.fixture
def mgeo_dir(tmp_path):
    folder = tmp_path / MAP
    folder.mkdir()
    links = [_link('L0', 'N0', 'N1'), _link('L1', 'N1', 'N2'), _link('L2', 'N2', 'N3'),
             _link('L3', 'N3', 'N0'), _link('L4', 'N1', 'N4'), _link('L5', 'N4', 'N5')]
    (folder / 'link_set.json').write_text(json.dumps(links), encoding='utf-8')
    return str(tmp_path)


# ── path_to ────────────────────────────────────────────────


def test_path_to_finds_shortest_chain_including_both_ends(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    # 자차가 L0 에 있고 대상이 코스 밖 L5 로 갔다 — L0 → L4 → L5
    assert lm.path_to('L0', 'L5') == ['L0', 'L4', 'L5']
    # 같은 링크면 그 링크 하나
    assert lm.path_to('L2', 'L2') == ['L2']
    # 한 칸 옆
    assert lm.path_to('L0', 'L1') == ['L0', 'L1']


def test_path_to_returns_none_when_unreachable_or_unknown(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    # 가지 끝(L5)에서는 어디로도 못 간다 — 되돌아가는 링크가 없다
    assert lm.path_to('L5', 'L0') is None
    assert lm.path_to('L0', '없는링크') is None
    assert lm.path_to('없는링크', 'L0') is None


def test_path_to_respects_link_budget(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    assert lm.path_to('L0', 'L5', max_links=2) is None      # 3개가 필요하다
    assert lm.path_to('L0', 'L5', max_links=3) == ['L0', 'L4', 'L5']


# ── path_to_any ────────────────────────────────────────────
#
# 순찰 코스로 돌아갈 때 쓴다. 코스는 링크 여러 개짜리 순환이라 **어느 링크에 닿아도** 올라탄
# 것인데, 목표를 코스 첫 링크 하나로 잡으면 그 링크가 뒤에 있을 때 길이 없다고 나온다.


def test_path_to_any_stops_at_the_first_goal_it_reaches(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    # 가지(L4)에서 코스로 — L1 이 가장 먼저 닿는 코스 링크가 아니다. L4 다음은 L5 뿐이라
    # 되돌아갈 수 없으므로, 가지 **진입 전**인 L0 에서 코스 전체를 목표로 물어 본다.
    assert lm.path_to_any('L0', ['L2', 'L3']) == ['L0', 'L1', 'L2']
    # 목표가 여럿이어도 가장 가까운 것에서 멈춘다 — L3 까지 끌고 가지 않는다
    assert lm.path_to_any('L1', ['L0', 'L3']) == ['L1', 'L2', 'L3']


def test_path_to_any_returns_the_start_when_already_on_a_goal(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    assert lm.path_to_any('L2', ['L0', 'L1', 'L2', 'L3']) == ['L2']


def test_path_to_any_is_none_when_nothing_is_reachable(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    assert lm.path_to_any('L5', ['L0', 'L1', 'L2', 'L3']) is None   # 가지 끝 — 되돌아갈 길 없음
    assert lm.path_to_any('L0', []) is None
    assert lm.path_to_any('없는링크', ['L0']) is None


def test_path_to_any_beats_naming_a_single_link(mgeo_dir):
    """이것이 고친 버그다 — 코스 첫 링크만 노리면 못 찾는 자리에서 코스 전체를 노리면 찾는다."""
    lm = LinkMap(MAP, mgeo_dir)
    loop = ['L0', 'L1', 'L2', 'L3']
    # L4 에서 L0 하나만 노리면 못 간다(L4 → L5 로 끝난다)
    assert lm.path_to('L4', 'L0') is None
    # 코스 전체를 노려도 이 자리에선 정말로 길이 없다 — 없는 길을 만들어 내지는 않는다
    assert lm.path_to_any('L4', loop) is None
    # 반면 L1 에서는 L0 하나만 노리면 세 칸을 돌아야 하는데, 코스 전체면 한 칸이다
    assert lm.path_to('L1', 'L0') == ['L1', 'L2', 'L3', 'L0']
    assert lm.path_to_any('L1', loop) == ['L1']


# ── build_chain ────────────────────────────────────────────


def test_build_chain_matches_build_circuit_for_the_same_chain(mgeo_dir):
    """판단과 제어가 같은 chain 으로 같은 경로를 만들어야 한다 — 다르면 이탈 ABORT 가 난다."""
    loop_points, loop_info = build_circuit('L0', map_name=MAP, mgeo_dir=mgeo_dir)
    again, info = build_chain(loop_info['chain'], map_name=MAP, closed=True, mgeo_dir=mgeo_dir)
    assert again == loop_points
    assert (info['closed'], info['links'], info['start_link']) == (True, 4, 'L0')
    assert info['chain'] == loop_info['chain']


def test_build_chain_makes_an_open_chase_route(mgeo_dir):
    lm = LinkMap(MAP, mgeo_dir)
    chain = lm.path_to('L0', 'L5')
    points, info = build_chain(chain, closed=False, lm=lm)
    assert info['chain'] == ['L0', 'L4', 'L5'] and not info['closed']
    assert info['meters'] == pytest.approx(300.0)
    assert len(points) == pytest.approx(300.0 / DEFAULT_SPACING, abs=2)
    # 시작은 자차가 있는 링크 머리, 끝은 가지 끝이다
    assert points[0] == pytest.approx((0.0, 0.0), abs=0.6)
    assert points[-1] == pytest.approx((300.0, 0.0), abs=0.6)


def test_build_chain_refuses_unknown_or_empty_chain(mgeo_dir):
    with pytest.raises(RuntimeError):
        build_chain([], map_name=MAP, mgeo_dir=mgeo_dir)
    with pytest.raises(RuntimeError):
        build_chain(['L0', '없는링크'], map_name=MAP, mgeo_dir=mgeo_dir)
