# -*- coding: utf-8 -*-
"""PATROL 순찰 루트 편집기 — 찍은 점 → 판단이 받는 chain → 코스 표 · 발행 (S15P21A205-136).

    cd ros2/eagleeye_scenario && python -m pytest test/test_patrol_courses.py -v

시뮬레이터도 ROS 도 필요 없다. 판단 패키지(`eagleeye_decision`)의 코스 표 · 받는 규칙을 그대로 불러
쓰므로 **PyYAML 이 있어야 한다** — 없으면 그 시험만 건너뛴다. 코스 표 글 편집 시험은 파서 없이 돈다.

지도 시험은 상암 실측이다 — 판단 패키지 코스 표의 ROUTE_A(80 링크 · 3732 m 순환)를 기준으로 쓴다.
"""
import io
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError  # noqa: E402
from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import patrol_courses as pc  # noqa: E402

MAP = 'R_KR_PR_Sangam_NoBuildings'

TABLE = """# 머리 주석 — 남아야 한다
map_name: R_KR_PR_Sangam_NoBuildings
courses:
  ROUTE_A:
    name: 상암 A — 현장 확인 순환 3.7 km
    # 2026-09-26 실측 메모
    chain:
      - L1
      - L2

  ROUTE_B:
    name: 둘째
    chain:
      - L3
"""


# ── 코스 표 글 편집 — 파서 없이 ──────────────────────────────
def test_upsert_replaces_only_that_block():
    out = pc.upsert_block(TABLE, MAP, 'ROUTE_A', '새 이름', ['X1', 'X2', 'X3'], '메모')
    assert out.startswith('# 머리 주석 — 남아야 한다\n')
    assert '  ROUTE_A:\n    name: "새 이름"\n    # 메모\n    chain:\n      - X1\n      - X2\n      - X3\n\n  ROUTE_B:' in out
    assert 'L1' not in out and '실측 메모' not in out
    assert '  ROUTE_B:\n    name: 둘째\n    chain:\n      - L3\n' in out


def test_upsert_appends_a_new_block_after_the_last_course():
    out = pc.upsert_block(TABLE, MAP, 'ROUTE_C', 'c', ['Y1'])
    assert out.endswith('      - L3\n  ROUTE_C:\n    name: "c"\n    chain:\n      - Y1\n')


def test_upsert_keeps_crlf():
    out = pc.upsert_block(TABLE.replace('\n', '\r\n'), MAP, 'ROUTE_C', 'c', ['Y1'])
    assert '\n' not in out.replace('\r\n', '')


def test_upsert_on_an_empty_file_makes_a_table():
    out = pc.upsert_block('', MAP, 'ROUTE_A', 'a', ['Z1'])
    assert 'map_name: %s\ncourses:\n  ROUTE_A:\n' % MAP in out


def test_names_with_yaml_symbols_are_quoted():
    out = pc.upsert_block(TABLE, MAP, 'ROUTE_C', '상암: #1 "순환"', ['Y1'])
    assert '    name: "상암: #1 \\"순환\\""' in out


def test_remove_block_keeps_the_rest():
    out = pc.remove_block(TABLE, 'ROUTE_A')
    assert 'ROUTE_A' not in out and 'L1' not in out
    assert out.startswith('# 머리 주석') and '  ROUTE_B:\n' in out
    with pytest.raises(cfgmod.ConfigError):
        pc.remove_block(TABLE, 'ROUTE_Z')


def test_block_keys_are_case_insensitive():
    assert pc._block_span(TABLE.split('\n'), 'ROUTE_B') is not None
    assert pc._key_of('  route_b:') == 'ROUTE_B'
    assert pc._key_of('    name: x') is None


# ── 지도 · 판단 규칙 ─────────────────────────────────────────
@pytest.fixture(scope='module')
def graph():
    pytest.importorskip('yaml')
    try:
        return LinkGraph(MAP)
    except MGeoError as exc:
        pytest.skip('%s 를 찾지 못했다: %s' % (MAP, exc))


@pytest.fixture(scope='module')
def route_a(graph):
    """판단 패키지 코스 표의 ROUTE_A — 검증된 순환 코스."""
    table = pc._import('eagleeye_decision.course_table')
    path = table.default_path(pc.default_courses_dir(), MAP)
    course = table.CourseTable.load(path, MAP).get('ROUTE_A')
    assert course is not None, 'ROUTE_A 가 코스 표에 없다 — 이 시험이 기준을 잃었다'
    return course


def _spread(chain, fractions):
    """코스 길이에 비례한 링크 번호 — 코스 표의 ROUTE_A 를 고쳐 저장해도(링크 수가 바뀌어도) 시험이 선다."""
    return [min(len(chain) - 1, int(f * len(chain))) for f in fractions]


def _mid(graph, lid):
    pts = graph.links[lid]['points']
    return list(pts[len(pts) // 2])


@pytest.fixture()
def editor(graph, tmp_path):
    ed = pc.PatrolCourses(lambda name=None: graph, lambda kind, text: None, str(tmp_path))
    ed.sent_bodies = []
    ed.publisher = ed.sent_bodies.append
    return ed


def test_clicks_along_route_a_rebuild_route_a(editor, graph, route_a):
    """ROUTE_A 위를 몇 군데 찍으면 사이를 메우고 순환으로 닫아 거의 같은 코스가 된다.

    **링크가 글자 그대로 같지는 않다.** 상암은 차선 변경 연결 링크가 차로 링크와 겹쳐 있어(전체의 45%) 찍은
    자리에서 거리 0 인 링크가 둘셋 나온다 — ROUTE_A 의 20번째 링크(A219AS319250-A219AS319252)를 찍으면
    A219AS319252 도 0 m 다. 같은 차선 변경을 이웃 링크로 하는 길이 갈린다. 그래서 링크가 아니라 **길이와
    차선 변경 수**를 본다(2026-09-26 실측 — 찍은 코스 78 링크 · 3793 m · 차선 변경 3, ROUTE_A 80 · 3732 · 5).
    """
    chain = route_a.chain
    marks = [_mid(graph, chain[i]) for i in _spread(chain, (0, .25, .5, .75, .94))]
    out = editor.build(MAP, marks)
    assert out['chain'][0] == chain[0], '찍은 차로가 아니라 옆 차로에서 시작했다'
    meters_a = sum(editor.link_map(MAP).length(x) for x in chain)
    assert abs(out['meters'] - meters_a) < 0.05 * meters_a, '%.0f m — ROUTE_A 는 %.0f m' % (out['meters'], meters_a)

    def lane_changes(ch):
        return sum(1 for x in ch if graph.links.get(x, {}).get('is_lane_change'))
    assert lane_changes(out['chain']) <= lane_changes(chain), '찍은 길보다 차선을 더 바꾼다'
    assert out['links'] == len(out['chain'])
    assert out['points'][0] == out['points'][-1], '순환인데 선이 안 닫혔다'


def test_a_lane_you_cannot_reach_is_refused_with_a_reason(editor, graph, route_a):
    """반대 방향 차로만 있는 곳을 찍으면 어느 점에서 막혔는지 말한다."""
    with pytest.raises(cfgmod.ConfigError) as err:
        editor.build(MAP, [_mid(graph, route_a.chain[0]), [99999.0, 99999.0]])
    assert '2번째 점' in str(err.value)


def test_one_point_is_not_a_course(editor, graph, route_a):
    """점 하나로는 짜지 않는다 — 경유 경로처럼 두 번째 점부터."""
    with pytest.raises(cfgmod.ConfigError) as err:
        editor.build(MAP, [_mid(graph, route_a.chain[0])])
    assert '두 개 이상' in str(err.value)


def test_a_link_whose_loop_search_gave_up_works_with_waypoints(editor, graph):
    """A219AS319158 — 한 점 순환 탐색이 30만 번에서 끊겨 못 찾던 링크(2026-09-26). 달릴 길을 찍으면 된다.

    그 링크에서 앞으로 몇 링크 간 자리를 둘째 점으로 찍는다. 순환으로 닫는 것은 판단 규칙이 한다.
    """
    start = 'A219AS319158'
    if start not in graph.links:
        pytest.skip('%s 가 이 맵에 없다' % start)
    lm = editor.link_map(MAP)
    ahead = lm.chain_forward(start, max_links=6)
    out = editor.build(MAP, [_mid(graph, start), _mid(graph, ahead[-1])])
    assert out['chain'][0] == start and out['links'] >= len(ahead)
    assert out['points'][0] == out['points'][-1]


def test_send_publishes_the_decision_contract(editor, graph, route_a):
    course = editor.build(MAP, [_mid(graph, route_a.chain[i]) for i in _spread(route_a.chain, (0, .38, .7))])
    editor.send(MAP, {'route_code': 'route_x', 'name': '시험', 'chain': course['chain']})
    body = json.loads(editor.sent_bodies[-1])
    assert body == {'route_code': 'ROUTE_X', 'name': '시험', 'map_name': MAP,
                    'link_path': course['chain']}
    # 받는 쪽 규칙으로 다시 읽어도 같은 코스다 — 판단이 그대로 받는다.
    panel = pc._import('eagleeye_decision.panel_route')
    got, _notes = panel.to_course(panel.parse(editor.sent_bodies[-1])[0], editor.link_map(MAP), MAP)
    assert got.chain == course['chain']


def test_the_same_code_asks_before_overwriting(editor, graph, route_a):
    course = editor.build(MAP, [_mid(graph, route_a.chain[i]) for i in _spread(route_a.chain, (0, .38, .7))])
    raw = {'route_code': 'ROUTE_X', 'name': '시험', 'chain': course['chain']}
    editor.send(MAP, raw)
    with pytest.raises(pc.CourseExists):
        editor.send(MAP, raw)
    editor.send(MAP, dict(raw, overwrite=True))
    assert len(editor.sent_bodies) == 2


def test_save_writes_a_table_the_decision_can_load(editor, graph, route_a, tmp_path):
    course = editor.build(MAP, [_mid(graph, route_a.chain[i]) for i in _spread(route_a.chain, (0, .38, .7))])
    raw = {'route_code': 'ROUTE_X', 'name': '시험: 순환', 'chain': course['chain']}
    out = editor.save(MAP, raw)
    assert [c['route_code'] for c in out['courses']] == ['ROUTE_X']
    table = pc._import('eagleeye_decision.course_table')
    loaded = table.CourseTable.load(str(tmp_path / ('courses_%s.yaml' % MAP)), MAP).get('ROUTE_X')
    assert loaded.name == '시험: 순환' and loaded.chain == course['chain']
    assert not table.CourseTable(MAP, [loaded]).check(editor.link_map(MAP))
    with pytest.raises(pc.CourseExists):
        editor.save(MAP, raw)
    editor.save(MAP, dict(raw, name='고침', overwrite=True))
    assert editor.load(MAP, {'route_code': 'ROUTE_X'})['name'] == '고침'
    assert editor.delete(MAP, {'route_code': 'ROUTE_X'})['courses'] == []


def test_a_refused_chain_is_not_sent_or_saved(editor):
    raw = {'route_code': 'ROUTE_X', 'chain': ['NO_SUCH_LINK']}
    with pytest.raises(cfgmod.ConfigError) as err:
        editor.send(MAP, raw)
    assert '판단이 받지 않는' in str(err.value)
    with pytest.raises(cfgmod.ConfigError):
        editor.save(MAP, raw)
    assert editor.sent_bodies == []


def test_without_ros_it_cannot_send(editor, graph, route_a):
    editor.publisher = None
    course = editor.build(MAP, [_mid(graph, route_a.chain[i]) for i in _spread(route_a.chain, (0, .38, .7))])
    with pytest.raises(cfgmod.ConfigError) as err:
        editor.send(MAP, {'route_code': 'ROUTE_X', 'chain': course['chain']})
    assert 'ROS' in str(err.value)
    assert editor.list(MAP)['can_send'] is False


@pytest.mark.parametrize('code', ['', 'route a', '한글', 'A' * 51])
def test_bad_codes_are_refused(code):
    with pytest.raises(cfgmod.ConfigError):
        pc.PatrolCourses._code(code)


def test_the_repo_table_is_found():
    """소스 트리에서 돌면 판단 패키지의 코스 표 폴더를 찾아야 한다 — 저장이 거기로 간다."""
    path = pc.default_courses_dir()
    assert path and os.path.isfile(os.path.join(path, 'courses_%s.yaml' % MAP))
    with io.open(os.path.join(path, 'courses_%s.yaml' % MAP), encoding='utf-8') as f:
        assert pc._block_span(f.read().splitlines(), 'ROUTE_A') is not None


# ── 출발 위치 (start_m) ─────────────────────────────────────
def test_the_start_position_is_written_into_the_block():
    out = pc.upsert_block(TABLE, MAP, 'ROUTE_C', 'c', ['Y1'], start_m=123.44)
    assert '  ROUTE_C:\n    name: "c"\n    start_m: 123.4\n    chain:\n' in out


def test_a_clicked_start_snaps_onto_the_course_facing_its_direction(editor, graph, route_a):
    lm = editor.link_map(MAP)
    pts = lm.to_points(route_a.chain, pc.START_SPACING, closed=True)
    i = len(pts) // 3
    at = editor.pick_start(MAP, {'chain': route_a.chain, 'point': [pts[i][0] + 2.0, pts[i][1]]})
    assert abs(at['start_m'] - i * pc.START_SPACING) < 5.0
    back = editor.start_at(MAP, route_a.chain, start_m=at['start_m'])
    assert back['position'] == at['position'] and back['heading_deg'] == at['heading_deg']
    with pytest.raises(cfgmod.ConfigError):
        editor.pick_start(MAP, {'chain': route_a.chain, 'point': [99999.0, 99999.0]})


def test_the_saved_start_comes_back_and_drives_placement(editor, graph, route_a):
    course = editor.build(MAP, [_mid(graph, route_a.chain[i]) for i in _spread(route_a.chain, (0, .38, .7))])
    moved = []
    editor.mover = lambda xy, heading: moved.append((xy, heading)) or 'id=Ego'
    assert editor.list(MAP)['can_place'] is True
    editor.save(MAP, {'route_code': 'ROUTE_X', 'name': 'x', 'chain': course['chain'], 'start_m': 250.0})
    assert [c['start_m'] for c in editor.list(MAP)['courses']] == [250.0]
    loaded = editor.load(MAP, {'route_code': 'ROUTE_X'})
    assert loaded['start']['start_m'] == 250.0
    done = editor.place_code(MAP, 'ROUTE_X')
    assert done['moved'] and moved == [(loaded['start']['position'], loaded['start']['heading_deg'])]
    assert editor.place_code(MAP, 'ROUTE_NONE') is None


def test_a_course_saved_without_a_start_is_not_moved(editor, graph, route_a):
    course = editor.build(MAP, [_mid(graph, route_a.chain[i]) for i in _spread(route_a.chain, (0, .38, .7))])
    editor.mover = lambda xy, heading: pytest.fail('출발 위치가 없는데 옮겼다')
    editor.save(MAP, {'route_code': 'ROUTE_X', 'chain': course['chain']})
    assert editor.place_code(MAP, 'ROUTE_X') is None
    with pytest.raises(cfgmod.ConfigError) as err:
        editor.place(MAP, {'route_code': 'ROUTE_X'})
    assert '출발 위치가 없다' in str(err.value)


def test_without_a_simulator_it_cannot_move(editor, route_a):
    editor.mover = None
    with pytest.raises(cfgmod.ConfigError) as err:
        editor.place(MAP, {'chain': route_a.chain, 'start_m': 10.0})
    assert '시뮬레이터' in str(err.value)
