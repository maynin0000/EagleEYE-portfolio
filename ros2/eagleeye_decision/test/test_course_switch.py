# -*- coding: utf-8 -*-
"""관제가 고른 순찰 경로(route_code)로 코스를 바꾼다 — 코스 표와 `DecisionNode._course_step`.

관제는 순찰 시작 명령에 경로 번호만 싣고, 그 번호의 실제 주행 경로는 우리가 든다(명세 14). 전에는 판단이
route_code 를 받고도 버려서, 관제에서 어떤 경로를 고르든 첫 위치에서 만든 코스를 돌았다(2026-09-26 확인).

노드를 띄우지 않고 `_course_step` 만 떼어 부른다 — 볼 것은 「표에 있으면 바꾸고, 없거나 길이 없으면 지금 코스를
유지한다」 하나다.
"""

import types

import pytest

from eagleeye_decision import command, decision_node as dn
from eagleeye_decision.course_table import CourseTable, default_path
from eagleeye_decision.patrol_fsm import State

MAP = 'R_KR_PR_Sangam_NoBuildings'
TABLE = f"""
map_name: {MAP}
courses:
  ROUTE_A:
    name: 상암 A
    chain: [C1, C2, C3]
  route_b:
    chain: [D1, D2]
"""


class FakeLinkMap:
    """링크 이어짐만 흉내 낸다 — C1→C2→C3→C1 · D1→D2→D1 순환, 옛 코스 O1→O2→O1, E→C2."""

    def __init__(self):
        self.out = {'C1': ['C2'], 'C2': ['C3'], 'C3': ['C1'], 'D1': ['D2'], 'D2': ['D1'],
                    'O1': ['O2'], 'O2': ['O1'], 'E': ['C2'], 'X': []}
        self.L = {k: {} for k in self.out}
        self.asked = []

    def successors(self, lid, max_turn=None):
        return self.out.get(lid, [])

    def path_to_any(self, start, goals, max_links=40, max_turn=None):
        self.asked.append((start, tuple(goals), max_links))
        return [start, 'C2'] if start == 'E' and 'C2' in goals else None


def write_table(tmp_path, text=TABLE):
    path = tmp_path / f'courses_{MAP}.yaml'
    path.write_text(text, encoding='utf-8')
    return str(path)


# ── 코스 표 ─────────────────────────────────────────────
def test_table_reads_codes_case_insensitively(tmp_path):
    table = CourseTable.load(write_table(tmp_path), MAP)
    assert table.codes() == ['ROUTE_A', 'ROUTE_B']
    assert table.get('route_a').chain == ['C1', 'C2', 'C3']
    assert table.get('ROUTE_B').name == 'route_b'            # 이름이 없으면 번호
    assert table.get('ROUTE_Z') is None


def test_missing_file_is_an_empty_table():
    """표가 없는 맵(KIAPI 등)은 지금처럼 첫 pose 에서 만든 코스를 돈다."""
    table = CourseTable.load('/없는/경로.yaml', MAP)
    assert table.codes() == []


@pytest.mark.parametrize('text', [
    'map_name: R_KR_PG_KIAPI\ncourses: {}\n',                  # 다른 맵의 표
    f'map_name: {MAP}\ncourses:\n  ROUTE_A: {{chain: []}}\n',   # 빈 chain
    f'map_name: {MAP}\ncourses:\n  ROUTE_A: {{chain: [1, 2]}}\n',  # 링크 번호가 글자가 아니다
    f'map_name: {MAP}\ncourses: [\n',                           # yaml 이 깨졌다
])
def test_broken_table_raises_instead_of_silently_ignoring(tmp_path, text):
    with pytest.raises(ValueError):
        CourseTable.load(write_table(tmp_path, text), MAP)


def test_check_flags_missing_links_and_broken_rings(tmp_path):
    text = (f'map_name: {MAP}\ncourses:\n  OK: {{chain: [C1, C2, C3]}}\n'
            '  GONE: {chain: [C1, NOPE]}\n  OPEN: {chain: [C1, C2]}\n')
    bad = CourseTable.load(write_table(tmp_path, text), MAP).check(FakeLinkMap())
    assert set(bad) == {'GONE', 'OPEN'}                       # C2 의 뒤가 C1 이 아니다 — 순환이 아니다
    assert '맵에 없다' in bad['GONE'] and '이어지지 않는다' in bad['OPEN']


def test_default_path_is_per_map():
    assert default_path('/share/config', MAP).replace('\\', '/') == f'/share/config/courses_{MAP}.yaml'


# ── _course_step ────────────────────────────────────────
class FakeLogger:
    def __init__(self):
        self.said = []

    def info(self, text, **_):
        self.said.append(text)

    warn = error = info


def node(tmp_path, request, ego='C2', state=State.PATROL, route_kind='patrol', target=0):
    fake = types.SimpleNamespace(
        courses=CourseTable.load(write_table(tmp_path), MAP), course_code='', _course_request=request,
        _course_retry_at=0.0, link_map=FakeLinkMap(), chain=['O1', 'O2'], patrol_chain=['O1', 'O2'],
        patrol_closed=True, route_kind=route_kind, fsm=types.SimpleNamespace(state=state, target=target),
        logger=FakeLogger(), switched=[])
    fake._ego_link = lambda pose: ego
    fake.get_logger = lambda: fake.logger
    fake._switch = lambda chain, kind, label: fake.switched.append((tuple(chain), kind))
    fake._adopt_course = lambda course: dn.DecisionNode._adopt_course(fake, course)
    return fake


def step(fake, now=100.0):
    dn.DecisionNode._course_step(fake, now, object())


def test_on_the_course_switches_to_it_right_away(tmp_path):
    fake = node(tmp_path, 'ROUTE_A', ego='C2')
    step(fake)
    assert fake.switched == [(('C1', 'C2', 'C3'), 'patrol')]
    assert fake.patrol_chain == ['C1', 'C2', 'C3'] and fake.patrol_closed
    assert fake.course_code == 'ROUTE_A' and fake._course_request == ''


def test_off_the_course_drives_there_with_a_wider_link_limit(tmp_path):
    fake = node(tmp_path, 'ROUTE_A', ego='E')
    step(fake)
    assert fake.switched == [(('E', 'C2'), 'back')]           # 코스의 아무 링크까지 길을 낸다
    assert fake.patrol_chain == ['C1', 'C2', 'C3']            # 닿으면 _back_step 이 새 코스로 바꾼다
    assert fake.link_map.asked[-1][2] == dn.COURSE_SWITCH_MAX_LINKS


def test_unknown_code_keeps_the_current_course(tmp_path):
    fake = node(tmp_path, 'ROUTE_Z')
    step(fake)
    assert not fake.switched and fake.patrol_chain == ['O1', 'O2']
    assert fake._course_request == ''                         # 같은 경고를 매 틱 되풀이하지 않는다
    assert any('코스 표에 없다' in t for t in fake.logger.said)


def test_no_way_to_the_course_keeps_the_current_course(tmp_path):
    fake = node(tmp_path, 'ROUTE_B', ego='X')
    step(fake)
    assert not fake.switched and fake.patrol_chain == ['O1', 'O2'] and fake.course_code == ''
    assert any('가는 길이 없다' in t for t in fake.logger.said)


def test_while_tracking_only_the_patrol_course_changes(tmp_path):
    """추적 중에는 경로를 건드리지 않는다 — 끝나면 복귀(_back_step)가 새 코스로 간다."""
    fake = node(tmp_path, 'ROUTE_A', state=State.TRACKING, route_kind='chase', target=7)
    step(fake)
    assert not fake.switched
    assert fake.patrol_chain == ['C1', 'C2', 'C3'] and fake.course_code == 'ROUTE_A'


def test_missing_ego_link_retries_later(tmp_path):
    fake = node(tmp_path, 'ROUTE_A', ego='')
    step(fake, 100.0)
    assert not fake.switched and fake._course_request == 'ROUTE_A'
    assert fake._course_retry_at == pytest.approx(100.0 + dn.COURSE_RETRY_SEC)
    fake._ego_link = lambda pose: 'C1'
    step(fake, 100.5)                                         # 재시도 시각 전
    assert not fake.switched
    step(fake, 100.0 + dn.COURSE_RETRY_SEC + 0.1)
    assert fake.switched and fake.course_code == 'ROUTE_A'


def test_before_the_first_course_waits(tmp_path):
    fake = node(tmp_path, 'ROUTE_A')
    fake.link_map = None
    step(fake)
    assert not fake.switched and fake._course_request == 'ROUTE_A'


def test_same_code_again_does_nothing(tmp_path):
    fake = node(tmp_path, 'ROUTE_A')
    fake.course_code = 'ROUTE_A'
    step(fake)
    assert not fake.switched and fake._course_request == ''


def test_broken_course_in_the_table_is_not_used(tmp_path):
    text = f'map_name: {MAP}\ncourses:\n  ROUTE_A: {{chain: [C1, C2]}}\n'     # 순환이 아니다
    fake = node(tmp_path, 'ROUTE_A')
    fake.courses = CourseTable.load(write_table(tmp_path, text), MAP)
    step(fake)
    assert not fake.switched and fake.patrol_chain == ['O1', 'O2']


# ── on_command 가 route_code 를 넘기는지 ─────────────────
def test_start_patrol_command_requests_its_route(tmp_path):
    fake = node(tmp_path, '')
    fake.command_log = command.CommandLog()
    fake.event_id = None
    fake.fsm = types.SimpleNamespace(state=State.PATROL, target=0,
                                     tracking=types.SimpleNamespace(start_command='START_TRACKING'))
    msg = types.SimpleNamespace(data='{"command_id": "c1", "command_type": "START_PATROL", "route_code": "route_a"}')
    dn.DecisionNode.on_command(fake, msg)
    assert fake.command == 'START_PATROL' and fake._course_request == 'ROUTE_A'

    msg = types.SimpleNamespace(data='{"command_id": "c2", "command_type": "STOP_PATROLLING", "route_code": "ROUTE_B"}')
    dn.DecisionNode.on_command(fake, msg)
    assert fake._course_request == 'ROUTE_A', '순찰 정지는 경로를 바꾸지 않는다'


# ── 기동 코스(route_code 파라미터) — 코스 위면 순환 탐색을 건너뛴다 ──
def here(tmp_path, monkeypatch, link, request='ROUTE_A', start_link=''):
    fake = node(tmp_path, request)
    fake.start_link, fake.map_name, fake.mgeo_dir = start_link, MAP, None
    built = []
    monkeypatch.setattr(dn, 'pick_start_link', lambda *a, **k: link)
    monkeypatch.setattr(dn, 'build_chain', lambda chain, **k: built.append(list(chain)) or (
        [(0.0, 0.0)], {'closed': True, 'chain': list(chain)}))
    got = dn.DecisionNode._plan_course_here(fake, types.SimpleNamespace(x=0.0, y=0.0), 0.0)
    return fake, got, built


def test_startup_on_the_course_uses_it_without_searching(tmp_path, monkeypatch):
    fake, got, built = here(tmp_path, monkeypatch, 'C2')
    assert built == [['C1', 'C2', 'C3']] and got[1]['link_source'] == 'route_code'
    assert fake.course_code == 'ROUTE_A' and fake._course_request == ''


def test_startup_off_the_course_falls_back_and_keeps_the_request(tmp_path, monkeypatch):
    fake, got, built = here(tmp_path, monkeypatch, 'E')
    assert got is None and not built
    assert fake._course_request == 'ROUTE_A', '자리에서 코스를 만든 뒤 _course_step 이 그 코스까지 간다'


def test_start_link_parameter_wins_over_the_table(tmp_path, monkeypatch):
    fake, got, built = here(tmp_path, monkeypatch, 'C2', start_link='O1')
    assert got is None and not built


# ── 2026-09-26 검토에서 나온 경우 ───────────────────────
def test_course_adopted_while_tracking_on_the_old_course_is_driven_after_release(tmp_path):
    """#4 — 추적 경로를 깔지 않아(대상이 코스 위) 경로 종류가 patrol 인 채 새 코스를 들였다. 놓은 뒤 옮겨 가야 한다."""
    fake = node(tmp_path, 'ROUTE_A', state=State.TRACKING, route_kind='patrol', target=7)
    step(fake)                                               # 추적 중 — 코스만 들인다
    assert fake.patrol_chain == ['C1', 'C2', 'C3'] and fake.chain == ['O1', 'O2']
    fake.fsm.state, fake.fsm.target = State.PATROL, 0        # 대상을 놓았다
    fake.chase = types.SimpleNamespace(enabled=True)
    backs = []
    fake._back_step = lambda now, pose: backs.append(now)
    dn.DecisionNode._route_step(fake, 101.0, object())
    assert backs == [101.0], '순찰 코스가 바뀌었으면 경로 종류가 patrol 이어도 복귀가 돌아야 한다'


def back_node(ego, chain, patrol, kind='back'):
    fake = types.SimpleNamespace(
        _back_lost_at=0.0, _back_retry_at=0.0, route_kind=kind, chain=list(chain), patrol_chain=list(patrol),
        link_map=FakeLinkMap(), logger=FakeLogger(), switched=[])
    fake._ego_link = lambda pose: ego
    fake.get_logger = lambda: fake.logger
    fake._switch = lambda c, k, label: fake.switched.append((tuple(c), k))
    return fake


def test_back_route_to_a_replaced_course_is_replanned():
    """#8 — 옛 코스(O)로 가는 복귀 경로 위에서 새 코스(C)를 들였다. 복귀 경로 끝이 새 코스 밖이니 다시 낸다."""
    fake = back_node(ego='E', chain=['X', 'O1'], patrol=['C1', 'C2', 'C3'])
    dn.DecisionNode._back_step(fake, 100.0, object())
    assert fake.switched == [(('E', 'C2'), 'back')]
    assert fake.link_map.asked[-1][2] == dn.COURSE_SWITCH_MAX_LINKS      # #10 — 먼 코스도 찾는다


def test_back_route_already_heading_to_the_course_is_kept():
    fake = back_node(ego='E', chain=['E', 'C2'], patrol=['C1', 'C2', 'C3'])
    dn.DecisionNode._back_step(fake, 100.0, object())
    assert fake.switched == [] and fake.link_map.asked == []


def test_no_way_back_is_not_searched_every_tick():
    fake = back_node(ego='X', chain=['O1', 'O2'], patrol=['C1', 'C2', 'C3'], kind='chase')
    dn.DecisionNode._back_step(fake, 100.0, object())
    dn.DecisionNode._back_step(fake, 100.1, object())
    assert len(fake.link_map.asked) == 1
    dn.DecisionNode._back_step(fake, 100.0 + dn.COURSE_RETRY_SEC + 0.1, object())
    assert len(fake.link_map.asked) == 2


def test_startup_course_from_the_table_keeps_its_code(tmp_path, monkeypatch):
    """#9 — 표로 곧바로 깐 기동 코스를 _plan_route 가 지우고 다시 요청하면 안 된다."""
    fake = node(tmp_path, 'ROUTE_A')
    fake.route_error, fake.start_link, fake.map_name, fake.mgeo_dir = None, '', MAP, None
    fake._plan_course_here = lambda pose, yaw: dn.DecisionNode._plan_course_here(fake, pose, yaw)
    fake._adopt_route = lambda points, info, kind, label: None
    fake._build_lanes = fake._build_geo = lambda: None
    monkeypatch.setattr(dn, 'pick_start_link', lambda *a, **k: 'C2')
    monkeypatch.setattr(dn, 'build_chain', lambda chain, **k: ([(0.0, 0.0)], {'closed': True, 'chain': list(chain)}))
    monkeypatch.setattr(dn, 'LinkMap', lambda *a, **k: FakeLinkMap())
    dn.DecisionNode._plan_route(fake, types.SimpleNamespace(x=0.0, y=0.0, yaw=0.0))
    assert fake.course_code == 'ROUTE_A' and fake._course_request == ''
    assert fake.patrol_chain == ['C1', 'C2', 'C3']


def test_already_driving_the_course_just_takes_its_code(tmp_path):
    fake = node(tmp_path, 'ROUTE_A', ego='C2')
    fake.chain = fake.patrol_chain = ['C1', 'C2', 'C3']
    step(fake)
    assert fake.switched == [] and fake.course_code == 'ROUTE_A'
    assert not any('가는 길이 없다' in t for t in fake.logger.said)
