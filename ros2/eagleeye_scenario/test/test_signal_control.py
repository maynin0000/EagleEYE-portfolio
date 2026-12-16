# -*- coding: utf-8 -*-
"""신호등 제어(S15P21A205-226) — 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_signal_control.py -v

가짜 시뮬레이터는 `SimClient` 의 `call` · `soft` 만 흉내 낸다. 주고받는 모양은
디스크립터(`tools/morai-grpc-tester/descriptors/morai.desc`)에서 확인한 것이다 —
요청의 색은 **숫자**로 실리고 응답의 색은 **이름**으로 온다.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError  # noqa: E402
from eagleeye_scenario.runtime import signals as sig  # noqa: E402
from eagleeye_scenario.runtime.config import ConfigError  # noqa: E402
from eagleeye_scenario.sim import world as W  # noqa: E402
from eagleeye_scenario.sim.client import SimError  # noqa: E402

SET = W.INFRA + 'SetTrafficLightState'
GET_INT = W.INFRA + 'GetIntersectionTLInfo'
GET_TL = W.INFRA + 'GetTrafficLightInfo'


class FakeSim:
    """시뮬레이터 흉내. `lights` 는 신호 id -> 색 이름(응답 모양 그대로)이다."""

    def __init__(self, controllers=None, lights=None, unknown=(), refuse=()):
        # 제어기 id -> [신호 id]. 여기 없는 신호는 제어기 응답에 나오지 않는다.
        self.controllers = dict(controllers or {})
        self.lights = dict(lights or {})
        self.unknown = set(unknown)     # id 로 물어도 답하지 않는 신호
        self.refuse = set(refuse)       # 색을 지정하려 하면 거부하는 신호
        self.calls = []                 # (메서드, 페이로드)
        self.timeouts = []              # (메서드, 타임아웃)
        self.dead = False               # True 면 모든 호출이 실패한다

    def call(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        self.timeouts.append((method, timeout))
        if self.dead:
            raise RuntimeError('시뮬레이터가 응답하지 않는다')
        if method == SET:
            lid = payload['info']['id']['value']
            if lid in self.refuse:
                raise SimError('신호 %s 를 바꿀 수 없다' % lid)
            self.lights[lid] = payload['info']['color']
            return {}
        if method == GET_INT:
            cid = payload['value']
            if cid not in self.controllers:
                raise RuntimeError('모르는 제어기다')
            return {'traffic_lights': [
                {'id': {'value': lid}, 'color': self.lights[lid]}
                for lid in self.controllers[cid] if lid in self.lights]}
        if method == GET_TL:
            lid = payload['value']
            if lid in self.unknown or lid not in self.lights:
                raise RuntimeError('모르는 신호다')
            return {'color': self.lights[lid]}
        raise AssertionError('부르지 않기로 한 RPC 다: %s' % method)

    def soft(self, method, payload=None, timeout=None):
        try:
            return self.call(method, payload, timeout)
        except Exception:               # noqa: BLE001
            return None

    def calls_to(self, method):
        return [p for m, p in self.calls if m == method]


class FakeGraph:
    def __init__(self, lights, controllers, synced=()):
        # lights: [(id, x, y)] · synced: [[같이 켜지는 신호 id…]]
        self._signals = [{'idx': i, 'type': 'car', 'link': 'L' + i,
                          'position': [x, y], 'head': [x, y]}
                         for i, x, y in lights]
        self._controllers = [{'idx': c, 'lights': list(ls)}
                             for c, ls in controllers.items()]
        self._synced = [list(g) for g in synced]

    def signals(self, car_only=True):
        return [dict(s) for s in self._signals]

    def controllers(self):
        return [dict(c) for c in self._controllers]

    def synced_with(self, light_id):
        for group in self._synced:
            if light_id in group:
                return [light_id] + [o for o in group if o != light_id]
        return [light_id]


def make(lights=(('C1', 0.0, 0.0), ('C2', 100.0, 0.0)),
         controllers=None, colors=None, unknown=(), synced=(), refuse=()):
    controllers = controllers if controllers is not None else {'IntTL1': ['C1', 'C2']}
    sim = FakeSim(controllers, colors or {'C1': 'TL_COLOR_SG', 'C2': 'TL_COLOR_R'},
                  unknown=unknown, refuse=refuse)
    graph = FakeGraph(lights, controllers, synced)
    logs = []
    # 일꾼 스레드는 끈다. 여기서는 `refresh`·`reassert` 를 손으로 돌려 횟수를
    # 세는데, 뒤에서 1 Hz 로 같은 일을 하면 그 수가 흔들린다.
    ctl = sig.SignalControl(lambda: sim, lambda: graph,
                            lambda kind, text: logs.append((kind, text)),
                            background=False)
    return ctl, sim, logs


# ── 색 비트 ────────────────────────────────────────────────
def test_response_names_become_bits():
    """응답은 이름으로 온다. 비트로 되번역하지 않으면 색을 비교할 수 없다."""
    assert W.tl_bits('TL_COLOR_R') == 1
    assert W.tl_bits('TL_COLOR_G_WITH_GLEFT') == 48
    assert W.tl_bits(20) == 20              # 이름에 없는 조합은 숫자로 온다


def test_unknown_and_not_detected_mean_no_colour():
    """음수 둘은 색이 아니라 '모른다' 는 답이다. 제어 노드도 색을 모르면 안 넘는다."""
    assert W.tl_bits('TL_COLOR_UNDEFINED') is None
    assert W.tl_bits('TL_COLOR_NOT_DETECTED') is None
    assert W.tl_bits('TL_COLOR_UNSPECIFIED') is None
    assert W.tl_bits('없는이름') is None


def test_colour_name_matches_the_control_node_wording():
    assert sig.color_name(20) == '황+녹'
    assert sig.color_name(48) == '녹+좌'
    assert sig.color_name(None) == '없음'


# ── 지정 ───────────────────────────────────────────────────
def test_set_sends_the_documented_payload():
    """id 는 한 겹 싸여 있고 색은 **숫자**로 실린다 (morai.desc 확인)."""
    ctl, sim, _ = make()
    ctl.set('C1', W.TL_RED)
    assert sim.calls_to(SET)[0] == {
        'info': {'id': {'value': 'C1'}, 'color': 1},
        'is_impulse': False, 'set_sibling': False,
    }


def test_set_can_carry_the_sibling_flag():
    ctl, sim, _ = make()
    ctl.set('C1', W.TL_RED, sibling=True)
    assert sim.calls_to(SET)[0]['set_sibling'] is True


def test_set_reads_back_so_the_screen_shows_the_truth():
    ctl, _, _ = make()
    view = ctl.set('C1', W.TL_RED)
    assert view['colors']['C1'] == W.TL_RED
    # `lead` 는 사람이 고른 신호다. 묶음이 없으면 자기 자신이다.
    assert view['held']['C1'] == {'color': W.TL_RED, 'sibling': False, 'lead': 'C1'}


def test_set_warns_when_the_simulator_ignores_it():
    """되읽은 색이 다르면 기록에 남긴다 — 지시가 씹힌 것을 화면이 알아야 한다."""
    ctl, sim, logs = make()

    def deaf(method, payload=None, timeout=None):
        sim.calls.append((method, payload))
        return {} if method == SET else {'color': 'TL_COLOR_SG'}

    sim.call = deaf
    sim.soft = deaf
    ctl.set('C1', W.TL_RED)
    assert any(kind == 'warn' and '지시대로' in text for kind, text in logs)


def test_set_refuses_what_we_do_not_offer():
    ctl, sim, _ = make()
    with pytest.raises(ConfigError):
        ctl.set('C1', 7)                    # 버튼에 없는 조합
    with pytest.raises(ConfigError):
        ctl.set('없는신호', W.TL_RED)
    with pytest.raises(ConfigError):
        ctl.set('', W.TL_RED)
    assert sim.calls_to(SET) == []          # 하나도 나가지 않았다


def test_set_without_a_simulator_says_so():
    ctl = sig.SignalControl(lambda: None, lambda: FakeGraph([('C1', 0, 0)], {}))
    with pytest.raises(ConfigError):
        ctl.set('C1', W.TL_RED)


# ── 읽기 ───────────────────────────────────────────────────
def test_refresh_reads_controllers_not_lights_one_by_one():
    """제어기 한 번이면 그 아래 신호가 다 온다. 낱개 조회는 주행 명령을 민다."""
    ctl, sim, _ = make()
    ctl.refresh()
    assert len(sim.calls_to(GET_INT)) == 1
    assert sim.calls_to(GET_TL) == []
    assert ctl.view()['colors'] == {'C1': W.TL_GREEN, 'C2': W.TL_RED}


def test_lights_missing_from_the_controller_are_read_by_id():
    """로컬 MGeo 에는 있는데 시뮬레이터 제어기가 모르는 신호가 실제로 있다."""
    ctl, sim, _ = make(controllers={'IntTL1': ['C1']})
    ctl.refresh()
    assert [p['value'] for p in sim.calls_to(GET_TL)] == ['C2']
    assert ctl.view()['colors']['C2'] == W.TL_RED


def test_a_light_nobody_answers_is_given_up_on():
    """한 바퀴가 타임아웃만큼 길어지지 않게, 세 번 못 읽으면 더 묻지 않는다."""
    ctl, sim, _ = make(controllers={'IntTL1': ['C1']}, unknown=('C2',))
    for _ in range(sig.GIVE_UP_AFTER):
        ctl.refresh()
    asked = len(sim.calls_to(GET_TL))
    ctl.refresh()
    assert len(sim.calls_to(GET_TL)) == asked      # 더 묻지 않는다
    assert ctl.view()['missing'] == ['C2']


def test_a_dead_simulator_is_not_asked_light_by_light():
    """제어기가 하나도 답하지 않으면 낱개 조회도 접는다.

    시뮬레이터가 멎었을 때 신호 수십 개를 타임아웃마다 물으면, 그동안 주행 명령이
    같은 `SimClient` 락에서 밀린다.
    """
    ctl, sim, _ = make()
    sim.dead = True
    ctl.refresh()
    assert sim.calls_to(GET_TL) == []


def test_reads_use_a_short_timeout():
    """기본 5초를 쓰면 한 호출이 그만큼 락을 쥔다 (`world.TL_READ_TIMEOUT`)."""
    ctl, sim, _ = make(controllers={'IntTL1': ['C1']})
    ctl.refresh()
    reads = [t for m, t in sim.timeouts if m in (GET_INT, GET_TL)]
    assert reads and all(t == W.TL_READ_TIMEOUT for t in reads)
    assert W.TL_READ_TIMEOUT <= 0.5


def test_a_dead_simulator_keeps_the_last_colours():
    """하나도 못 읽으면 색을 비우지 않는다 — 없어지는 것보다 나이가 드는 편이 낫다."""
    ctl, sim, _ = make()
    ctl.refresh()
    sim.dead = True
    ctl.refresh()
    assert ctl.view()['colors'] == {'C1': W.TL_GREEN, 'C2': W.TL_RED}
    assert ctl.view()['error']


# ── 붙들기 ─────────────────────────────────────────────────
def test_reassert_puts_the_colour_back_when_something_overwrites_it():
    """강제 지정이 유지되는지 미검증이라(부록 §6 ◐) 다르면 다시 건다."""
    ctl, sim, _ = make()
    ctl.set('C1', W.TL_RED)
    sim.lights['C1'] = 'TL_COLOR_SG'        # 교차로 주기가 덮었다고 치자
    ctl.refresh()
    ctl.reassert()
    assert sim.calls_to(SET)[-1]['info']['color'] == W.TL_RED
    assert ctl.view()['reasserts'] == {'C1': 1}


def test_reassert_is_quiet_after_the_first_time():
    """1 Hz 로 도는 경고가 기록 카드를 통째로 채우면 안 된다."""
    ctl, sim, logs = make()
    ctl.set('C1', W.TL_RED)
    for _ in range(4):
        sim.lights['C1'] = 'TL_COLOR_SG'
        ctl.refresh()
        ctl.reassert()
    warns = [t for k, t in logs if k == 'warn' and '다시 걸었다' in t]
    assert len(warns) == 1
    assert ctl.view()['reasserts'] == {'C1': 4}


def test_reassert_leaves_a_colour_that_stayed_put():
    ctl, sim, _ = make()
    ctl.set('C1', W.TL_RED)
    sent = len(sim.calls_to(SET))
    ctl.refresh()
    ctl.reassert()
    assert len(sim.calls_to(SET)) == sent    # 같은 값을 다시 넣지 않는다


def test_release_stops_holding_but_does_not_restore():
    """원래 현시를 알 길이 없다. 제어기 주기에 맡기는 것이 우리가 할 수 있는 전부다."""
    ctl, sim, _ = make()
    ctl.set('C1', W.TL_RED)
    view = ctl.release('C1')
    assert view['held'] == {}
    sim.lights['C1'] = 'TL_COLOR_SG'
    ctl.refresh()
    ctl.reassert()
    assert len(sim.calls_to(SET)) == 1        # 처음 한 번뿐이다


# ── 붙들기는 화면과 무관하다 (S15P21A205-232) ──────────────
def test_holding_outlives_the_screen():
    """`신호 제어` 모드를 벗어나도 붙들기는 남는다.

    예전에는 조회 스레드 하나가 읽기와 붙들기를 같이 했다. 모드를 바꾸면 그
    스레드가 멎어 **붙들기까지 멈췄고**, 녹색으로 고정해 둔 신호가 교차로
    주기로 돌아갔다 (2026-09-24 Sangam 실측).
    """
    ctl, _, _ = make()
    ctl.watch(True)
    ctl.set('C1', W.TL_RED)
    assert ctl.holding() is True

    ctl.watch(False)                      # 화면이 다른 모드로 갔다
    assert ctl.holding() is True, '화면을 껐다고 붙들기를 놓으면 안 된다'
    assert ctl.view()['held'] != {}
    assert ctl.view()['holding'] is True   # 붙들기만 도는 중


def test_holding_ends_when_the_last_hold_is_released():
    ctl, _, _ = make()
    ctl.set('C1', W.TL_RED)
    ctl.release('C1')
    assert ctl.holding() is False
    assert ctl.view()['holding'] is False


def test_blind_reassert_sets_again_without_looking():
    """색을 안 읽는 동안에는 덮였는지 모른다. 그래서 그냥 다시 건다.

    같은 값을 다시 넣는 것은 해가 없다(머리말). 덮였는지 모르므로 **세지도
    않는다** — 세면 화면의 `다시 건 n회` 가 1 Hz 로 오르기만 한다.
    """
    ctl, sim, _ = make()
    ctl.set('C1', W.TL_RED)
    ctl.refresh()
    sent = len(sim.calls_to(SET))

    ctl.reassert()                        # 읽은 색이 같으면 안 건다
    assert len(sim.calls_to(SET)) == sent

    ctl.reassert(blind=True)              # 안 읽는 동안에는 그냥 건다
    assert len(sim.calls_to(SET)) == sent + 1
    assert ctl.view()['reasserts'] == {}, '덮인 것으로 세면 안 된다'


def test_reset_drops_everything_when_the_map_changes():
    ctl, _, _ = make()
    ctl.set('C1', W.TL_RED)
    ctl.reset('맵이 바뀌었다')
    assert ctl.view()['held'] == {}
    assert ctl.view()['colors'] == {}


# ── 지도에서 고르기 ────────────────────────────────────────
def test_pick_takes_the_nearest_signal():
    ctl, _, _ = make()
    assert ctl.pick([5.0, 3.0])['id'] == 'C1'
    assert ctl.pick([98.0, 1.0])['id'] == 'C2'


def test_pick_gives_up_when_nothing_is_close():
    """신호 좌표는 정지선이다. 링크 폭 남짓 벗어난 클릭은 실수로 본다."""
    ctl, _, _ = make()
    assert ctl.pick([0.0, sig.PICK_RADIUS_M + 5.0]) is None


# ── MGeo 제어기 목록 ───────────────────────────────────────
def test_controller_list_comes_from_the_same_file_morai_io_uses():
    """K-City 제어기 7곳. `morai_io_node` 의 신호 조회와 같은 파일을 본다."""
    try:
        graph = LinkGraph('R_KR_PG_K-City')
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)
    controllers = graph.controllers()
    assert len(controllers) == 7
    first = [c for c in controllers if c['idx'] == 'IntTL1'][0]
    # TL 은 [[신호 id], …] 로 한 겹 더 싸여 있다. 펴지 않으면 리스트를 id 로 쓴다.
    assert 'C119BS010034' in first['lights']
    assert all(isinstance(lid, str) for c in controllers for lid in c['lights'])


# ── 연동 묶음 (S15P21A205-232) ─────────────────────────────
GROUP = (('C1', 'C2', 'C3'),)
THREE = (('C1', 0.0, 0.0), ('C2', 0.0, 0.0), ('C3', 30.0, 0.0))


def test_set_paints_the_whole_synced_group():
    """신호 하나만 걸면 그 접근로의 **머리 하나**만 바뀐다.

    나머지는 교차로 주기대로 돌아 적색이 되고, 지도는 신호를 낱개로 그리므로
    "녹색으로 고정했는데 적색으로 보인다" 가 된다 (2026-09-24 Sangam — 6개를
    걸었을 때 같이 켜졌어야 하는데 안 걸린 신호가 17개였다).
    """
    ctl, sim, _ = make(lights=THREE, controllers={'IntTL1': ['C1', 'C2', 'C3']},
                       synced=GROUP)
    view = ctl.set('C1', W.TL_RED)

    sent = [c['info']['id']['value'] for c in sim.calls_to(SET)]
    assert sent == ['C1', 'C2', 'C3'], '고른 것부터, 그다음 묶음 순이어야 한다'
    assert sorted(view['held']) == ['C1', 'C2', 'C3']
    # 묶음 전체가 사람이 고른 신호를 `lead` 로 가리킨다 — 화면이 한 줄로 접는 근거다.
    assert {v['lead'] for v in view['held'].values()} == {'C1'}


def test_release_lets_go_of_the_whole_group():
    """묶음의 한 신호만 놓으면 그 접근로가 반쯤 고정된 채로 남는다. 쓸 데가 없다."""
    ctl, _, _ = make(lights=THREE, controllers={'IntTL1': ['C1', 'C2', 'C3']},
                     synced=GROUP)
    ctl.set('C1', W.TL_RED)
    assert ctl.release('C2')['held'] == {}, '묶음의 어느 신호를 줘도 통째로 풀린다'
    assert ctl.holding() is False


def test_reassert_covers_the_group():
    """붙들기도 묶음째 돈다. 하나만 되돌리면 나머지는 주기에 끌려간다."""
    ctl, sim, _ = make(lights=THREE, controllers={'IntTL1': ['C1', 'C2', 'C3']},
                       synced=GROUP)
    ctl.set('C1', W.TL_RED)
    sent = len(sim.calls_to(SET))
    sim.lights['C2'] = 'TL_COLOR_SG'            # 제어기가 하나를 덮었다
    ctl.refresh()
    ctl.reassert()
    again = [c['info']['id']['value'] for c in sim.calls_to(SET)[sent:]]
    assert again == ['C2']


def test_one_dead_light_does_not_stop_the_rest():
    """묶음의 하나가 시뮬레이터에 없어도 나머지는 건다."""
    ctl, sim, logs = make(lights=THREE, controllers={'IntTL1': ['C1', 'C2', 'C3']},
                          synced=GROUP, refuse=('C2',))
    view = ctl.set('C1', W.TL_RED)
    assert sorted(view['held']) == ['C1', 'C3']
    assert any('C2' in text for kind, text in logs if kind == 'warn')


def test_the_picked_light_failing_is_an_error():
    """사람이 누른 것이 안 먹으면 조용히 넘기지 않는다."""
    ctl, _, _ = make(lights=THREE, controllers={'IntTL1': ['C1', 'C2', 'C3']},
                     synced=GROUP, refuse=('C1',))
    with pytest.raises(SimError):
        ctl.set('C1', W.TL_RED)


def test_pick_tells_what_will_change_with_it():
    """무엇이 같이 바뀌는지 **누르기 전에** 알아야 한다."""
    ctl, _, _ = make(lights=THREE, controllers={'IntTL1': ['C1', 'C2', 'C3']},
                     synced=GROUP)
    assert ctl.pick([0.0, 0.0])['group'] == ['C1', 'C2', 'C3']


def test_a_map_without_groups_still_works_one_by_one():
    """묶음 파일이 없는 맵도 지금까지처럼 낱개로 돈다."""
    ctl, sim, _ = make()
    view = ctl.set('C1', W.TL_RED)
    assert list(view['held']) == ['C1']
    assert len(sim.calls_to(SET)) == 1
