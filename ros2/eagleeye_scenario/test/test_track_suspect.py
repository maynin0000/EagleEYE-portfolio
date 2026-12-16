# -*- coding: utf-8 -*-
"""시연 추적 — 주입 구간을 빠져나온 틱에 SUSPECT 추적을 건다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_track_suspect.py -v

시뮬레이터 · ROS 없이 돈다. 지키려는 것 —

  · **구간 빠져나옴은 앞으로 나갈 때 한 번만** 나온다(`ZoneRunner.exited`). 뒤로 물러나 나가거나 출발부터
    지나 있던 구간은 세지 않는다. 쏘는 루프가 한 발에서 멈춰도 다른 구간의 빠져나옴을 놓치지 않는다
  · **`AFTER_ZONE` 은 그 구간 번호에만** 걸린다 — 두 구간 중 먼저 지나는 쪽을 고르는 것이 시연의 뜻이다
  · **`TRACK_SUSPECT` 는 대상 NPC 없이** 저장 · 검사 · NPC 삭제를 지난다
  · 추적 카드는 대상이 SUSPECT 와 같은 차인지를 거리로 가른다
"""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import cues as cuesmod  # noqa: E402
from eagleeye_scenario.runtime.tracking_view import MATCH_M, TrackingView  # noqa: E402
from eagleeye_scenario.runtime.zones import ZoneRunner  # noqa: E402


class Clock:
    def __init__(self, t=0.0):
        self.t = float(t)

    def __call__(self):
        return self.t


def zone(s0, s1, kind='SWERVE'):
    return {'type': kind, 'magnitude': 0.07, 'duration': 0.6, 'interval': 1.1, 's_start': s0, 's_end': s1}


def drive(runner, stations):
    """s 를 차례로 밟으며 틱마다 빠져나온 구간을 모은다."""
    out = []
    for s in stations:
        runner.step(s)
        out.append(list(runner.exited))
    return out


# ── 구간 빠져나옴 ───────────────────────────────────────
def test_exit_is_reported_once_when_passing_the_end():
    r = ZoneRunner([zone(10.0, 20.0)], now=Clock())
    seen = drive(r, [5.0, 12.0, 19.0, 21.0, 25.0, 40.0])
    assert seen == [[], [], [], [0], [], []]


def test_backing_out_of_the_start_is_not_an_exit():
    r = ZoneRunner([zone(10.0, 20.0)], now=Clock())
    assert drive(r, [12.0, 8.0, 5.0]) == [[], [], []]


def test_a_zone_already_behind_at_start_is_not_an_exit():
    r = ZoneRunner([zone(10.0, 20.0)], now=Clock())
    assert drive(r, [30.0, 31.0]) == [[], []]


def test_exits_of_other_zones_are_seen_while_one_is_firing():
    # 두 구간이 맞붙어 있다 — 뒤 구간이 쏘는 틱에 앞 구간을 빠져나온다.
    r = ZoneRunner([zone(0.0, 10.0), zone(10.5, 30.0)], now=Clock())
    r.step(5.0)
    shot = r.step(11.0)
    assert shot is not None and shot['index'] == 1 and r.exited == [0]


def test_normal_zone_still_reports_its_exit():
    r = ZoneRunner([zone(10.0, 20.0, kind='NONE')], now=Clock())
    assert drive(r, [15.0, 21.0]) == [[], [0]]


def test_point_zone_exit():
    r = ZoneRunner([zone(50.0, 50.0)], now=Clock())
    assert drive(r, [49.0, 51.5, 52.5]) == [[], [], [0]]


# ── 큐 ──────────────────────────────────────────────────
def track_cue(zone_index, delay=0.0):
    return cfgmod.normalize_cue({'trigger': 'AFTER_ZONE', 'zone': zone_index, 'action': 'TRACK_SUSPECT',
                                 'delay_sec': delay, 'target': 3})


def test_track_cue_drops_the_npc_target():
    cue = track_cue(1)
    assert cue['target'] is None and cue['zone'] == 1 and cue['action'] == 'TRACK_SUSPECT'


@pytest.mark.parametrize('raw', [
    {'trigger': 'AFTER_ZONE', 'action': 'TRACK_SUSPECT'},
    {'trigger': 'AFTER_ZONE', 'zone': 'x', 'action': 'TRACK_SUSPECT'},
    {'trigger': 'AFTER_ZONE', 'zone': -1, 'action': 'TRACK_SUSPECT'},
])
def test_after_zone_needs_a_zone_number(raw):
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue(raw)


def test_other_actions_still_need_an_npc():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'trigger': 'AFTER_ZONE', 'zone': 0, 'action': 'GO'})


def test_check_cue_skips_npc_checks_but_checks_the_zone():
    cue = track_cue(1)
    cfgmod.check_cue(cue, [], [], zones=[{}, {}])
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.check_cue(cue, [], [], zones=[{}])


def test_after_zone_fires_only_on_its_zone():
    clock = Clock()
    runner = cuesmod.CueRunner([track_cue(1)], now=clock)
    assert runner.step(10.0, 30.0, zone_exits=[0]) is None
    order = runner.step(20.0, 30.0, zone_exits=[1])
    assert order['action'] == 'TRACK_SUSPECT' and order['target'] is None and order['zone'] == 1
    assert runner.step(30.0, 30.0, zone_exits=[1]) is None           # 한 주행에 한 번


def test_after_zone_waits_for_its_delay():
    clock = Clock()
    runner = cuesmod.CueRunner([track_cue(0, delay=1.5)], now=clock)
    assert runner.step(10.0, 30.0, zone_exits=[0]) is None
    clock.t = 1.0
    assert runner.step(11.0, 30.0) is None
    clock.t = 1.6
    assert runner.step(12.0, 30.0)['action'] == 'TRACK_SUSPECT'


def test_preset_roundtrip_keeps_the_track_cue():
    raw = {'zones': [{'type': 'SWERVE', 'start': [715.35, -573.81], 'end': [684.65, -550.06]},
                     {'type': 'SWERVE', 'start': [778.06, -622.53], 'end': [807.83, -645.64]}],
           'cues': [{'target': None, 'trigger': 'AFTER_ZONE', 'zone': 1, 'action': 'TRACK_SUSPECT'}]}
    cfg = cfgmod.normalize(json.loads(json.dumps(raw)))
    assert cfg['cues'][0]['zone'] == 1 and cfg['cues'][0]['target'] is None


# ── 추적 카드 ───────────────────────────────────────────
def test_card_matches_the_target_with_suspect():
    clock = Clock(100.0)
    v = TrackingView(now=clock)
    v.on_state(3, 17, 12.5)
    v.on_tracks([(17, 10.0, 0.0, 10.0, 0.0), (18, 50.0, 0.0, 10.0, 0.0)])
    out = v.view(suspect={'x': 11.0, 'y': 0.0}, patrol={'x': 0.0, 'y': 0.0})
    assert out['connected'] and out['chasing'] and out['state'] == 'TRACKING'
    g = out['target']
    assert g['track_id'] == 'TRACK-17' and g['match'] and g['gap_m'] == 10.0 and g['speed_kmh'] == 36.0


def test_card_flags_a_wrong_car():
    v = TrackingView(now=Clock())
    v.on_state(3, 18, 0.0)
    v.on_tracks([(18, 50.0, 0.0, 10.0, 0.0)])
    g = v.view(suspect={'x': 50.0 + MATCH_M + 1.0, 'y': 0.0})['target']
    assert g['match'] is False


def test_card_goes_stale_without_decision_state():
    clock = Clock()
    v = TrackingView(now=clock)
    v.on_state(0, 0, 0.0)
    clock.t = 5.0
    out = v.view()
    assert not out['connected'] and '끊김' in out['label']


def test_card_shows_only_this_hints_result():
    v = TrackingView(now=Clock())
    v.on_hint_result(json.dumps({'hint_id': 'old', 'ok': True, 'track_id': 5}))
    out = v.view(last_hint={'hint_id': 'new', 't': 3.0, 'source': 'cue', 'zone': 1})
    assert out['hint']['result'] is None
    v.on_hint_result(json.dumps({'hint_id': 'new', 'ok': False, 'reason': '트랙이 하나도 없다'}))
    out = v.view(last_hint={'hint_id': 'new', 't': 3.0, 'source': 'cue', 'zone': 1})
    assert out['hint']['result']['ok'] is False


def test_control_never_heard_is_not_alive():
    out = TrackingView(now=Clock()).view()
    assert out['control'] == {'alive': False, 'age_sec': None}


def test_control_goes_silent_after_stale_window():
    """제어 노드가 죽으면 판단은 순찰을 내는데 차가 선다 — 카드가 그걸 가려야 한다(2026-09-27 상암)."""
    from eagleeye_scenario.runtime.tracking_view import CONTROL_STALE_SEC
    clock = Clock()
    v = TrackingView(now=clock)
    v.on_state(0, 0, 0.0)
    v.on_control()
    clock.t = CONTROL_STALE_SEC - 0.1
    v.on_state(0, 0, 0.0)
    assert v.view()['control']['alive']
    clock.t = CONTROL_STALE_SEC + 0.5
    v.on_state(0, 0, 0.0)                   # 판단은 살아 있다
    out = v.view()
    assert out['connected'] and not out['control']['alive'] and out['control']['age_sec'] == CONTROL_STALE_SEC + 0.5


def test_chase_timer_survives_a_renumber():
    clock = Clock()
    v = TrackingView(now=clock)
    v.on_state(3, 17, 0.0)
    clock.t = 4.0
    v.on_state(3, 21, 0.0)                  # 인지가 같은 차를 새 번호로 냈다
    assert v.view()['chase_sec'] == 4.0


def test_target_xy_only_while_following():
    clock = Clock()
    v = TrackingView(now=clock)
    v.on_state(0, 12, 30.0)                 # 순찰 중 — 가장 위험한 후보는 대상이 아니다
    assert v.target_xy() is None
    v.on_state(3, 17, 0.0)
    assert v.target_xy() == ('TRACKING', 17, None, None)
    v.on_tracks([(17, 10.0, 2.0, 10.0, 0.0)])
    assert v.target_xy() == ('TRACKING', 17, 10.0, 2.0)
    clock.t = 5.0
    assert v.target_xy() is None            # 판단 신호가 끊겼다


# ── 참값 대상 (S15P21A205-238) ─────────────────────────────
from eagleeye_scenario.runtime import runner as runnermod  # noqa: E402
from eagleeye_scenario.runtime.tracking_view import TRUTH_ID  # noqa: E402


def test_truth_id_matches_the_common_contract():
    """시나리오 쪽은 eagleeye_common 을 못 읽는 자리에서도 돌아 번호를 따로 적는다 — 두 값이 같아야 한다."""
    common = pytest.importorskip('eagleeye_common.suspect_fix')
    assert TRUTH_ID == runnermod.TRUTH_ID == common.TRUTH_ID


def test_card_for_the_truth_target_uses_the_suspect_itself():
    v = TrackingView(now=Clock())
    v.on_state(3, TRUTH_ID, 12.0)
    g = v.view(suspect={'x': 30.0, 'y': 4.0, 'speed_kmh': 40.0}, patrol={'x': 0.0, 'y': 0.0})['target']
    assert g['truth'] and g['seen'] and g['match'] and g['track_id'] == 'SUSPECT 참값'
    assert g['gap_m'] == 30.3 and g['speed_kmh'] == 40.0


def test_card_for_the_truth_target_without_a_run():
    v = TrackingView(now=Clock())
    v.on_state(3, TRUTH_ID, 0.0)
    g = v.view()['target']
    assert g['truth'] and not g['seen']


class _Recorder:
    def __init__(self):
        self.events = []

    def event(self, t, name, **kw):
        self.events.append(dict(kw, t=t, event=name))


def _state(x, y, kmh=36.0, yaw=0.0):
    return {'transform': {'location': {'x': x, 'y': y}, 'rotation': {'z': yaw}}, 'velocity': {'x': kmh}}


def _runner(probe):
    import threading
    import types
    import collections
    fake = types.SimpleNamespace(last_hint={'hint_id': 'h'}, fix_sink=None, _fix_sent_at=None, _match_at=None,
                                 _sus_speed=None, _sus_accel=0.0, _sus_vel=None, _sus_hist=collections.deque(), _rtf=1.0,
                                 tracking_probe=lambda: probe, recorder=_Recorder(), log=print,
                                 lock=threading.Lock())
    for name in ('_update_motion', '_motion'):
        setattr(fake, name, getattr(runnermod.ScenarioRunner, name).__get__(fake))
    return fake


def test_track_match_records_the_patrol_gap_for_the_truth_target():
    fake = _runner(('TRACKING', TRUTH_ID, None, None))
    runnermod.ScenarioRunner._tracking_tick(fake, 1.0, _state(30.0, 4.0), _state(0.0, 0.0))
    e = fake.recorder.events[-1]
    assert e['event'] == 'TRACK_MATCH' and e['mode'] == 'truth' and e['target'] == TRUTH_ID and e['gap'] == 30.27


def test_suspect_fix_goes_out_every_tick_window():
    """참값은 FIX_SEC 마다(주행 루프 매 틱) 나간다 — 판단 · 제어가 이것을 대상 자체로 쫓는다."""
    sent = []
    fake = _runner(None)
    fake.fix_sink = sent.append
    for k in range(10):
        runnermod.ScenarioRunner._tracking_tick(fake, k / 30.0, _state(float(k), 0.0))
    assert runnermod.FIX_SEC < 1 / 30.0 and len(sent) == 10


def test_suspect_fix_carries_the_braking_of_the_suspect():
    """신호 앞에서 SUSPECT 가 −6 m/s² 로 선다 — 참값에 진행 방향 가속도(a)를 실어 제어가 맞춰 선다."""
    sent = []
    fake = _runner(None)
    fake.fix_sink = sent.append
    x, v = 0.0, 10.0
    for k in range(40):
        runnermod.ScenarioRunner._tracking_tick(fake, k / 30.0, _state(x, 0.0, kmh=v * 3.6))
        x += v / 30.0
        v = max(0.0, v - 6.0 / 30.0)
    assert -7.5 < sent[-1]['a'] < -4.0
    common = pytest.importorskip('eagleeye_common.suspect_fix')
    assert common.parse(json.dumps(sent[-1])).a == sent[-1]['a']
    assert common.parse(json.dumps({'x': 1, 'y': 2})).a == 0.0          # 옛 글 — a 가 없다


def test_suspect_fix_speed_follows_real_time_not_the_simulator_clock():
    """시뮬레이터가 실시간 절반으로 돈다(RTF 0.5) — 속도 필드는 10 m/s 인데 자리는 실제 1 초에 5 m 간다. 순찰 스택은 실제
    시간으로 재므로 참값도 5 m/s 로 보내야 한다(sc_test6 — 12.2 m/s 로 보내 PATROL 이 가속해 추돌했다)."""
    sent = []
    fake = _runner(None)
    fake.fix_sink = sent.append
    for k in range(30):
        runnermod.ScenarioRunner._tracking_tick(fake, k / 30.0, _state(5.0 * k / 30.0, 0.0, kmh=36.0))
    assert abs(sent[-1]['vx'] - 5.0) < 0.2 and abs(sent[-1]['vy']) < 0.05
