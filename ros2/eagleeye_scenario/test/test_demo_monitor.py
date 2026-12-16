# -*- coding: utf-8 -*-
"""관제 표시 모의 AI — 참값으로 주변 차량 속도 · 점수 · 의심/확정 단계를 만든다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_demo_monitor.py -v

시뮬레이터 · ROS 없이 돈다. 지키려는 것 —

  · **보이는 차만** 싣는다 — PATROL 앞 카메라에 드는 차. 뒤 · 멀리 · 옆으로 벗어난 차와 PATROL 자신은 빠진다
  · 화면 밖으로 나간 차는 HOLD_SEC 뒤 빠지지만, **SUSPECT 는 한 번 번호를 받으면 계속 남는다** — 목록이 비었다 찼다 하지 않게
  · 번호(TRACK-n)는 처음 보인 순서로 띄엄띄엄 주고 주행 내내 **바뀌지 않는다**. 점수는 처음 보인 뒤 WARMUP_SEC 가 지나야 나온다
  · SUSPECT 점수는 **1차 구간 끝(의심)에 주황 · 2차 구간 끝(확정)에 빨강** 띠에 든다. 다른 차는 낮게 머문다
  · 단계는 앞으로만 간다. 큐 동작 AI_SUSPECT · AI_CONFIRM 은 대상 NPC 없이 저장 · 검사를 지난다
"""
import os
import re
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import demo_monitor as dm  # noqa: E402

PATROL, SUSPECT = '0', '1'
RISK_MEDIUM, RISK_HIGH = 25.0, 65.0      # eagleeye_comm payload 의 색 경계


def car(x, y, yaw=0.0, kmh=40.0):
    return {'transform': {'location': {'x': x, 'y': y}, 'rotation': {'z': yaw}}, 'velocity': {'x': kmh}}


def world(t, extra=None):
    """x 축을 따라 40 km/h — PATROL 이 SUSPECT 15 m 뒤, 앞에 NPC 하나, PATROL 뒤에 하나."""
    x = 11.1 * t
    states = {PATROL: car(x, 0.0), SUSPECT: car(x + 15.0, 0.0), '2': car(x + 35.0, 3.5, kmh=45.0),
              '3': car(x - 20.0, 0.0)}
    states.update(extra or {})
    return states


def run(monitor, t0, t1, zone_type=None, pulse_every=None, dt=1.0 / 30):
    """t0 → t1 을 30 Hz 로 돌린다. 마지막 프레임을 돌려준다."""
    t, last, shot_at = t0, None, t0
    while t < t1:
        if pulse_every and t - shot_at >= pulse_every:
            monitor.pulse()
            shot_at = t
        frame = monitor.step(t, world(t), PATROL, SUSPECT, zone_type=zone_type)
        last = frame or last
        t += dt
    return last


def by_label(frame):
    return {e['track_id']: e for e in frame['targets']}


def sus(monitor):
    return monitor.cars[SUSPECT].label


def npc(monitor):
    return monitor.cars['2'].label


def test_only_cars_in_front_camera_are_listed():
    m = dm.DemoMonitor(seed=1)
    frame = m.step(0.0, world(0.0, {'far': car(100.0, 0.0), 'side': car(5.0, 30.0)}), PATROL, SUSPECT)
    # SUSPECT(15 m) · NPC 2(35 m, 옆 차로) 만 — 뒤 차 · 60 m 넘는 차 · 옆으로 벗어난 차 · PATROL 은 빠진다
    assert [e['track_id'] for e in frame['targets']] == [sus(m), npc(m)]
    assert set(m.cars) == {SUSPECT, '2'}
    assert frame['suspect']['track_id'] == sus(m) and frame['suspect']['visible']


def test_labels_are_stable_and_scores_wait_for_warmup():
    m = dm.DemoMonitor(seed=2)
    first = run(m, 0.0, 1.0)
    assert all(e['risk_score'] is None for e in first['targets'])       # 아직 25 표본이 안 모였다
    speeds = {e['track_id']: e['speed_kph'] for e in first['targets']}
    assert speeds == {sus(m): pytest.approx(40.0, abs=1.5), npc(m): pytest.approx(45.0, abs=1.5)}
    later = run(m, 1.0, dm.WARMUP_SEC + 1.0)
    assert set(by_label(later)) == set(by_label(first))
    assert all(e['risk_score'] is not None for e in later['targets'])


@pytest.mark.parametrize('seed', range(10))
def test_labels_are_track_numbers_with_gaps(seed):
    """TRACK-n · 앞에 0 없음 · 1 · 2 · 3 으로 잇지 않는다. comm 이 이름표로 읽는 꼴이어야 한다."""
    m = dm.DemoMonitor(seed=seed)
    extra = {'n%d' % i: car(20.0 + 4.0 * i, -3.5) for i in range(5)}
    m.step(0.0, world(0.0, extra), PATROL, SUSPECT)
    numbers = [int(c.label.split('-')[1]) for c in m.cars.values()]
    assert all(re.fullmatch(r'TRACK-[1-9][0-9]*', c.label) for c in m.cars.values())
    assert numbers == sorted(numbers) and len(set(numbers)) == len(numbers) == 7
    assert numbers[0] >= dm.LABEL_FIRST[0] and all(b - a >= dm.LABEL_STEP[0] for a, b in zip(numbers, numbers[1:]))


def test_frames_are_5_hz():
    m = dm.DemoMonitor()
    frames = sum(m.step(i / 30.0, world(i / 30.0), PATROL, SUSPECT) is not None for i in range(90))
    assert frames == 15


def test_suspect_score_climbs_through_the_two_zones():
    m = dm.DemoMonitor(seed=20260930)
    calm = run(m, 0.0, 12.0)
    assert by_label(calm)[sus(m)]['risk_score'] < RISK_MEDIUM
    run(m, 12.0, 20.0, zone_type='SWERVE', pulse_every=0.7)           # 1차 구간
    assert m.set_stage(dm.SUSPECT)                                      # 구간 끝 — 큐 AI_SUSPECT
    held = run(m, 20.0, 35.0)
    score = by_label(held)[sus(m)]['risk_score']
    assert RISK_MEDIUM <= score < RISK_HIGH and 40.0 <= score <= 62.0   # 의심 — 주황
    assert by_label(held)[sus(m)]['stage'] == dm.SUSPECT
    run(m, 35.0, 43.0, zone_type='SWERVE', pulse_every=0.7)           # 2차 구간
    assert m.set_stage(dm.CONFIRMED)
    done = run(m, 43.0, 55.0)
    assert by_label(done)[sus(m)]['risk_score'] >= RISK_HIGH            # 확정 — 빨강
    assert done['suspect']['risk_score'] >= dm.CONFIRMED_FLOOR
    assert done['stage'] == dm.CONFIRMED and done['suspect']['reason'] == 'SWERVE'
    assert by_label(done)[npc(m)]['risk_score'] < RISK_MEDIUM           # 다른 차는 그대로 낮다
    assert by_label(done)[npc(m)]['stage'] is None


@pytest.mark.parametrize('seed', range(20))
def test_first_zone_stays_below_confirm_color_and_event_matches_list(seed):
    """1차 구간(의심 전)에는 빨강이 먼저 보이지 않는다. 사건에 실리는 점수는 목록에 보이는 점수와 같다."""
    m = dm.DemoMonitor(seed=seed)
    run(m, 0.0, 6.0)
    t, top = 6.0, 0.0
    while t < 16.0:
        if round(t * 30) % 21 == 0:
            m.pulse()
        frame = m.step(t, world(t), PATROL, SUSPECT, zone_type='SWERVE')
        if frame:
            top = max(top, by_label(frame)[sus(m)]['risk_score'])
            assert frame['suspect']['risk_score'] == by_label(frame)[sus(m)]['risk_score']
        t += 1.0 / 30
    assert top < RISK_HIGH


def test_confirm_lifts_a_short_zone_to_the_floor():
    m = dm.DemoMonitor(seed=3)
    run(m, 0.0, 6.0)
    m.set_stage(dm.CONFIRMED)                                           # 구간 없이 바로 확정(버튼)
    frame = run(m, 6.0, 6.3)
    assert frame['suspect']['risk_score'] >= dm.CONFIRMED_FLOOR


def test_stage_only_moves_forward():
    m = dm.DemoMonitor()
    assert m.set_stage(dm.CONFIRMED)
    assert not m.set_stage(dm.SUSPECT)
    assert m.stage == dm.CONFIRMED
    with pytest.raises(ValueError):
        m.set_stage('MAYBE')


def test_suspect_keeps_a_score_while_off_camera():
    m = dm.DemoMonitor(seed=4)
    run(m, 0.0, 6.0)
    m.set_stage(dm.SUSPECT)
    gone = world(6.5)
    gone[SUSPECT] = car(-500.0, 0.0)                                    # 화면 밖
    frame = m.step(6.5, gone, PATROL, SUSPECT)
    assert frame['suspect']['track_id'] == sus(m) and not frame['suspect']['visible']
    assert frame['suspect']['risk_score'] >= dm.SUSPECT_FLOOR


def test_suspect_stays_listed_after_leaving_camera_but_others_drop_after_hold():
    m = dm.DemoMonitor(seed=5)
    frame = run(m, 0.0, 6.0)
    t = 6.0
    while t < 6.0 + dm.HOLD_SEC + 1.0:                                   # 둘 다 60 m 밖으로 — 화면 밖
        away = world(t)
        away[SUSPECT] = car(11.1 * t + 90.0, 0.0)
        away['2'] = car(11.1 * t + 95.0, 3.5)
        frame = m.step(t, away, PATROL, SUSPECT) or frame
        t += 1.0 / 30
    assert [e['track_id'] for e in frame['targets']] == [sus(m)]        # NPC 2 는 HOLD_SEC 뒤 빠졌다
    assert by_label(frame)[sus(m)]['risk_score'] is not None and not frame['suspect']['visible']


def test_other_car_is_held_briefly_off_camera():
    m = dm.DemoMonitor(seed=6)
    run(m, 0.0, 1.0)
    away = world(1.2)
    away['2'] = car(11.1 * 1.2 + 95.0, 3.5)
    assert npc(m) in by_label(m.step(1.2, away, PATROL, SUSPECT))


def test_same_seed_same_curve():
    a, b = dm.DemoMonitor(seed=7), dm.DemoMonitor(seed=7)
    assert run(a, 0.0, 8.0)['targets'][0]['risk_score'] == run(b, 0.0, 8.0)['targets'][0]['risk_score']


@pytest.mark.parametrize('action', ['AI_SUSPECT', 'AI_CONFIRM'])
def test_ai_stage_cues_take_no_npc(action):
    cue = cfgmod.normalize_cue({'trigger': 'AFTER_ZONE', 'zone': 1, 'action': action, 'target': 3})
    assert cue['target'] is None
    zones = [{'type': 'SWERVE'}, {'type': 'SWERVE'}]
    assert cfgmod.check_cue(cue, [], [], zones=zones) is cue
    assert cfgmod.CUE_AI_STAGES[action] in dm.STAGES
