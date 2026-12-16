"""CrosswalkGate — 횡단보도 감속 · 보행자 정지 (S15P21A205-165)."""

import collections

import pytest

from eagleeye_control.driving.crosswalk_gate import CLASS_PEDESTRIAN, CrosswalkConfig, CrosswalkGate

Spot = collections.namedtuple('Spot', 's end idx signal polys')
Track = collections.namedtuple('Track', 'x y classification')

# 경로가 x 축을 따라간다고 보고, 100 m 지점에 폭 4 m 짜리 횡단보도를 둔다.
POLY = [(100.0, -5.0), (104.0, -5.0), (104.0, 5.0), (100.0, 5.0)]
SPOT = Spot(100.0, 104.0, 'CW1', False, [POLY])
CAR = Track(102.0, 0.0, 1)                      # CLASS_VEHICLE — 사람이 아니다
ON = Track(102.0, 1.0, CLASS_PEDESTRIAN)        # 횡단보도 위
NEAR = Track(102.0, 9.0, CLASS_PEDESTRIAN)      # 변에서 4 m — watch_m 6 m 안
FAR = Track(102.0, 30.0, CLASS_PEDESTRIAN)      # 멀다


def gate(**kw):
    return CrosswalkGate([SPOT], 1000.0, False, CrosswalkConfig(**kw))


def test_nothing_happens_without_people():
    g = gate()
    assert g.update(0.0, 50.0, []) is None
    assert g.update(0.0, 50.0, [CAR, FAR]) is None


def test_person_on_the_crossing_brakes_to_the_stop_line():
    g = gate()
    # 앞범퍼(50 + 3.7)에서 정지선까지 46.3 m — 여유 1.5 m 를 빼고 √(2 · 2 · 44.8)
    cmd = g.update(0.0, 50.0, [ON])
    assert cmd.reason == '보행자 횡단 중' and cmd.people == 1
    assert cmd.speed_cap_mps == pytest.approx((2 * 2.0 * (100.0 - 53.7 - 1.5)) ** 0.5)
    # 정지선에 닿으면 0
    assert g.update(0.1, 96.3, [ON]).speed_cap_mps == 0.0


def test_person_beside_the_crossing_only_slows_down():
    cmd = gate().update(0.0, 50.0, [NEAR])
    assert cmd.reason == '보행자 둘레' and cmd.speed_cap_mps == pytest.approx(8.3)


def test_pedestrian_class_is_what_counts():
    """차로 분류된 트랙은 횡단보도 위에 있어도 세우지 않는다 — 신호 대기 줄이 아니다."""
    assert gate().update(0.0, 50.0, [Track(102.0, 1.0, 1)]) is None


def test_person_who_blinks_out_keeps_us_stopped_briefly():
    """인지가 한두 프레임 놓쳐도 다시 출발하지 않는다."""
    g = gate(clear_sec=1.0)
    assert g.update(0.0, 95.0, [ON]).people == 1
    assert g.update(0.5, 95.0, []).reason == '보행자 횡단 중'      # 아직 센다
    assert g.update(1.5, 95.0, []) is None                        # 1 s 지나면 놓는다


def test_always_speed_caps_even_without_people():
    cmd = gate(always_speed_mps=11.0).update(0.0, 50.0, [])
    assert cmd.reason == '횡단보도' and cmd.speed_cap_mps == pytest.approx(11.0)


def test_far_or_passed_crossings_are_ignored():
    g = gate(horizon_m=60.0, pass_m=3.0)
    assert g.update(0.0, 20.0, [ON]) is None        # 앞범퍼에서 76 m — 아직 안 본다
    assert g.update(0.0, 110.0, [ON]) is None       # 이미 지났다


def test_disabled_gate_says_nothing():
    assert gate(enabled=False).update(0.0, 50.0, [ON]) is None


def test_closed_route_wraps_around():
    """순환 코스에서는 한 바퀴 뒤의 횡단보도가 앞에 있는 것으로 보여야 한다."""
    g = CrosswalkGate([Spot(10.0, 14.0, 'CW1', False, [[(10.0, -5.0), (14.0, -5.0), (14.0, 5.0), (10.0, 5.0)]])],
                      200.0, True, CrosswalkConfig())
    person = Track(12.0, 1.0, CLASS_PEDESTRIAN)
    cmd = g.update(0.0, 180.0, [person])            # 코스 끝 — 20 m 뒤면 다시 10 m 지점이다
    assert cmd is not None and cmd.distance_m == pytest.approx(26.3)


def test_the_lowest_cap_wins_between_two_crossings():
    close = Spot(60.0, 64.0, 'A', False, [[(60.0, -5.0), (64.0, -5.0), (64.0, 5.0), (60.0, 5.0)]])
    g = CrosswalkGate([close, SPOT], 1000.0, False, CrosswalkConfig())
    people = [Track(62.0, 1.0, CLASS_PEDESTRIAN), Track(102.0, 9.0, CLASS_PEDESTRIAN)]
    cmd = g.update(0.0, 20.0, people)
    assert cmd.spot.idx == 'A' and cmd.reason == '보행자 횡단 중'


def test_passed_stop_line_creeps_out_instead_of_freezing():
    """정지선을 지나 선 채로 굳지 않는다 — 2026-09-21 K-City 에서 4 분 멈춰 있었다.

    멈추면 거리가 더 줄지 않아 pass_m 밖으로 못 나간다. 사람이 비켜 줄 때까지 영원히
    선다 — 그런데 우리가 횡단보도를 막고 있으니 사람도 못 건넌다.
    """
    g = gate()
    # 앞범퍼(98.0 + 3.7)가 정지선을 1.7 m 지났다.
    cmd = g.update(0.0, 98.0, [ON])
    assert cmd.distance_m < 0.0
    assert cmd.speed_cap_mps == pytest.approx(2.8)
    assert '빠져나간다' in cmd.reason


def test_stop_line_still_ahead_brings_us_to_a_halt():
    """지나기 전이면 예전 그대로 0 이다 — 위 수정이 정지를 없앤 것이 아니다."""
    g = gate()
    assert g.update(0.0, 96.3, [ON]).speed_cap_mps == 0.0       # 딱 정지선
    assert g.update(0.1, 95.5, [ON]).speed_cap_mps == 0.0       # 마진 안


def test_does_not_wait_forever_for_someone_who_never_crosses():
    """건너는 사람은 몇 초면 지나간다 — 25 분을 서 있었다면 그 사람은 안 건넌다.

    2026-09-21 K-City 실측: 같은 횡단보도(B319BS010052) 정지선 5.8 m 앞에서 25 분.
    인도에 선 사람이나 멈춘 NPC 를 '횡단 중'으로 읽은 것이다.
    """
    g = gate(stuck_sec=20.0)
    # 정지선 마진 안 — 완전 정지 판정이 선다.
    assert g.update(0.0, 95.5, [ON]).speed_cap_mps == 0.0
    assert g.update(19.0, 95.5, [ON]).speed_cap_mps == 0.0      # 아직 기다린다
    cmd = g.update(20.0, 95.5, [ON])
    assert cmd.speed_cap_mps == pytest.approx(2.8)
    assert '서행 통과' in cmd.reason


def test_stuck_timer_resets_when_the_way_clears():
    """한 번 풀리면 다시 20 초를 새로 센다 — 다음 사람에게는 처음부터 선다."""
    g = gate(stuck_sec=20.0)
    assert g.update(0.0, 95.5, [ON]).speed_cap_mps == 0.0
    g.update(5.0, 95.5, [])                                     # 사람이 사라졌다
    g.update(7.0, 95.5, [])                                     # clear_sec 도 지났다
    assert g.update(8.0, 95.5, [ON]).speed_cap_mps == 0.0
    assert g.update(20.0, 95.5, [ON]).speed_cap_mps == 0.0       # 8 s 부터 다시 센다
    assert g.update(28.0, 95.5, [ON]).speed_cap_mps == pytest.approx(2.8)
