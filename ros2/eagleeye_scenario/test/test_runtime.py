# -*- coding: utf-8 -*-
"""주입 구간 판정과 PATROL 추종 테스트 — 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_runtime.py -v
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.ad import obstacles  # noqa: E402
from eagleeye_scenario.ad import ObjectInfo  # noqa: E402
from eagleeye_scenario.mgeo.graph import cumulative_length  # noqa: E402
from eagleeye_scenario.mgeo.lanes import LaneMap  # noqa: E402
from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime.patrol import PatrolFollower  # noqa: E402
from eagleeye_scenario.runtime.runner import ScenarioRunner  # noqa: E402
from eagleeye_scenario.runtime.zones import POINT_ZONE_TOLERANCE, ZoneRunner  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def zone(kind, s0, s1, interval=3.0):
    z = cfgmod.normalize_zone({'type': kind, 'start': [0.0, 0.0], 'end': [1.0, 0.0],
                               'interval': interval})
    z['s_start'], z['s_end'] = float(s0), float(s1)
    return z


# ── 구간 판정 ──────────────────────────────────────────────
def test_fires_only_inside_the_zone():
    clock = Clock()
    runner = ZoneRunner([zone('HARD_BRAKE', 100.0, 200.0)], now=clock)
    assert runner.step(50.0) is None
    assert runner.step(150.0) is not None       # 들어가자마자 한 발
    assert runner.step(250.0) is None


def test_repeats_at_the_interval():
    clock = Clock()
    runner = ZoneRunner([zone('HARD_BRAKE', 0.0, 500.0, interval=3.0)], now=clock)
    assert runner.step(10.0) is not None
    clock.advance(1.0)
    assert runner.step(20.0) is None            # 아직 간격이 안 됐다
    clock.advance(2.5)
    assert runner.step(30.0) is not None


def test_point_zone_fires_once_when_passing():
    """구간 시작과 끝이 같으면 그 지점에서 한 발만 나간다 (b안)."""
    clock = Clock()
    runner = ZoneRunner([zone('HARD_BRAKE', 300.0, 300.0, interval=60.0)], now=clock)
    assert runner.step(200.0) is None
    assert runner.step(300.0) is not None
    clock.advance(0.1)
    assert runner.step(300.5) is None           # 간격이 남아 있어 다시 안 쏜다
    assert runner.step(400.0) is None


def test_point_zone_tolerance_covers_one_tick():
    """30 Hz 로 40 km/h 면 한 틱에 0.37 m 를 간다. 여유가 그보다 커야 놓치지 않는다."""
    assert POINT_ZONE_TOLERANCE > 40.0 / 3.6 / 30.0


def test_swerve_alternates_sign():
    """조향 외란은 좌우를 번갈아야 사행이 된다. 한쪽으로만 주면 이탈이다."""
    clock = Clock()
    runner = ZoneRunner([zone('SWERVE', 0.0, 1000.0, interval=1.0)], now=clock)
    signs = []
    for _ in range(4):
        shot = runner.step(100.0)
        assert shot is not None
        signs.append(math.copysign(1.0, shot['magnitude']))
        clock.advance(1.0)
    assert signs == [1.0, -1.0, 1.0, -1.0]


def test_non_alternating_keeps_sign():
    clock = Clock()
    runner = ZoneRunner([zone('HARD_BRAKE', 0.0, 1000.0, interval=1.0)], now=clock)
    for _ in range(3):
        assert runner.step(10.0)['magnitude'] > 0
        clock.advance(1.0)


def test_normal_driving_sends_nothing():
    """NONE 유형은 메시지를 만들지 않는다. 대조군이 생성기 흔적을 갖지 않게."""
    runner = ZoneRunner([zone('NONE', 0.0, 1000.0)])
    assert runner.zones == []
    assert runner.step(100.0) is None


def test_unprojected_zone_is_skipped():
    z = cfgmod.normalize_zone({'type': 'SWERVE', 'start': [0.0, 0.0]})
    z['s_start'] = z['s_end'] = None
    assert ZoneRunner([z]).zones == []


def test_leaving_and_returning_fires_again():
    """순환로에서 구간을 다시 지나면 간격을 기다리지 않고 바로 쏜다."""
    clock = Clock()
    runner = ZoneRunner([zone('HARD_BRAKE', 100.0, 200.0, interval=60.0)], now=clock)
    assert runner.step(150.0) is not None
    assert runner.step(500.0) is None           # 구간을 벗어났다
    clock.advance(1.0)
    assert runner.step(150.0) is not None       # 다시 들어오면 즉시


# ── PATROL 추종 ────────────────────────────────────────────
def straight_path(length=400.0, step=0.5):
    n = int(length / step) + 1
    return [[i * step, 0.0] for i in range(n)]


def test_closes_a_wide_gap():
    """간격이 벌어지면 가속한다."""
    path = straight_path()
    cum = cumulative_length(path)
    follower = PatrolFollower(path, cum, gap_m=25.0)
    # SUSPECT 는 100 m 지점, PATROL 은 0 m. 간격 100 m 로 목표보다 넓다
    cmd = follower.step((0.0, 0.0, 0.0, 40.0), 100.0, 40.0, dt=0.033)
    assert cmd['gap'] == pytest.approx(100.0, abs=1.0)
    assert cmd['target_kmh'] > 40.0
    assert cmd['throttle'] > 0.0


def test_brakes_when_too_close():
    path = straight_path()
    cum = cumulative_length(path)
    follower = PatrolFollower(path, cum, gap_m=25.0)
    cmd = follower.step((95.0, 0.0, 0.0, 60.0), 100.0, 30.0, dt=0.033)
    assert cmd['gap'] < 25.0
    assert cmd['target_kmh'] < 60.0
    assert cmd['brake'] > 0.0


def test_coasts_instead_of_braking_before_the_leader_starts():
    """선행차가 아직 안 나갔으면 제동 대신 타력주행으로 기다린다.

    제동하면 브레이크등이 켜진 채 두 대가 같이 서 있게 된다.
    """
    path = straight_path()
    cum = cumulative_length(path)
    follower = PatrolFollower(path, cum, gap_m=25.0)
    cmd = follower.step((0.0, 0.0, 0.0, 0.0), 30.0, 0.0, dt=0.033)
    assert cmd['coasting'] is True
    assert cmd['brake'] == 0.0
    assert cmd['throttle'] == 0.0


def test_steering_fades_at_standstill():
    """정지 상태에서 제자리 타각을 막는다."""
    path = straight_path()
    cum = cumulative_length(path)
    follower = PatrolFollower(path, cum, gap_m=25.0)
    # 경로에서 옆으로 벗어난 채 정지 / 주행
    stopped = follower.step((50.0, 3.0, 0.0, 0.0), 100.0, 40.0, dt=0.033)
    follower.last_gap = None
    moving = follower.step((50.0, 3.0, 0.0, 40.0), 100.0, 40.0, dt=0.033)
    assert abs(stopped['steer_rad']) < abs(moving['steer_rad'])


def test_gap_is_measured_along_the_path():
    """간격을 직선거리로 재면 곡선에서 실제 추종거리와 어긋난다.

    반경 50 m 에서 2 라디안을 돌면 호길이 100 m 에 직선거리는 84 m 다.
    곡선이 얕으면 둘의 차이가 작아 이 구분이 드러나지 않으므로 크게 잡는다.
    """
    r = 50.0
    path = [[r * math.cos(i * 0.002), r * math.sin(i * 0.002)] for i in range(1201)]
    cum = cumulative_length(path)
    follower = PatrolFollower(path, cum, gap_m=10.0)
    cmd = follower.step((path[0][0], path[0][1], 90.0, 30.0), cum[1000], 30.0, dt=0.033)
    straight = math.dist(path[0], path[1000])
    assert cmd['gap'] == pytest.approx(cum[1000], abs=1.0)
    assert cum[1000] == pytest.approx(100.0, abs=1.0)
    assert straight == pytest.approx(84.1, abs=1.0)
    assert cmd['gap'] > straight + 10.0


# ── PATROL 회피 ────────────────────────────────────────────
#
# PATROL 은 지정 경로를 따라갈 뿐이라, 회피가 없으면 그 경로 위에 놓인 NPC 를
# 그대로 들이받는다. SUSPECT 는 참값 AD 가 알아서 비껴가므로 같은 상황에서 두 차의
# 결과가 갈렸다. 여기서는 시뮬레이터 없이 "비껴가는가 · 못 비껴가면 서는가" 까지 본다.
def lane_map_for(points, left=True, right=True):
    """좌우 차선 변경 허가만 정해 둔 최소 LaneMap. MGeo 데이터 없이 쓴다."""
    links = {
        'L': {'idx': 'L', 'ego_lane': 2, 'width_start': 3.5,
              'can_move_left_lane': left, 'left_dst': 'LEFT',
              'can_move_right_lane': right, 'right_dst': 'RIGHT'},
        'LEFT': {'idx': 'LEFT', 'opp_traffic': False},
        'RIGHT': {'idx': 'RIGHT', 'opp_traffic': False},
    }
    return LaneMap(['L'] * len(points), links)


def patrol_with_avoidance(lane_map=None, gap_m=25.0):
    path = straight_path()
    return PatrolFollower(path, cumulative_length(path), gap_m=gap_m,
                          avoid=True, lane_map=lane_map)


def test_empty_road_leaves_the_follower_unchanged():
    """빈 도로에서 회피가 저절로 발동하면 추종 거동이 달라진다."""
    path = straight_path()
    cum = cumulative_length(path)
    plain = PatrolFollower(path, cum, gap_m=25.0)
    smart = PatrolFollower(path, cum, gap_m=25.0, avoid=True,
                           lane_map=lane_map_for(path))
    state, args = (0.0, 0.0, 0.0, 30.0), (100.0, 30.0)
    before = plain.step(state, *args, dt=0.033)
    after = smart.step(state, *args, dt=0.033, objects=[])
    assert after['avoid']['offset'] == 0.0
    assert after['avoid']['blocked'] is False
    assert after['throttle'] == pytest.approx(before['throttle'])
    assert after['steer_rad'] == pytest.approx(before['steer_rad'], abs=1e-9)


def test_steers_around_a_vehicle_on_the_path():
    """경로 위의 정지 차량을 비껴간다. 이게 없으면 부딪힌다."""
    follower = patrol_with_avoidance(lane_map_for(straight_path()))
    blocker = ObjectInfo(15.0, 0.0, 0.0, 1, name='npc_1')
    cmd = follower.step((0.0, 0.0, 0.0, 10.0), 100.0, 30.0, dt=0.033,
                        objects=[blocker])
    assert abs(cmd['avoid']['offset']) > 2.5     # collision_radius 를 넘겨야 지나간다
    assert cmd['avoid']['blocked'] is False
    assert abs(cmd['steer_rad']) > 0.0           # 조향도 그쪽으로 나가야 한다


def test_offset_never_exceeds_one_lane():
    """차선 폭을 넘겨 벌리면 옆 차선을 넘는다."""
    follower = patrol_with_avoidance(lane_map_for(straight_path()))
    blocker = ObjectInfo(15.0, 0.0, 0.0, 1, name='npc_1')
    cmd = follower.step((0.0, 0.0, 0.0, 10.0), 100.0, 30.0, dt=0.033,
                        objects=[blocker])
    assert abs(cmd['avoid']['offset']) <= 3.5


def test_only_moves_where_the_lane_allows():
    """차선 변경이 금지된 방향으로는 나가지 않는다. 갓길·반대 차로로 빠지면 안 된다."""
    follower = patrol_with_avoidance(lane_map_for(straight_path(), left=False))
    blocker = ObjectInfo(15.0, 0.0, 0.0, 1, name='npc_1')
    cmd = follower.step((0.0, 0.0, 0.0, 10.0), 100.0, 30.0, dt=0.033,
                        objects=[blocker])
    assert cmd['avoid']['offset'] < 0.0          # 법선이 좌측이라 음수가 우회피다
    assert cmd['steer_rad'] < 0.0


def test_brakes_when_there_is_no_way_around():
    """비껴갈 곳이 없으면 선다. 차선 정보가 없어 횡방향 회피가 꺼진 경우다."""
    follower = patrol_with_avoidance(lane_map=None)
    blocker = ObjectInfo(8.0, 0.0, 0.0, 1, name='npc_1')
    cmd = follower.step((0.0, 0.0, 0.0, 30.0), 100.0, 30.0, dt=0.033,
                        objects=[blocker])
    assert cmd['avoid']['lane'] is False
    assert cmd['target_kmh'] == 0.0
    assert cmd['brake'] > 0.5


# ── 회피 중 조향 진동 (2026-09-16 실측) ────────────────────
#
# runs/20260916-* 8 개 중 회피가 걸린 7 개 모두 회피 구간에서 조향이 좌우로 1.0 rad
# 을 오갔다. 회피가 안 걸린 1 개만 |steer| 최대 0.04 rad 였다. pure pursuit 의 분모가
# 전방주시거리의 **제곱**이어야 하는데 그냥 거리여서 지령이 거리 배(5~18 배)로
# 나갔다. 횡편차가 cm 단위인 평시에는 1~2 도라 드러나지 않다가, lattice 가 3.5 m
# 램프를 걸면 그대로 풀 락이 된다.
#
# 아래 두 테스트가 각각 "식이 맞는가" 와 "그래서 진동하지 않는가" 를 막는다.
# 기존 회피 테스트들은 조향의 **부호와 0 초과**만 봐서 10 배 과대 지령을 통과시켰다.
def test_steering_matches_the_reference_pure_pursuit():
    """같은 기하에서 `ad/pure_pursuit.py` 와 같은 조향이 나와야 한다.

    SUSPECT 는 그 모듈을 쓴다 (reference/morai_standard 사본). 두 차가 다른 조향
    법칙을 따르면 같은 상황에서 거동이 갈려 수집 데이터가 서로 다른 규칙을 담는다.

    남는 차이는 분모뿐이다 — 이쪽은 목표점까지의 실제 거리, 저쪽은 lfd 다.
    경로 간격(0.5 m)만큼의 차이라 5 % 안이다. 분모를 제곱하지 않으면 10 배가 된다.
    """
    from eagleeye_scenario.ad import PurePursuit
    from eagleeye_scenario.ad import VehicleState

    path = straight_path()
    follower = PatrolFollower(path, cumulative_length(path), gap_m=25.0)
    kmh = 40.0
    lfd = follower.cfg['ld_base'] + follower.cfg['ld_gain'] * (kmh / 3.6)
    reference = PurePursuit(lfd_gain=lfd / (kmh / 3.6),
                            wheelbase=follower.cfg['wheelbase'],
                            min_lfd=0.1, max_lfd=100.0)
    for lateral in (0.2, 1.0, 2.0, 3.5):
        local_path = local_path_of(path)
        mine = follower._pure_pursuit(0.0, lateral, 0.0, kmh, 0.0,
                                      driving_path=local_path)
        reference.path = local_path
        reference.vehicle_state = VehicleState(0.0, lateral, 0.0, kmh / 3.6)
        assert mine == pytest.approx(reference.calculate_steering_angle(), rel=0.05), (
            '횡편차 %.1f m 에서 참값 AD 와 조향이 다르다' % lateral)


def test_avoidance_does_not_oscillate_the_steering():
    """정지 NPC 를 비껴가는 동안 조향이 좌우로 뒤집히면 안 된다.

    실측에서는 추월 시점 부근부터 몇 초간 좌우로 흔들렸다. 같은 상황을 자전거
    모델로 돌리면 최대 68.7 도 · 부호 반전 3 회로 3.15 m 에서 더 못 벌리던 것이,
    식을 고치면 22.9 도 · 0 회로 3.5 m 를 벌리고 복귀한다.
    """
    from eagleeye_scenario.ad import ControlInput
    from test_ad_driver import Bicycle

    hz, kmh = 30.0, 50.0
    path = [[i * 0.5, 0.0] for i in range(2401)]        # 직선 1.2 km
    follower = PatrolFollower(path, cumulative_length(path), gap_m=12.0,
                              avoid=True, lane_map=lane_map_for(path))
    car = Bicycle(0.0, 0.0, 0.0, follower.cfg['wheelbase'], hz)
    car.v = kmh / 3.6
    objects = [ObjectInfo(120.0, 0.0, 0.0, 1, name='정지 NPC')]

    sus_s, steers, offsets = 12.0, [], []
    for _ in range(int(20 * hz)):
        sus_s += (kmh / 3.6) / hz
        cmd = follower.step((car.x, car.y, math.degrees(car.yaw), car.v * 3.6),
                            sus_s, kmh, 1.0 / hz, objects=objects)
        car.step(ControlInput(cmd['throttle'] - cmd['brake'], cmd['steer_rad']))
        steers.append(cmd['steer_rad'])
        offsets.append(cmd['avoid']['offset'])

    assert max(abs(o) for o in offsets) > 2.5, '회피를 아예 안 했다'
    # 한쪽으로 3 도를 넘겨 꺾은 뒤 반대쪽으로 3 도를 넘겨 꺾는 것이 진동이다.
    flips = [i for i, (a, b) in enumerate(zip(steers, steers[1:]))
             if a * b < 0 and (abs(a) > math.radians(3.0) or abs(b) > math.radians(3.0))]
    assert not flips, '조향이 %d 번 뒤집혔다' % len(flips)
    assert max(abs(s) for s in steers) < math.radians(35.0), (
        '조향 지령이 최대 조향각을 넘겼다 (%.1f 도)'
        % math.degrees(max(abs(s) for s in steers)))


def test_obstacle_beats_the_gap_target():
    """간격을 벌리려고 가속하는 중이어도 앞이 막혔으면 그쪽이 이긴다."""
    follower = patrol_with_avoidance(lane_map=None)
    blocker = ObjectInfo(8.0, 0.0, 0.0, 1, name='npc_1')
    # 간격 100 m — 간격 제어만 보면 최대로 가속할 상황이다
    cmd = follower.step((0.0, 0.0, 0.0, 20.0), 100.0, 40.0, dt=0.033,
                        objects=[blocker])
    assert cmd['throttle'] == 0.0
    assert cmd['brake'] > 0.0


def test_does_not_coast_into_an_obstacle():
    """선행차를 기다리는 타력주행이 장애물 앞에서는 제동으로 바뀌어야 한다.

    안 그러면 브레이크를 놓은 채 굴러가 앞차를 들이받는다.
    """
    follower = patrol_with_avoidance(lane_map=None)
    blocker = ObjectInfo(8.0, 0.0, 0.0, 1, name='npc_1')
    cmd = follower.step((0.0, 0.0, 0.0, 10.0), 30.0, 0.0, dt=0.033,
                        objects=[blocker])
    assert cmd['coasting'] is False
    assert cmd['brake'] > 0.0


def test_avoidance_stays_off_when_switched_off():
    """끄면 예전 그대로다. 켠 주행과 끈 주행을 같은 경로에서 비교할 수 있어야 한다."""
    path = straight_path()
    follower = PatrolFollower(path, cumulative_length(path), gap_m=25.0)
    blocker = ObjectInfo(8.0, 0.0, 0.0, 1, name='npc_1')
    cmd = follower.step((0.0, 0.0, 0.0, 30.0), 100.0, 30.0, dt=0.033,
                        objects=[blocker])
    assert follower.avoiding is False
    assert cmd['avoid'] is None
    assert cmd['throttle'] > 0.0                 # 장애물을 못 본다 (그래서 부딪힌다)


# ── 회피 대상 고르기 ───────────────────────────────────────
def actor(x, y, kind='OBJECT_TYPE_VEHICLE'):
    return {'transform': {'location': {'x': x, 'y': y, 'z': 0.0}},
            'velocity': {'x': 0.0},
            'actor_info': {'id': {'value': 'x'}, 'object_type': kind}}


def test_patrol_does_not_treat_the_suspect_as_an_obstacle():
    """따라갈 차를 장애물로 보면 옆으로 비껴가거나 그 앞에서 선다."""
    runner = ScenarioRunner(None)
    runner.patrol_id = 'Ego'            # 주행 루프는 resolve_patrol 로 정해진 뒤 돈다
    states = {'Ego': actor(0.0, 0.0), '1': actor(30.0, 0.0),
              'npc_1': actor(15.0, 0.0)}
    names = [o.name for o in runner._objects(states, runner.patrol_id,
                                             runner.suspect_id)]
    assert names == ['npc_1']


def test_suspect_still_sees_everything_but_itself():
    """SUSPECT 쪽 목록은 그대로다. PATROL 은 뒤에 있어도 넘긴다."""
    runner = ScenarioRunner(None)
    states = {'Ego': actor(0.0, 0.0), '1': actor(30.0, 0.0),
              'npc_1': actor(15.0, 0.0)}
    names = sorted(o.name for o in runner._objects(states))
    assert names == ['Ego', 'npc_1']


# ── 회피 계획에 넘길 장애물 고르기 ─────────────────────────
#
# 멀리 앞서가는 차 한 대가 기준 경로 복귀를 막던 문제 (2026-09-15 실측,
# runs/20260915-134459-scenario — 경로 246 m 중 242 m 까지 오프셋 3.5 유지).
def local_path_of(points, start=0, count=100):
    from eagleeye_scenario.ad import Point
    return [Point(p[0], p[1]) for p in points[start:start + count]]


def ego_at(x=0.0, y=0.0, kmh=30.0):
    from eagleeye_scenario.ad import VehicleState
    return VehicleState(x, y, 0.0, kmh / 3.6)


def test_far_ahead_traffic_is_not_a_lattice_obstacle():
    """계획 지평 밖의 차는 어떤 후보 경로와도 충돌할 수 없다. 넘기면 복귀만 막는다."""
    path = straight_path()
    follower = patrol_with_avoidance(lane_map_for(path))
    near = ObjectInfo(15.0, 0.0, 0.0, 1, name='가까운 차')
    far = ObjectInfo(300.0, 0.0, 0.0, 1, name='멀리 앞서가는 차')
    kept = obstacles.for_lattice(follower.lattice, local_path_of(path),
                                 [near, far], ego_at())
    assert [o.name for o in kept] == ['가까운 차']


def test_traffic_moving_at_our_speed_is_not_an_avoid_target():
    """앞서 달리는 차를 비껴가면 추월이 된다. 정상 주행 데이터에 섞이면 안 된다.

    lattice 는 장애물의 속도를 보지 않으므로, 지평을 70 m 로 늘린 뒤에는 이 게이트가
    없으면 40 km/h 로 달리다 30 km/h 앞차를 추월한다 (실측).
    """
    path = straight_path()
    follower = patrol_with_avoidance(lane_map_for(path))
    stopped = ObjectInfo(30.0, 0.0, 0.0, 1, name='정지차')
    rolling = ObjectInfo(40.0, 0.0, 30.0 / 3.6, 1, name='30 km/h 앞차')
    kept = obstacles.for_lattice(follower.lattice, local_path_of(path),
                                 [stopped, rolling], ego_at(kmh=40.0))
    assert [o.name for o in kept] == ['정지차']


def test_a_stopped_car_stays_a_target_even_when_we_crawl():
    """비율만 쓰면 내가 느릴 때 정지 차량까지 빠진다. 하한이 그것을 막는다."""
    path = straight_path()
    follower = patrol_with_avoidance(lane_map_for(path))
    stopped = ObjectInfo(20.0, 0.0, 0.0, 1, name='정지차')
    kept = obstacles.for_lattice(follower.lattice, local_path_of(path),
                                 [stopped], ego_at(kmh=2.0))
    assert [o.name for o in kept] == ['정지차']


def test_objects_outside_the_candidate_corridor_are_dropped():
    """후보가 닿을 수 있는 폭(최대 오프셋 + 충돌반경) 밖은 뺀다."""
    path = straight_path()
    follower = patrol_with_avoidance(lane_map_for(path))
    same_lane = ObjectInfo(15.0, 0.0, 0.0, 1, name='같은 차로')
    next_lane = ObjectInfo(15.0, -3.5, 0.0, 1, name='옆 차로')     # 후보가 닿는다
    far_side = ObjectInfo(15.0, -9.0, 0.0, 1, name='갓길 밖')      # 닿지 못한다
    kept = obstacles.for_lattice(follower.lattice, local_path_of(path),
                                 [same_lane, next_lane, far_side], ego_at(),
                                 lane=None)
    assert [o.name for o in kept] == ['같은 차로', '옆 차로']


def test_returns_to_the_reference_path_after_passing_the_obstacle():
    """장애물을 지나치면 기준 경로로 돌아온다 — **멀리 앞서가는 차가 있어도.**

    이 테스트가 막는 것이 실측에서 난 증상이다. 거르지 않으면 100 m 앞 NPC 한 대가
    복귀 분기(`if not obstacles`)를 끝까지 막아 좌측 차로에 굳는다.
    """
    from eagleeye_scenario.ad import ControlInput
    from test_ad_driver import Bicycle

    hz = 30.0
    path = [[i * 0.5, 0.0] for i in range(2401)]        # 직선 1.2 km
    follower = PatrolFollower(path, cumulative_length(path), gap_m=25.0,
                              avoid=True, lane_map=lane_map_for(path))
    car = Bicycle(0.0, 0.0, 0.0, follower.cfg['wheelbase'], hz)
    car.v = 30.0 / 3.6
    objects = [ObjectInfo(120.0, 0.0, 0.0, 1, name='경로 위 정지차'),
               ObjectInfo(1000.0, 0.0, 0.0, 1, name='멀리 앞서가는 차')]

    sus_s, offsets = 25.0, []
    for _ in range(int(45 * hz)):
        sus_s += (30.0 / 3.6) / hz
        cmd = follower.step((car.x, car.y, math.degrees(car.yaw), car.v * 3.6),
                            sus_s, 30.0, 1.0 / hz, objects=objects)
        car.step(ControlInput(cmd['throttle'] - cmd['brake'], cmd['steer_rad']))
        offsets.append(cmd['avoid']['offset'])

    assert max(abs(o) for o in offsets) > 2.5, '회피를 아예 안 했다'
    assert car.x > 200.0, '장애물을 지나가지 못했다'
    assert abs(car.y) < 0.5, '기준 경로로 돌아오지 않았다 (횡편차 %.2f m)' % car.y
    assert offsets[-1] == 0.0


# ── 종방향 — 추돌 (2026-09-15 실측) ────────────────────────
#
# runs/20260915-152750-scenario — SUSPECT 가 NPC 앞에서 2 km/h 로 줄었는데 PATROL 이
# 간격 10 m 지정에 2.0 m 까지 붙어 추돌했다. 원인 둘, 아래 두 테스트가 각각 막는다.
def test_arc_length_is_continuous_between_path_points():
    """s 가 경로점에 스냅하면 접근속도가 ±6~8 m/s 의 가짜 값으로 튄다.

    그 잡음이 kd_gap 항에 실려 목표 속도를 0~77 km/h 로 흔들었다.
    """
    path = straight_path()
    follower = PatrolFollower(path, cumulative_length(path), gap_m=25.0)
    s0, _ = follower.project(10.00, 0.0)
    s1, _ = follower.project(10.10, 0.0)          # 경로 간격(0.5 m)보다 작게 움직인다
    assert s1 - s0 == pytest.approx(0.10, abs=0.02)


def test_zero_target_never_commands_throttle():
    """목표가 0 인데 스로틀이 나가면 선행차를 들이받는다.

    예전 적분 조건(`abs(error) < 5`)은 목표가 흔들릴 때 **가속하는 쪽 오차만**
    쌓아서, 목표 0 에 스로틀 1.0 을 내보냈다.
    """
    path = straight_path()
    follower = PatrolFollower(path, cumulative_length(path), gap_m=25.0)
    for _ in range(600):                          # 20초간 목표가 현재보다 높은 구간
        follower._longitudinal(40.0, 30.0, 1 / 30.0, coasting=False)
    throttle, brake = follower._longitudinal(0.0, 30.0, 1 / 30.0, coasting=False)
    assert throttle == 0.0, '목표 0 인데 스로틀 %.2f 가 나갔다' % throttle
    assert brake > 0.5


def _follow(suspect_kmh_at, seconds, gap_m=25.0, hz=30.0):
    """SUSPECT 가 주어진 속도 프로파일로 경로를 갈 때 PATROL 을 따라 붙인다."""
    from eagleeye_scenario.ad import ControlInput
    from test_ad_driver import Bicycle

    path = [[i * 0.5, 0.0] for i in range(2401)]          # 직선 1.2 km
    follower = PatrolFollower(path, cumulative_length(path), gap_m=gap_m)
    car = Bicycle(0.0, 0.0, 0.0, follower.cfg['wheelbase'], hz)
    car.v = suspect_kmh_at(0.0) / 3.6
    sus_s, gaps = gap_m, []
    for i in range(int(seconds * hz)):
        kmh = suspect_kmh_at(i / hz)
        sus_s += (kmh / 3.6) / hz
        cmd = follower.step((car.x, car.y, math.degrees(car.yaw), car.v * 3.6),
                            sus_s, kmh, 1.0 / hz)
        car.step(ControlInput(cmd['throttle'] - cmd['brake'], cmd['steer_rad']))
        gaps.append(cmd['gap'])
    return gaps, car


def test_gap_settles_on_the_setting():
    """정속 추종에서 간격이 지정값에 수렴해야 한다.

    s 가 계단으로 뛰던 동안에는 스로틀과 제동이 매 틱 뒤집히면서 간격이 지정값
    위쪽(25 m 지정에 43 m)에 물렸다.
    """
    gaps, _car = _follow(lambda t: 30.0, seconds=60.0, gap_m=25.0)
    assert gaps[-1] == pytest.approx(25.0, abs=1.0)


def test_does_not_rear_end_a_stopping_leader():
    """선행차가 급정지해도 들이받지 않는다. PATROL 은 SUSPECT 를 ACC 로 보지 않으므로
    이 판단은 간격 제어가 혼자 해야 한다."""
    def profile(t):
        if t < 20.0:
            return 30.0
        return max(0.0, 30.0 * (1.0 - (t - 20.0) / 3.0))

    gaps, car = _follow(profile, seconds=45.0, gap_m=25.0)
    after = gaps[int(20.0 * 30):]
    assert min(after) > 5.0, '간격이 %.1f m 까지 좁혀졌다' % min(after)
    assert car.v * 3.6 < 1.0, 'PATROL 이 멈추지 않았다'


def test_unknown_transport_is_refused():
    """오타 하나가 조용히 전송을 바꾸면 안 된다.

    2026-09-15 실측 — `suspect.transport:=grp` 가 gRPC 대신 ROS 2 를 타서 아무도
    SUSPECT 를 몰지 않았고, 두 차가 기어 D 크리핑(2 km/h)으로 굴러간 기록만 남았다.
    """
    with pytest.raises(ValueError):
        ScenarioRunner(None, suspect_transport='grp')
    for ok in ('ros2', 'grpc'):
        ScenarioRunner(None, suspect_transport=ok)


# ── 회피 시작 거리 (관리 페이지 손잡이) ────────────────────
def test_avoid_start_is_configurable():
    """관리 페이지 값이 실제 계획 지평으로 내려가야 한다."""
    path = straight_path()
    cum = cumulative_length(path)
    near = PatrolFollower(path, cum, gap_m=25.0, avoid=True,
                          lane_map=lane_map_for(path), avoid_start_m=30.0)
    far = PatrolFollower(path, cum, gap_m=25.0, avoid=True,
                         lane_map=lane_map_for(path), avoid_start_m=80.0)
    assert near.local_count == 60          # 0.5 m 간격에서 30 m
    assert far.local_count == 160          # 80 m
    assert len(near._local_path(0)) < len(far._local_path(0))


def test_avoid_start_reaches_only_that_far():
    """지정 거리 밖의 장애물은 회피 계획에 들어오지 않는다."""
    path = straight_path()
    follower = PatrolFollower(path, cumulative_length(path), gap_m=25.0, avoid=True,
                              lane_map=lane_map_for(path), avoid_start_m=30.0)
    inside = ObjectInfo(25.0, 0.0, 0.0, 1, name='창 안')
    outside = ObjectInfo(60.0, 0.0, 0.0, 1, name='창 밖')
    kept = obstacles.for_lattice(follower.lattice, follower._local_path(0),
                                 [inside, outside], ego_at())
    assert [o.name for o in kept] == ['창 안']


def test_config_rejects_an_impossible_avoid_start():
    for bad in (5.0, 500.0):
        with pytest.raises(cfgmod.ConfigError):
            cfgmod.normalize({'avoid_start_m': bad})
    assert cfgmod.normalize({'avoid_start_m': 45})['avoid_start_m'] == 45.0
    assert cfgmod.new_config()['avoid_start_m'] == 50.0


def test_runner_converts_metres_to_path_points():
    """경로 간격은 맵·설정마다 다르다. 미터를 점 개수로 환산해 내려보낸다."""
    assert ScenarioRunner._points_for([0.0, 0.5, 1.0, 1.5], 1.0) == 3
    dense = [i * 0.5 for i in range(201)]        # 0.5 m 간격
    assert ScenarioRunner._points_for(dense, 50.0) == 100
    sparse = [i * 2.0 for i in range(201)]       # 2.0 m 간격
    assert ScenarioRunner._points_for(sparse, 50.0) == 25
