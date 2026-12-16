# -*- coding: utf-8 -*-
"""회피(lattice) 결합 검증 — 자전거 모델로 KIAPI 경로를 달리며 장애물을 놓는다.

시뮬레이터 없이 확인할 수 있는 것은 "회피가 켜지고 꺼지는 조건이 맞는가" 와
"장애물을 만나면 횡방향으로 비껴가는가" 까지다. 절대 수치는 MORAI 동역학과
다르므로 믿지 않는다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_avoidance.py -v
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.ad.driver import DEFAULTS, SuspectDriver  # noqa: E402
from eagleeye_scenario.ad import ObjectInfo  # noqa: E402
from eagleeye_scenario.ad import VehicleState  # noqa: E402
from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError  # noqa: E402
from eagleeye_scenario.mgeo.lanes import LaneMap  # noqa: E402

from test_ad_driver import Bicycle  # noqa: E402
from test_runtime import lane_map_for  # noqa: E402


@pytest.fixture(scope='module')
def route():
    try:
        graph = LinkGraph('R_KR_PG_KIAPI')
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)
    r = graph.shortest_path('A119AR140249', 'A119AR140241',
                            close_loop=True, point_spacing=0.5)
    r['lane_map'] = LaneMap(r['link_of_point'], graph.links, is_closed=True)
    return r


# ── 켜고 끄는 조건 ──────────────────────────────────────────
def test_avoidance_is_off_without_lane_info(route):
    """**원본과 반대다.** 원본은 차선 정보가 없으면 방향 제한 없이 회피한다.

    우리 구조에서 차선 정보가 비는 경우는 ROS 2 전송뿐이고, 거기서 폴백이
    발동하면 갓길과 반대 차로를 구분하지 못한 채 벌린다.
    """
    driver = SuspectDriver(None, {'is_closed_path': True})
    driver.set_path(route['points'], is_closed_path=True, lane_map=None)
    # 계획기 자체는 만들어지지만 경로에 붙이지 않는다 (`driver._gate_avoidance`).
    assert driver.lattice_planner is None
    assert driver.overtake_planner is None         # 추월도 차선 정보가 있어야 한다
    state = VehicleState(route['points'][0][0], route['points'][0][1], 0.0, 5.0)
    driver.execute(state, [], [])
    assert driver.current_lane is None


def test_avoidance_is_off_when_switched_off(route):
    driver = SuspectDriver(None, {'is_closed_path': True, 'avoid': False})
    driver.set_path(route['points'], is_closed_path=True,
                    lane_map=route['lane_map'])
    assert driver.lattice_planner is None


def test_env_var_disables_one_run(route, monkeypatch):
    """설정을 고쳤다 되돌리지 않아도 켠 주행과 끈 주행을 비교할 수 있어야 한다.

    **경로까지 깔고 확인한다.** 경로가 없으면 계획기가 아직 없어서(원본 객체를
    경로가 올 때 만든다) 무엇을 껐는지와 무관하게 None 이 나온다.
    """
    monkeypatch.setenv('MORAI_AVOID', '0')
    monkeypatch.setenv('MORAI_OVERTAKE', '0')
    driver = SuspectDriver(None, {'is_closed_path': True, 'avoid': True,
                                  'overtake': True})
    driver.set_path(route['points'], is_closed_path=True,
                    lane_map=route['lane_map'])
    assert driver.lattice_planner is None
    assert driver.overtake_planner is None


def test_lane_info_is_read_when_available(route):
    driver = SuspectDriver(None, {'is_closed_path': True})
    driver.set_path(route['points'], is_closed_path=True,
                    lane_map=route['lane_map'])
    state = VehicleState(route['points'][0][0], route['points'][0][1], 0.0, 5.0)
    driver.execute(state, [], [])
    assert driver.current_lane is not None
    assert driver.current_lane.width == 3.5


# ── 실제 주행 ───────────────────────────────────────────────
def _drive(route, obstacle_at=None, avoid=True, seconds=25.0):
    """경로를 달린다. obstacle_at 을 주면 그 점 번호에 정지 차량을 놓는다.

    오프셋과 속도 상한은 **둘 중 지금 경로를 맡은 쪽**에서 읽는다. 원본은 느린
    앞차를 만나면 추월 기동(`overtake_planner`)이 맡고 그동안 회피(lattice)를
    쉬게 하므로, lattice 만 보면 차가 3.5 m 옆에 있는데 0 이 기록된다.
    """
    points = route['points']
    driver = SuspectDriver(None, {'is_closed_path': True, 'avoid': avoid,
                                  'max_velocity': 30.0})
    driver.set_path(points, is_closed_path=True,
                    lane_map=route['lane_map'] if avoid else None)

    hz = DEFAULTS['sampling_rate']
    yaw = math.atan2(points[5][1] - points[0][1], points[5][0] - points[0][0])
    car = Bicycle(points[0][0], points[0][1], yaw, driver.cfg['wheelbase'], hz)
    state = VehicleState(car.x, car.y, car.yaw, 0.0)

    objects = []
    if obstacle_at is not None:
        ox, oy = points[obstacle_at]
        objects = [ObjectInfo(ox, oy, 0.0, 1, name='blocker')]

    offsets, deviations, speeds, limits = [], [], [], []
    for _ in range(int(seconds * hz)):
        control, _path = driver.execute(state, objects, [])
        state = car.step(control)
        wp = driver.path_manager.current_waypoint
        deviations.append(math.dist(points[wp], (state.position.x, state.position.y)))
        speeds.append(state.velocity)
        offset, limit = _lateral_state(driver)
        if offset is not None:
            offsets.append(offset)
            limits.append(limit)
    return driver, offsets, deviations, speeds, limits


def _lateral_state(driver):
    """지금 경로를 옆으로 민 양과 그 기동이 건 속도 상한. 둘 다 없으면 (None, None)."""
    overtake = driver.overtake_planner
    if overtake is not None and overtake.active:
        return overtake.offset, overtake.speed_limit
    lattice = driver.lattice_planner
    if lattice is not None:
        return lattice.selected_offset, lattice.speed_limit
    return None, None


def test_no_obstacle_means_no_lateral_offset(route):
    """빈 도로에서 회피가 저절로 발동하면 정상 주행 데이터가 오염된다."""
    _driver, offsets, deviations, _speeds, _lim = _drive(route)
    assert max(abs(o) for o in offsets) == 0.0
    assert max(deviations) < 2.0


def test_stopped_vehicle_triggers_a_lateral_offset(route):
    """앞을 막은 정지 차량을 만나면 옆으로 비껴간다.

    누가 비껴가는지는 묻지 않는다 — 원본은 느린 앞차를 추월 기동으로, 그 밖을
    회피(lattice)로 다룬다. 여기서 재는 것은 "옆으로 벌어졌는가" 다.
    """
    _driver, offsets, _dev, _speeds, _lim = _drive(route, obstacle_at=260)
    assert max(abs(o) for o in offsets) > 0.5


def test_offset_never_exceeds_one_lane(route):
    """차선 폭 3.5 m 를 넘겨 벌리면 옆 차선을 넘는다."""
    _driver, offsets, _dev, _speeds, _lim = _drive(route, obstacle_at=260)
    assert max(abs(o) for o in offsets) <= 3.5


def test_avoidance_limits_speed_while_manoeuvring(route):
    """기동 중에는 속도 상한이 실제로 걸려야 한다.

    ACC 는 선택된 경로로 판단하는데 그 경로에는 장애물이 없으므로 프로파일
    속도를 그대로 내준다. 그대로 가속하면 계획한 궤적을 못 따라간다.
    """
    _driver, offsets, _dev, _speeds, limits = _drive(route, obstacle_at=260)
    assert any(abs(o) > 0.0 for o in offsets)
    applied = [x for x in limits if x is not None]
    assert applied, '기동 중에 속도 상한이 한 번도 걸리지 않았다'
    assert min(applied) > 0.0


def test_without_avoidance_the_car_stays_on_the_reference_path(route):
    """회피를 끄면 기준 경로를 벗어나지 않는다. 앞차는 ACC 가 감속으로 처리한다."""
    driver, _offsets, deviations, speeds, _lim = _drive(
        route, obstacle_at=260, avoid=False)
    assert driver.lattice_planner is None
    assert max(deviations) < 2.0
    assert min(speeds) < 1.0            # 장애물 앞에서 선다


# ── 기준 경로 복귀 ──────────────────────────────────────────
#
# **실측 경로를 쓰지 않는다.** KIAPI 주력 루프는 곡률이 커서 경로상 멀리 앞에 둔
# 차가 금세 차량 후방으로 넘어가 버린다 — 증상이 재현되지 않는다. 문제가 난 실제
# 주행(runs/20260915-134459-scenario)은 거의 직선인 246 m 구간이었으므로 그쪽에
# 맞춘다.
def test_returns_to_the_path_even_with_traffic_far_ahead():
    """장애물을 지나치면 기준 경로로 돌아온다 — 멀리 앞서가는 차가 있어도.

    `lattice_planner` 는 전방의 객체를 **거리 제한 없이** 장애물로 세고, 그 목록이
    비어야만 복귀 램프를 만든다. 그래서 거르지 않고 넘기면 멀리 앞서가는 차 한 대가
    복귀를 영영 막았다 — 실측에서 경로 246 m 중 242 m 를 옆 차로로 달렸다.
    예전에는 `ad/obstacles.py` 가 그 목록을 걸러 막았다.

    **지금은 다른 이유로 돌아온다.** 이 자리의 기동을 추월 계획기가 맡고
    (`planning/overtake_planner.py`, S15P21A205-140) 그쪽은 `look_ahead` 80 m 안의
    앞차만 보고 자기 복귀 램프를 그린다. 1 km 앞의 차는 애초에 기동에 들어오지
    않는다. 그래서 필터 없이도 이 증상이 나지 않는다.

    남은 자리는 `ad/lattice.py` 가 막았다 (S15P21A205-241) — **lattice 가 스스로
    오프셋을 냈을 때**(추월이 맡지 않는 객체, 예컨대 옆 차로에 붙은 차)는 멀리
    앞서가는 차가 여전히 복귀를 막았다. 아래 `test_traffic_far_ahead_*` 가 그
    자리를 직접 잰다.
    """
    hz = DEFAULTS['sampling_rate']
    points = [[i * 0.5, 0.0] for i in range(2401)]        # 직선 1.2 km
    driver = SuspectDriver(None, {'is_closed_path': False, 'max_velocity': 30.0})
    driver.set_path(points, is_closed_path=False, lane_map=lane_map_for(points))

    car = Bicycle(0.0, 0.0, 0.0, driver.cfg['wheelbase'], hz)
    state = VehicleState(car.x, car.y, car.yaw, 0.0)
    objects = [ObjectInfo(120.0, 0.0, 0.0, 1, name='경로 위 정지차'),
               ObjectInfo(1000.0, 0.0, 0.0, 1, name='멀리 앞서가는 차')]

    offsets = []
    for _ in range(int(45 * hz)):
        control, _path = driver.execute(state, objects, [])
        state = car.step(control)
        offset, _limit = _lateral_state(driver)
        offsets.append(0.0 if offset is None else offset)

    assert max(abs(o) for o in offsets) > 0.5, '비껴가기를 아예 안 했다'
    assert car.x > 200.0, '장애물을 지나가지 못했다'
    assert abs(car.y) < 0.5, '기준 경로로 돌아오지 않았다 (횡편차 %.2f m)' % car.y
    assert offsets[-1] == 0.0


# ── 회피 속도 제한 해제 (obstacles.speed_limit) ──────────────

class _FakePlanner:
    """제한값과 충돌 반경만 있는 플래너. 판정에 그 둘만 쓰는지 드러낸다."""

    def __init__(self, speed_limit=1.0, collision_radius=2.5):
        self.speed_limit = speed_limit
        self.collision_radius = collision_radius


def _at(x, y, yaw=0.0, kmh=36.0):
    return VehicleState(x, y, yaw, kmh / 3.6)


# x 축을 따라 곧게 뻗은 기준 경로. 횡방향은 y 다.
_STRAIGHT = [(float(i), 0.0) for i in range(0, 120, 2)]


def test_limit_is_released_once_we_are_clear():
    """옆으로 충돌 반경만큼 벌어졌으면 제한을 쓰지 않는다.

    다 비켜난 뒤의 상한은 추종 오차를 0 으로 나눈 값이다. 실측
    (`runs/20260915-171741-scenario`)에서 SUSPECT 는 남은 횡방향 0.20 m · 램프
    0.80 m 로 5.9 km/h 를, PATROL 은 4.2 km/h 를 요구받아 36 -> 5 km/h 로 뭉개졌다.
    """
    from eagleeye_scenario.ad import obstacles

    planner = _FakePlanner(speed_limit=1.0)          # 3.6 km/h
    npc = ObjectInfo(20.0, 0.0, 0.0, 1)              # 경로 위, 20 m 앞
    assert obstacles.speed_limit(planner, _STRAIGHT, [npc], _at(0.0, 2.6)) is None


def test_limit_still_applies_while_we_are_not_clear_yet():
    """아직 덜 벌어졌으면 제한은 그대로 나간다 — 기동 중 가속을 막는 것이 원래 목적이다."""
    from eagleeye_scenario.ad import obstacles

    planner = _FakePlanner(speed_limit=1.0)
    npc = ObjectInfo(20.0, 0.0, 0.0, 1)
    assert obstacles.speed_limit(planner, _STRAIGHT, [npc], _at(0.0, 2.4)) == 1.0
    assert obstacles.speed_limit(planner, _STRAIGHT, [npc], _at(0.0, 0.0)) == 1.0


def test_clearance_is_lateral_not_distance():
    """종방향 거리는 보지 않는다.

    거리로 재면 50 m 앞에 있는 장애물은 늘 '멀다' 가 되어 기동 중에도 제한이
    풀린다. 반대로 옆으로 다 벌어졌는데 아직 5 m 앞이면 제한이 남는다.
    """
    from eagleeye_scenario.ad import obstacles

    planner = _FakePlanner(speed_limit=1.0)
    far_ahead_same_lane = ObjectInfo(50.0, 0.0, 0.0, 1)
    assert obstacles.speed_limit(planner, _STRAIGHT, [far_ahead_same_lane], _at(0.0, 0.0)) == 1.0

    close_but_beside = ObjectInfo(5.0, 0.0, 0.0, 1)
    assert obstacles.speed_limit(planner, _STRAIGHT, [close_but_beside], _at(0.0, 3.5)) is None


def test_heading_does_not_fake_a_clearance():
    """헤딩이 틀어져도 판정이 흔들리지 않는지.

    차체 기준으로 재면 30 m 앞 장애물은 헤딩 5 도만으로 횡방향 2.6 m 가 되어
    제 차로에 그대로 있는데도 "비켰다" 가 된다. 첫 구현이 그랬고, 실제 기록을
    다시 돌려 보니 해제가 t=12.6 이 아니라 t=11.2 에 일어났다.
    """
    from eagleeye_scenario.ad import obstacles

    planner = _FakePlanner(speed_limit=1.0)
    npc = ObjectInfo(30.0, 0.0, 0.0, 1)
    tilted = _at(0.0, 0.0, yaw=math.radians(5.0))
    assert obstacles.speed_limit(planner, _STRAIGHT, [npc], tilted) == 1.0


def test_nothing_to_avoid_leaves_the_planner_value_alone():
    """거를 대상이 없으면 플래너가 낸 값을 그대로 돌려준다."""
    from eagleeye_scenario.ad import obstacles

    assert obstacles.speed_limit(_FakePlanner(speed_limit=None), _STRAIGHT, [], _at(0.0, 0.0)) is None
    assert obstacles.speed_limit(_FakePlanner(speed_limit=2.0), _STRAIGHT, [], _at(0.0, 0.0)) == 2.0


def test_the_nearest_obstacle_decides():
    """여러 대면 가장 가까운(횡방향) 것이 판정한다 — 하나라도 못 비켰으면 제한이 남는다."""
    from eagleeye_scenario.ad import obstacles

    planner = _FakePlanner(speed_limit=1.0)
    objects = [ObjectInfo(20.0, 0.0, 0.0, 1),        # 횡 3.0 (비켰다)
               ObjectInfo(30.0, 1.5, 0.0, 1)]        # 횡 1.5 (아직)
    assert obstacles.speed_limit(planner, _STRAIGHT, objects, _at(0.0, 3.0)) == 1.0


# ── 전방의 차가 차선 유지를 망가뜨리지 않는가 (S15P21A205-241) ──
#
# 원본 `plan()` 은 전방에 객체가 하나라도 있으면 비껴가지 않더라도 후보 생성
# 경로를 타고, 그 후보는 **차가 지금 있는 자리에서 시작한다**. 지금 횡편차가
# 그대로 경로에 실려 나가 pure pursuit 이 그만큼을 오차로 보지 못한다.
#
#   실측 runs/20260924-194457-scenario (주입 이벤트 0건 = 정상 주행)
#     횡 +19.7 m · +27.5 m 떨어진 다른 도로의 NPC 둘이 전방 반평면에 있는 동안
#     cte 가 0 -> -1.117 m 로 단조 증가했고, 전방이 빈 뒤에야 -0.15 m 로 안정했다.
#     화면에서는 차가 차선 경계선에 붙어 달리는 것으로 보인다.
#
# 아래 둘은 같은 상황을 자전거 모델로 만든다. 초기 횡편차를 주고, 전방에 차를
# 두었을 때와 두지 않았을 때 그 오차가 같은 속도로 줄어드는지를 잰다.

def _straight_driver(offset_m):
    """직선 경로 위, 기준선에서 `offset_m` 만큼 옆에 놓인 차."""
    hz = DEFAULTS['sampling_rate']
    points = [[i * 0.5, 0.0] for i in range(1601)]        # 직선 800 m
    driver = SuspectDriver(None, {'is_closed_path': False, 'max_velocity': 40.0})
    driver.set_path(points, is_closed_path=False, lane_map=lane_map_for(points))
    car = Bicycle(0.0, offset_m, 0.0, driver.cfg['wheelbase'], hz)
    return driver, car, VehicleState(car.x, car.y, car.yaw, 0.0), hz


def _settle_time(objects, offset_m=0.5, seconds=30.0):
    """횡편차가 0.1 m 안으로 처음 들어오는 시각 [s]. 끝까지 못 들어오면 None."""
    driver, car, state, hz = _straight_driver(offset_m)
    for i in range(int(seconds * hz)):
        control, _path = driver.execute(state, list(objects), [])
        state = car.step(control)
        if car.v > 1.0 and abs(car.y) < 0.1:
            return i / hz
    return None


def test_traffic_far_ahead_does_not_slow_the_lane_keeping():
    """멀리 앞서가는 차가 있어도 횡편차가 없을 때와 같은 속도로 줄어야 한다.

    고치기 전에는 1.0 s -> 11.4 s 로 11 배 느려졌다. 오차가 줄지 않는 동안 차는
    차선 경계선에 붙어 달린다.
    """
    empty = _settle_time([])
    assert empty is not None, '빈 도로에서조차 기준 경로로 돌아오지 못했다'

    far = _settle_time([ObjectInfo(300.0, 0.0, 0.0, 1, name='300 m 앞 앞차')])
    assert far is not None, '멀리 앞선 차 한 대가 차선 복귀를 막았다'
    assert far <= empty + 0.5, ('전방 차 때문에 복귀가 느려졌다 '
                               '(빈 도로 %.2f s -> %.2f s)' % (empty, far))


def test_traffic_in_another_lane_does_not_slow_the_lane_keeping():
    """옆 도로를 달리는 차도 마찬가지다 — 실측에서 횡 20~38 m 짜리였다."""
    empty = _settle_time([])
    beside = _settle_time([ObjectInfo(60.0, 27.5, 0.0, 1, name='옆 도로'),
                           ObjectInfo(80.0, 19.7, 0.0, 1, name='옆 도로')])
    assert beside is not None, '옆 도로의 차가 차선 복귀를 막았다'
    assert beside <= empty + 0.5, ('옆 도로의 차 때문에 복귀가 느려졌다 '
                                   '(빈 도로 %.2f s -> %.2f s)' % (empty, beside))


def test_a_blocking_car_is_still_avoided():
    """거르고 나서도 **경로를 막은 차는 그대로 비껴간다.** 필터가 과하면 안 된다."""
    driver, car, state, hz = _straight_driver(0.0)
    blocker = [ObjectInfo(120.0, 0.0, 0.0, 1, name='경로 위 정지차')]
    offsets = []
    for _ in range(int(40 * hz)):
        control, _path = driver.execute(state, blocker, [])
        state = car.step(control)
        offset, _limit = _lateral_state(driver)
        offsets.append(0.0 if offset is None else offset)
    assert max(abs(o) for o in offsets) > 0.5, '비껴가기를 아예 안 했다'
    assert car.x > 200.0, '장애물을 지나가지 못했다'
    assert abs(car.y) < 0.5, '기준 경로로 돌아오지 않았다 (횡편차 %.2f m)' % car.y


def test_speed_limit_is_dropped_when_not_manoeuvring():
    """비껴가지 않는데 속도 상한이 남으면, 그것은 추종 오차로 만든 상한이다."""
    driver, car, state, hz = _straight_driver(0.5)
    ahead = [ObjectInfo(300.0, 0.0, 0.0, 1, name='300 m 앞 앞차')]
    for _ in range(int(5 * hz)):
        control, _path = driver.execute(state, ahead, [])
        state = car.step(control)
        if driver.lattice_planner.selected_offset == 0.0:
            assert driver.lattice_planner.speed_limit is None, \
                '비껴가지 않는데 속도 상한이 걸렸다'
