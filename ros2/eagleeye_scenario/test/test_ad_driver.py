# -*- coding: utf-8 -*-
"""참값 AD 이식본 검증 — 자전거 모델로 실제 KIAPI 경로를 달려 본다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_ad_driver.py -v

시뮬레이터 없이 확인할 수 있는 것은 "제어 루프가 경로를 따라가는가" 까지다.
MORAI 차량 동역학과는 다르므로 절대 수치를 믿지 않고, 이식본이 원본과 같은
코드인지와 경로 추종이 성립하는지만 본다.
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.ad.driver import DEFAULTS, SuspectDriver  # noqa: E402
from eagleeye_scenario.ad import VehicleState  # noqa: E402
from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError  # noqa: E402


class Bicycle:
    """자전거 모델. MORAI 를 흉내 낸 것이 아니라 제어 루프를 돌려 보기 위한 것이다."""

    def __init__(self, x, y, yaw_rad, wheelbase, hz):
        self.x, self.y, self.yaw, self.v = x, y, yaw_rad, 0.0
        self.wheelbase = wheelbase
        self.dt = 1.0 / hz

    def step(self, control):
        # throttle/brake 를 가속도로 거칠게 옮긴다 (실측 제동 9.09 m/s^2 를 참고)
        accel = control.accel * 3.0 - control.brake * 9.09
        self.v = max(0.0, self.v + accel * self.dt)
        self.yaw += (self.v / self.wheelbase) * math.tan(control.steering_angle) * self.dt
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        return VehicleState(self.x, self.y, self.yaw, self.v)


def _route():
    try:
        graph = LinkGraph('R_KR_PG_KIAPI')
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)
    return graph.shortest_path('A119AR140249', 'A119AR140241',
                               close_loop=True, point_spacing=0.5)


def _drive(params=None, seconds=60.0):
    route = _route()
    points = route['points']
    driver = SuspectDriver(points, dict(params or {}, is_closed_path=True))

    hz = DEFAULTS['sampling_rate']
    yaw = math.atan2(points[5][1] - points[0][1], points[5][0] - points[0][0])
    car = Bicycle(points[0][0], points[0][1], yaw, driver.cfg['wheelbase'], hz)

    state = VehicleState(car.x, car.y, car.yaw, 0.0)
    deviations = []
    for _ in range(int(seconds * hz)):
        control, _local = driver.execute(state, [], [])
        state = car.step(control)
        wp = driver.path_manager.current_waypoint
        deviations.append(math.dist(points[wp], (state.position.x, state.position.y)))
    return driver, state, deviations


def test_driving_modules_are_the_originals_not_copies():
    """주행 모듈을 **원본에서 가져오는지.** 사본을 다시 만들면 여기서 걸린다.

    예전에는 원본 모듈 열 개를 `ad/` 로 복사하고 "import 줄만 달라야 한다" 를
    검사했다. 그 검사가 통과하는 동안에도 사본은 벌어졌다 — 원본에 새 모듈이
    생기면(`steering_filter.py`) 짝이 없어 비교 목록에 들어가지도 않기 때문이다.
    그래서 같은지 재는 대신 **한 벌인지**를 잰다.
    """
    import eagleeye_scenario.ad as adpkg

    for name in ('PathManager', 'Pid', 'PurePursuit', 'AdaptiveCruiseControl',
                 'ForwardObjectDetector', 'LatticePlanner', 'Point',
                 'VehicleState', 'ObjectInfo', 'ControlInput'):
        module = getattr(adpkg, name).__module__
        assert module.startswith('morai_standard.'), (
            '%s 가 원본이 아니라 %s 에서 온다' % (name, module))

    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ad_dir = os.path.join(here, 'eagleeye_scenario', 'ad')
    # 여기 있어도 되는 것은 **원본을 감싸거나 원본에 넣을 것을 만드는** 파일뿐이다.
    #   driver     원본 `AutonomousDriving` 을 감싼다
    #   lattice    원본 `LatticePlanner` 를 상속해 규칙만 얹는다 (S15P21A205-241)
    #   obstacles  원본에 넘길 장애물 목록을 만든다
    #   stoplines  원본에 넘길 정지선 지도를 만든다 (S15P21A205-232)
    # 원본 모듈을 베껴 온 파일이 늘면 여기서 걸린다.
    ours = {f for f in os.listdir(ad_dir) if f.endswith('.py')}
    assert ours == {'__init__.py', 'driver.py', 'lattice.py',
                    'obstacles.py', 'stoplines.py'}, (
        'ad/ 에 우리 것이 아닌 파일이 있다: %s' % sorted(ours))


def test_drives_along_the_path():
    """경로를 따라가는지. 자전거 모델이라 절대 수치가 아니라 성립 여부만 본다."""
    driver, state, deviations = _drive()
    assert state.velocity > 5.0, '차가 출발하지 못했다'
    assert max(deviations) < 3.0, '경로에서 %.2f m 벗어났다' % max(deviations)
    assert driver.target_velocity is not None


def test_new_path_resets_the_follower():
    """경로를 갈아 끼우면 추종 상태와 적분항이 초기화되는지."""
    route = _route()
    driver = SuspectDriver(route['points'], {'is_closed_path': True})
    state = VehicleState(route['points'][0][0], route['points'][0][1], 0.0, 5.0)
    for _ in range(30):
        driver.execute(state, [], [])
    assert driver.path_manager.current_waypoint is not None

    driver.set_path(route['points'][500:1500])
    assert driver.path_manager.current_waypoint is None
    assert driver.pid.integral_error == 0
    assert driver.pid.previous_value is None


def test_short_path_is_rejected():
    with pytest.raises(ValueError, match='최소 2개'):
        SuspectDriver([[0.0, 0.0]])


def test_no_impairment_knob():
    """조향 지연·과보정 손잡이를 다시 달지 않았는지.

    폐루프 출력에 지연을 걸면 등급이 매겨지는 거동이 아니라 안정성 절벽이 된다.
    자전거 모델 실측 — 지연 0.2 s 까지 효과 없음(0.62 m), 0.4 s 배율 1.2 에서 347 m.
    이상주행 생성기는 gRPC SetVehicleDisturbance 하나로 유지한다.
    """
    assert 'reaction_delay_s' not in DEFAULTS
    assert 'overshoot_gain' not in DEFAULTS
    driver = SuspectDriver([[float(i), 0.0] for i in range(20)])
    assert not hasattr(driver, '_impair')


# 종방향 특성. **SUSPECT(G80)를 계단 입력으로 잰 값이다** (S15P21A205-242,
# 2026-09-24, `scripts/measure_longitudinal.py` · 계단 11개 · R^2 0.962).
#
#   dv/dt = 1.765 * throttle - 9.141 * brake - 0.0532 * v - 0.0871   [m/s^2]
#
# 제동 계수에는 독립 검증이 있다 — 풀브레이크 실측 9.09, 원본 적합 9.4 와 맞는다.
# 어긋난 것은 스로틀 이득이다. 여기 있던 5.1 은 원본 PID 가 맞춰진 **2017_Kia_Sorento**
# 의 값인데(`control/pid.py`), 이 파일은 그것을 "우리 SUSPECT 를 되푼 값" 이라고
# 적어 두고 있었다. SUSPECT 는 G80 이고 같은 스로틀에 그 1/2.9 만큼만 가속한다.
#
# **이 파일이 2026-09-15 에 기각한 적합이 사실 맞았다.** 그때 SUSPECT 주행 기록에서
# 나온 a = 1.405 u - 0.151 v + 0.658 을 "좁은 구간의 국소 선형화" 로 보고 버렸고,
# 거기서 나오는 full throttle 상한 49 km/h 를 "차의 성질이 아니라 적합의 성질" 이라고
# 적었다. 이번에 개루프로 직접 재 보니 이득은 정말 1.7 대였고, 아무 제한도 걸지 않은
# SUSPECT 는 스로틀 0.5·0.7·1.0 셋 다 48.8~49.0 km/h 에서 멎었다 (동역학 속도 제한을
# 명시해서 걸면 75 km/h 까지 간다). 49 는 적합의 성질이 아니라 차의 성질이었다.
PLANT_THROTTLE = 1.765      # throttle 1.0 이 만드는 가속도 [m/s^2]
PLANT_BRAKE = 9.141         # brake 1.0 이 만드는 감속도 [m/s^2]
PLANT_DRAG = 0.0532         # 속도 비례 저항 [1/s]
PLANT_ROLL = 0.0871         # 구름 저항 [m/s^2]


def _cruise(target_kmh, seconds=60.0, gains=None):
    """참값 AD 의 종방향 게인으로 위 특성을 몰아 보고 (최고속도, 끝속도) 를 돌려준다.

    게인은 **원본 설정에서 읽는다** (`ad/driver.py:ad_config`). 여기 베껴 적으면
    원본이 게인을 고쳐도 이 테스트는 옛 값으로 통과한다.
    """
    from eagleeye_scenario.ad import Pid
    from eagleeye_scenario.ad.driver import ad_config

    config = dict(ad_config()['control']['pid'], **(gains or {}))
    hz = DEFAULTS['sampling_rate']
    pid = Pid(sampling_time=1.0 / hz, **config)
    dt, v, peak = 1.0 / hz, 0.0, 0.0
    for _ in range(int(seconds * hz)):
        u = pid.get_output(target_kmh / 3.6, v)
        accel = ((PLANT_THROTTLE * u if u >= 0.0 else PLANT_BRAKE * u)
                 - PLANT_DRAG * v - PLANT_ROLL)
        v = max(0.0, v + accel * dt)
        peak = max(peak, v)
    return peak * 3.6, v * 3.6


def test_reaches_the_target_speed():
    """설정한 목표 속도에 실제로 도달하는지.

    P 항만으로는 못 간다. 오차가 사라지는 곳이 아니라 `p_gain x 오차` 가 필요
    throttle 과 같아지는 곳에 선다 — 이 특성에서 40 km/h 유지에 필요한 throttle 은
    0.727 인데 p_gain 0.075 로 그것을 내려면 오차가 9.7 m/s = 35 km/h 여야 한다.
    한때 우리 사본이 i_gain 을 100 배 키워(0.0001 -> 0.01) 그 몫을 적분에 맡겼는데,
    원본은 차량 모델을 거꾸로 풀어 필요한 throttle 을 **미리 넣는** 쪽으로 풀었다
    (`control/pid.py` 의 feedforward, S15P21A205-125). 지금은 그쪽을 쓴다.

    **그래서 이 테스트는 계수가 차와 맞는지도 같이 잰다.** 모델의 역이므로 계수가
    틀린 만큼 그대로 미달로 남는다 — 스로틀 이득을 Sorento 값(5.1)으로 두었을 때
    설정 40 km/h 가 34.8 km/h, 60 이 55.0 에 정착한 것이 그것이다 (실측 2026-09-24,
    S15P21A205-242).

    **오차를 절대량으로 본다.** 이 차의 스로틀 -> 힘 관계가 볼록해서(0.15~0.50 구간
    기울기 1.7 · 0.50~0.90 구간 3.9) feedforward 의 직선 하나로 20~60 을 다 맞출 수
    없다. 20 쪽이 조금 넘치고 60 쪽이 조금 모자라는 배분을 골랐고, 그 폭이 여기
    적힌 한도다. 실차도 같은 모양이다 — 40 -> 40.7 · 50 -> 49.5 · 60 -> 57.7.
    """
    for target in (20.0, 30.0, 40.0, 50.0, 60.0):
        peak, final = _cruise(target)
        assert abs(final - target) <= 2.0, (
            '%.0f km/h 설정인데 %.1f km/h 로 정착한다' % (target, final))
        # 정착값 **위로** 튀는 것만 오버슈트로 본다. 정착값 자체가 목표에서 벗어난
        # 몫은 위에서 이미 본다 — 둘을 한 자에 재면 어느 쪽이 깨졌는지 모른다.
        assert peak - final <= 1.5, (
            '%.0f km/h 설정에서 %.1f km/h 까지 튀었다 (정착 %.1f)'
            % (target, peak, final))


def test_without_feedforward_it_would_not_reach_it():
    """위 테스트가 실제로 feedforward 를 지키는지 — 빼면 실패해야 한다.

    통과만 보면 특성 모델이 관대해서 통과한 것인지 알 수 없다. feedforward 를
    끄면 i_gain 0.0001 만 남아 40 km/h 설정이 26 km/h 대에 서는 것을 고정해 둔다.
    """
    for target in (20.0, 30.0, 40.0):
        _, final = _cruise(target, gains={'throttle_per_accel': None,
                                          'brake_per_decel': None})
        assert target - final > 3.0, (
            '%.0f km/h 설정에서 feedforward 없이 %.1f km/h 까지 갔다 '
            '— 특성 모델을 의심할 것' % (target, final))


# ── 속도 프로파일 (원본 재동기, S15P21A205-124) ──────────────

def _profile_of(driver):
    return driver.path_manager.velocity_profile


def test_profile_has_one_entry_per_point():
    """프로파일과 경로점이 1:1 인지.

    `get_local_path` 가 경로점 번호로 프로파일을 읽고, 원본이 새로 들인
    `_limit_deceleration` 이 같은 번호로 `self.path` 를 짚는다. 어긋나면 주행 중
    IndexError 로 죽는다.
    """
    for size in (20, 21, 49, 50, 51, 400):
        driver = SuspectDriver([[float(i) * 0.5, 0.0] for i in range(size)])
        assert len(_profile_of(driver)) == size, '경로 %d 점' % size


def test_short_path_is_rejected_before_it_can_crash():
    """창보다 짧은 경로는 프로파일을 만들기 전에 막는지.

    관리 페이지에서 가까운 두 점을 고르면 닿는 자리다. 예전에는 경로보다 긴
    프로파일이 조용히 만들어졌고(3 점 -> 50 개), 아무도 그 여분을 읽지 않아
    넘어갔다. 원본이 프로파일 번호로 경로를 짚기 시작하면서 IndexError 가 된다.
    """
    with pytest.raises(ValueError, match='최소 20 개'):
        SuspectDriver([[float(i), 0.0] for i in range(19)])


def test_curvature_window_shrinks_for_a_short_route():
    """설정한 창이 경로보다 크면 줄여서 넘기는지. 긴 경로에서는 설정 그대로다."""
    assert DEFAULTS['window_size'] == 25      # 원본 config.json 의 값
    driver = SuspectDriver([[float(i), 0.0] for i in range(400)])
    assert driver._profile_window(400) == 25
    assert driver._profile_window(30) == 15      # 30 // 2
    assert driver._profile_window(20) == 10      # 하한


def test_deceleration_in_the_profile_is_limited():
    """경로 끝의 0 까지 감속이 한계 안에서 이어지는지 (원본 S15P21A205-124).

    예전에는 끝 10 점에서 갑자기 0 이었다. 2.36 m 간격이면 23.6 m 만에 서라는
    뜻이라 40 km/h 에서 필요 감속이 2.6 m/s^2, 풀브레이크로 겨우 맞추던 자리다.
    회전 앞에서도 같은 일이 생겨 원본은 51 km/h 로 진입해 중앙선을 넘었다.
    """
    from eagleeye_scenario.ad import PathManager

    spacing = 2.36
    driver = SuspectDriver([[float(i) * spacing, 0.0] for i in range(200)],
                           {'max_velocity': 40.0})
    profile = _profile_of(driver)

    assert profile[-1] == 0.0, '경로 끝에서 서야 한다'
    assert profile[-11] < 40.0 / 3.6, (
        '끝 10 점 앞이 아직 최고속도다 — 감속 한계가 걸리지 않았다')

    worst = max((profile[i] ** 2 - profile[i + 1] ** 2) / (2.0 * spacing)
                for i in range(len(profile) - 1))
    assert worst <= PathManager.DECEL_LIMIT + 1e-6, (
        '프로파일이 %.2f m/s^2 감속을 요구한다 (한계 %.2f)'
        % (worst, PathManager.DECEL_LIMIT))
