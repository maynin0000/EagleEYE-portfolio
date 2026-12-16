# -*- coding: utf-8 -*-
"""SUSPECT 신호 정지 검증 — 정지선 지도가 있어야 적색에 선다(S15P21A205-232).

    cd ros2/eagleeye_scenario && python -m pytest test/test_suspect_stop_line.py -v

시뮬레이터 없이 볼 수 있는 것은 여기까지다.

    · 경로 위 정지선을 찾고 그 정지선을 맡은 신호를 붙이는가 (KIAPI 실제 지도)
    · 정지선 지도를 넘겨야 `StopLinePlanner` 가 세워지는가 — **이것이 빠져 있던
      것이 이 티켓이다.** 넘기지 않으면 적색을 그냥 지나간다
    · 적색에 정지선 근처에서 서고, 녹색에는 지나가는가

정지 위치의 절대 수치는 믿지 않는다. 자전거 모델은 MORAI 동역학이 아니라 제어
루프를 돌려 보기 위한 것이다 (`test_ad_driver.py` 와 같은 전제). 실제 정지 위치는
원본이 실측해 두었다 — ROUTE_B 에서 앞범퍼 0.6~1.3 m 앞
(`planning/stop_line_planner.py` 머리말).

**판정 자체의 충실도는 여기서 보지 않는다.** 먼 빨간불 · 늦은 신호 · 황색 딜레마는
`ros2/scripts/check_stop_line.py` 가 주행 기록에 맞춘 차량 모델로 확인한다
(S15P21A205-126). 여기서 보는 것은 그 판정기에 **재료가 닿는가** 다.
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.ad import VehicleState, stoplines  # noqa: E402
from eagleeye_scenario.ad.driver import SuspectDriver  # noqa: E402
from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError, map_dir  # noqa: E402

MAP = 'R_KR_PG_KIAPI'
# 원본 설정의 ROUTE_B. 정지선이 있는 경로다 (`config/config.json`).
ROUTE_B = ('A119AR140083', 'A119AR140194')
# 같은 설정의 ROUTE_A. 신호 교차로를 지나지 않아 정지선이 없다 — 대조군이다.
ROUTE_A = ('A119AR140249', 'A119AR140241')
SPACING = 0.5
HZ = 30.0
RED, GREEN = 1, 16


class Bicycle:
    """자전거 모델. `test_ad_driver.py` 의 것과 같다 — 제어 루프를 돌려 보기 위한 것이다."""

    def __init__(self, x, y, yaw_rad, wheelbase, hz, velocity=0.0):
        self.x, self.y, self.yaw, self.v = x, y, yaw_rad, velocity
        self.wheelbase = wheelbase
        self.dt = 1.0 / hz

    def step(self, control):
        accel = control.accel * 3.0 - control.brake * 9.09
        self.v = max(0.0, self.v + accel * self.dt)
        self.yaw += (self.v / self.wheelbase) * math.tan(control.steering_angle) * self.dt
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        return VehicleState(self.x, self.y, self.yaw, self.v)


def _graph():
    try:
        return LinkGraph(MAP)
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)


def _route(nodes):
    graph = _graph()
    return graph, graph.shortest_path(nodes[0], nodes[1], close_loop=True,
                                      point_spacing=SPACING)


def _stop_line_map(nodes=ROUTE_B):
    graph, route = _route(nodes)
    smap = stoplines.build(graph.dir, route['points'], route['link_of_point'],
                           is_closed=route['closed'])
    return route, smap


def _drive_to_light(smap, route, color, with_map=True, approach_m=80.0,
                    seconds=30.0, entry_mps=8.0):
    """첫 정지선 `approach_m` 앞에서 출발해 그 신호를 보며 달린다.

    돌려주는 것은 (드라이버, 마지막 상태, 경로 거리, 본 판정) 이다. 경로 거리는
    정지선의 `s` 와 같은 자로 잰 값이라 바로 견줄 수 있다. 판정은 **지나온 것을
    모아** 돌려준다 — 정지선을 지나고 나면 그 정지선은 `ahead` 에서 빠져 마지막
    판정이 빈 문자열이 되기 때문이다.
    """
    points = route['points']
    line = smap.stop_lines[0]
    driver = SuspectDriver(params={'is_closed_path': True, 'max_velocity': 30.0})
    driver.set_path(points, is_closed_path=True,
                    stop_line_map=smap if with_map else None)

    index = int((line.s - approach_m) / SPACING)
    yaw = math.atan2(points[index + 5][1] - points[index][1],
                     points[index + 5][0] - points[index][0])
    car = Bicycle(points[index][0], points[index][1], yaw,
                  driver.cfg['wheelbase'], HZ, velocity=entry_mps)
    state = VehicleState(car.x, car.y, car.yaw, car.v)
    light = [line.light_ids[0], color]
    seen = set()
    for tick in range(int(seconds * HZ)):
        control, _local = driver.execute(state, [], light)
        state = car.step(control)
        planner = driver.stop_line_planner
        if planner is not None and planner.state:
            seen.add(planner.state)
        if state.velocity < 0.05 and tick > 2 * HZ:
            break
    s = smap.position_s(driver.path_manager.current_waypoint,
                        state.position.x, state.position.y)
    return driver, state, s, seen


# ── 정지선 지도 ─────────────────────────────────────────────
def test_route_b_stop_lines_carry_lights():
    """경로 위 정지선을 찾고, 그 정지선을 맡은 신호를 붙인다.

    원본이 ROUTE_B 에서 세 곳을 확인해 두었다 (2026-09-15,
    `mgeo/stop_line_map.py` 머리말). 신호가 붙지 않은 정지선도 하나 있다 —
    그것까지 세는 것이 맞다. 정지선은 있는데 신호가 없으면 서지 않을 뿐이다.
    """
    _route_b, smap = _stop_line_map()
    assert len(smap.stop_lines) >= 3
    with_lights = [line for line in smap.stop_lines if line.light_ids]
    assert len(with_lights) >= 3
    # s 는 경로를 따라 단조 증가해야 한다. `ahead` 가 이 순서에 기댄다.
    assert [line.s for line in smap.stop_lines] == sorted(
        line.s for line in smap.stop_lines)


def test_route_without_signals_has_no_stop_lines():
    """신호 교차로를 지나지 않는 경로에는 정지선이 없다. 그래도 주행은 선다."""
    _route_a, smap = _stop_line_map(ROUTE_A)
    assert smap.stop_lines == []


def test_build_refuses_mismatched_labels():
    """점과 꼬리표 개수가 어긋나면 만들지 않는다.

    한 칸만 밀려도 엉뚱한 링크의 신호가 정지선에 붙는데, 그것은 주행 중에
    "왜 안 서지" 로만 드러난다. 만들 때 끊는 편이 낫다.
    """
    _graph_, route = _route(ROUTE_B)
    with pytest.raises(ValueError):
        stoplines.build(map_dir(MAP), route['points'],
                        route['link_of_point'][:-1])


def test_build_refuses_a_folder_that_is_not_there():
    with pytest.raises(ValueError):
        stoplines.build(os.path.join(os.sep, '없는', '폴더'), [[0, 0], [1, 0]],
                        ['L', 'L'])


# ── 링크 꼬리표 전송 ────────────────────────────────────────
def test_pack_round_trips_and_shrinks():
    """묶어 보낸 꼬리표가 원래대로 돌아오고, 줄어든다.

    ROS 파라미터로 실어 나르는 유일한 이유가 크기다 — 점마다 한 줄이면 경로
    하나가 수십 KB 다 (`ad/stoplines.pack`).
    """
    _graph_, route = _route(ROUTE_B)
    labels = route['link_of_point']
    packed = stoplines.pack(labels)
    assert stoplines.unpack(packed) == labels
    assert len(packed) < len(labels) / 10


def test_pack_keeps_links_that_come_back():
    """같은 링크가 떨어져 두 번 나오면 두 묶음이다. 합치면 순서가 깨진다."""
    labels = ['A', 'A', 'B', 'A']
    assert stoplines.pack(labels) == ['A*2', 'B*1', 'A*1']
    assert stoplines.unpack(stoplines.pack(labels)) == labels


def test_unpack_refuses_a_line_it_cannot_read():
    with pytest.raises(ValueError):
        stoplines.unpack(['A219AR140049'])
    with pytest.raises(ValueError):
        stoplines.unpack(['A219AR140049*여섯'])


# ── 주행 ────────────────────────────────────────────────────
def test_planner_is_built_only_with_the_map():
    """정지선 지도를 넘겨야 `StopLinePlanner` 가 선다. **이 티켓의 고갱이다.**"""
    route, smap = _stop_line_map()
    with_map = SuspectDriver(params={'is_closed_path': True})
    with_map.set_path(route['points'], is_closed_path=True, stop_line_map=smap)
    assert with_map.stop_line_planner is not None

    without = SuspectDriver(params={'is_closed_path': True})
    without.set_path(route['points'], is_closed_path=True)
    assert without.stop_line_planner is None


def test_red_light_stops_near_the_stop_line():
    route, smap = _stop_line_map()
    line = smap.stop_lines[0]
    driver, state, s, seen = _drive_to_light(smap, route, RED)

    assert state.velocity < 0.3, '적색인데 서지 않았다'
    assert driver.stop_line_planner.state == 'hold'
    assert 'stop' in seen, '감속 없이 섰다 — 정지선을 보고 선 것이 아니다'
    # 자전거 모델의 제동이 MORAI 와 다르므로 몇 m 는 봐 준다. 보려는 것은
    # "그 정지선에서 섰는가" 이지 정지 위치의 정확도가 아니다.
    assert abs(s - line.s) < 5.0, '정지선에서 %.1f m 떨어진 곳에 섰다' % (s - line.s)


def test_green_light_does_not_stop():
    route, smap = _stop_line_map()
    line = smap.stop_lines[0]
    driver, state, s, seen = _drive_to_light(smap, route, GREEN, seconds=20.0)

    assert state.velocity > 3.0, '녹색인데 멈췄다'
    assert seen == {'go'}, '녹색인데 진행 말고 다른 판정이 나왔다: %s' % sorted(seen)
    assert s > line.s, '녹색인데 정지선을 넘지 못했다'


def test_without_the_map_it_runs_the_red_light():
    """이 티켓 전의 동작. 고친 것이 되돌아가면 여기서 걸린다.

    `stop_line_map` 이 없으면 신호는 ACC 로 넘어가는데, ACC 가 볼
    `traffic_light_list` 가 비어 있어 아무 일도 일어나지 않는다
    (`perception/forward_object_detector.py` 의 `static_object_list`).
    """
    route, smap = _stop_line_map()
    line = smap.stop_lines[0]
    driver, state, s, _seen = _drive_to_light(smap, route, RED, with_map=False,
                                             seconds=20.0)

    assert driver.stop_line_planner is None
    assert state.velocity > 3.0
    assert s > line.s, '정지선 지도 없이도 섰다면 이 시험이 뜻을 잃는다'


# ── gRPC 폴백의 신호 읽기 ───────────────────────────────────
class _FakeDriver:
    """`next_light_id` 가 보는 자리만 채운 참값 AD. 실제 정지선 지도를 쓴다."""

    class _Planner:
        def __init__(self, smap, look_ahead):
            self.stop_line_map = smap
            self.look_ahead = look_ahead

    class _Manager:
        def __init__(self, waypoint):
            self.current_waypoint = waypoint

    def __init__(self, smap, waypoint, look_ahead=80.0):
        self.stop_line_planner = self._Planner(smap, look_ahead)
        self.path_manager = self._Manager(waypoint)


def _runner():
    from eagleeye_scenario.runtime import runner as runner_mod
    return runner_mod, runner_mod.ScenarioRunner(
        sim=object(), rate_hz=30.0, log=lambda *_: None,
        suspect_transport='grpc')


def _at(route, smap, index_offset_m):
    """첫 정지선에서 `index_offset_m` 만큼 앞에 선 가짜 드라이버와 그 좌표."""
    line = smap.stop_lines[0]
    index = int((line.s - index_offset_m) / SPACING)
    point = route['points'][index]
    return _FakeDriver(smap, index), point[0], point[1]


def test_next_light_id_finds_the_light_of_the_stop_line_ahead():
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 40.0)
    assert stoplines.next_light_id(driver, x, y) == smap.stop_lines[0].light_ids[0]


def test_next_light_id_is_none_without_a_planner():
    driver = _FakeDriver(None, 0)
    driver.stop_line_planner = None
    assert stoplines.next_light_id(driver, 0.0, 0.0) is None


def test_next_light_id_is_none_when_nothing_is_close():
    """`look_ahead` 밖의 정지선은 보지 않는다. 멀리 있는 신호를 미리 읽지 않는다."""
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 200.0)
    assert stoplines.next_light_id(driver, x, y) is None


def test_traffic_light_reads_once_then_throttles(monkeypatch):
    """같은 신호를 매 틱 묻지 않는다 — 주행 명령이 같은 락에서 밀린다."""
    runner_mod, run = _runner()
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 40.0)
    calls = []
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (calls.append(lid), (True, RED))[1])

    first = run._traffic_light(driver, x, y)
    assert first == [smap.stop_lines[0].light_ids[0], RED]
    for _ in range(20):
        assert run._traffic_light(driver, x, y) == first
    assert len(calls) == 1


def test_traffic_light_drops_a_colour_read_for_another_light(monkeypatch):
    """앞에 있는 신호가 바뀌면 들고 있던 색을 버린다.

    참값 AD 는 id 로 맡은 정지선을 되찾는다. 엉뚱한 id 를 주면 그 정지선을 못
    찾고 **그냥 지나간다** — 읽기가 실패했을 때 가장 조용히 틀리는 자리다.
    """
    runner_mod, run = _runner()
    route, smap = _stop_line_map()
    near, x, y = _at(route, smap, 40.0)
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (True, RED))
    assert run._traffic_light(near, x, y)[0] == smap.stop_lines[0].light_ids[0]

    # 다음 정지선 앞으로 옮기고, 그 신호는 못 읽는다고 한다.
    line = smap.stop_lines[1]
    index = int((line.s - 40.0) / SPACING)
    point = route['points'][index]
    later = _FakeDriver(smap, index)
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (False, None))
    assert run._traffic_light(later, point[0], point[1]) == []


def test_traffic_light_gives_up_on_a_light_it_cannot_read(monkeypatch):
    """시뮬레이터가 모르는 신호를 계속 묻지 않는다 (`runtime/signals` 와 같은 판단)."""
    runner_mod, run = _runner()
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 40.0)
    calls = []
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (calls.append(lid), (False, None))[1])

    from eagleeye_scenario.runtime import lights as lights_mod

    for _ in range(30):
        # 주기 제한을 풀어 실패만 세게 한다. 신호 읽기는 `runtime/lights.py` 로
        # 옮겼다 — 차마다 한 벌씩 들어야 해서다 (동행 차량).
        run.lights._at = 0.0
        assert run._traffic_light(driver, x, y) == []
    assert len(calls) == lights_mod.GIVE_UP


# ── 색을 모르는 신호 (2026-09-25 Sangam) ────────────────────
#
# 시뮬레이터가 신호를 알고는 있는데(`ok=True`) 색은 안 주는 경우가 있다.
# `world.tl_bits` 가 그때 None 을 돌려준다 — "못 읽었다" 와 다른 것이다.
#
# 그 None 을 그대로 참값 AD 에 넘기면 **주행 루프가 통째로 죽는다.** 원본은
# 목록이 비어 있지 않기만 하면 색을 숫자로 읽기 때문이다 —
# `stop_line_planner.update` 의 `int(traffic_light[1])` 과
# `adaptive_cruise_control._is_go_signal` 이 그렇다. 실측 run
# `20260925-204643-scenario` 가 한 틱 만에 끝났다.
def test_an_unknown_colour_is_not_handed_to_the_driver(monkeypatch):
    """`[id, None]` 을 만들지 않는다. 그것이 주행 루프를 죽인 모양이다."""
    runner_mod, run = _runner()
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 40.0)
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (True, None))

    got = run._traffic_light(driver, x, y)
    assert got == [], '색을 모르는 신호를 넘겼다: %r' % (got,)


def test_the_original_would_have_died_on_that_value():
    """**이 시험이 까닭이다.** 원본이 왜 죽는지를 여기 고정해 둔다 — 고친 곳이
    `_traffic_light` 하나뿐이라, 다른 데서 또 `[id, None]` 을 만들면 같은 일이
    난다."""
    from morai_standard.autonomous_driving.planning.adaptive_cruise_control \
        import AdaptiveCruiseControl as ACC
    with pytest.raises(TypeError):
        ACC._is_go_signal(None)


def test_an_unknown_colour_is_not_asked_again_every_tick(monkeypatch):
    """빈 답도 주기 제한에 걸려야 한다.

    전에는 들고 있는 답으로 주기를 쟀다 — 답이 비면 그 조건이 거짓이라 같은
    신호를 30 Hz 로 다시 물었고, 색을 모르는 신호가 앞에 있는 내내 주행 루프가
    gRPC 왕복에 묶인다.
    """
    runner_mod, run = _runner()
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 40.0)
    calls = []
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (calls.append(lid), (True, None))[1])

    for _ in range(20):
        assert run._traffic_light(driver, x, y) == []
    assert len(calls) == 1, '색을 모르는 신호를 %d 번 물었다' % len(calls)


def test_a_known_colour_still_comes_through(monkeypatch):
    """모르는 색을 막느라 아는 색까지 막으면 신호 정지가 통째로 꺼진다."""
    runner_mod, run = _runner()
    route, smap = _stop_line_map()
    driver, x, y = _at(route, smap, 40.0)
    monkeypatch.setattr(runner_mod.W, 'read_traffic_light',
                        lambda sim, lid, **kw: (True, GREEN))
    assert run._traffic_light(driver, x, y) == [smap.stop_lines[0].light_ids[0],
                                                GREEN]
