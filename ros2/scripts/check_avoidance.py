#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""회피 계획의 판단을 시뮬레이터 없이 검사한다.

S15P21A205-74. 실제 config.json 값을 그대로 읽어서 LatticePlanner 를 세우고,
직선 경로 위에 장애물을 놓아 어느 쪽으로 얼마나 비껴가는지 본다.
시뮬레이터에서 확인하기 전에 논리가 맞는지 먼저 거른다.

    python ros2/scripts/check_avoidance.py
"""
import os
import sys
import json

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
sys.path.insert(0, PACKAGE)

from morai_standard.autonomous_driving.localization.point import Point            # noqa: E402
from morai_standard.autonomous_driving.vehicle_state import VehicleState          # noqa: E402
from morai_standard.autonomous_driving.perception.object_info import ObjectInfo   # noqa: E402
from morai_standard.autonomous_driving.planning.lattice_planner import LatticePlanner  # noqa: E402
from morai_standard.autonomous_driving.mgeo.lane_map import LaneInfo              # noqa: E402

CONFIG_PATH = os.path.join(PACKAGE, "morai_standard", "autonomous_driving",
                           "config", "config.json")

BOTH = LaneInfo(True, True, 3.5, 2, "TEST_BOTH")
LEFT_ONLY = LaneInfo(True, False, 3.5, 3, "TEST_LEFT")
NEITHER = LaneInfo(False, False, 3.5, 1, "TEST_NONE")

failures = []


def load_planner():
    with open(CONFIG_PATH, encoding="utf-8") as f:
        config = json.load(f)
    lattice = config["planning"].get("lattice_planner")
    if not lattice:
        print("config.json 에 planning.lattice_planner 가 없다. 회피가 꺼져 있다.")
        sys.exit(1)
    return LatticePlanner(sampling_rate=config["common"]["sampling_rate"], **lattice), config


def straight_path(count=50, spacing=0.5):
    """+x 방향 직선 경로. local_path 와 같은 모양."""
    return [Point(i * spacing, 0.0) for i in range(count)]


def run(planner, obstacles, lane, lights=(), velocity=1.0, go_signal=False, frames=1):
    path = straight_path()
    state = VehicleState(0.0, 0.0, 0.0, velocity)
    for _ in range(frames):
        result = planner.plan(path, obstacles, state, lights, lane=lane, go_signal=go_signal)
    return result, planner.selected_offset, planner.is_blocked


def check(name, condition, detail):
    mark = "통과" if condition else "실패"
    print("  [%s] %-38s %s" % (mark, name, detail))
    if not condition:
        failures.append(name)


def fresh(planner_factory):
    """대기 카운터가 시험 사이에 넘어가지 않도록 매번 새로 만든다."""
    return planner_factory()[0]


def main():
    planner, config = load_planner()
    lattice = config["planning"]["lattice_planner"]
    print("설정: 폭 배수 %s, 충돌 반경 %.1f m, 대기 %.1f s"
          % (lattice["lane_offset_ratios"], lattice["collision_radius"],
             lattice["wait_timeout"]))
    print()

    car = lambda x, y: ObjectInfo(x, y, 0.0, 1)          # noqa: E731  정지 차량
    person = lambda x, y: ObjectInfo(x, y, 0.0, 0)       # noqa: E731

    print("후보 생성 게이트")
    p = fresh(load_planner)
    check("양쪽 가능하면 좌우 다 만든다",
          sorted(p._candidate_offsets(BOTH)) == [-3.5, -1.75, 0.0, 1.75, 3.5],
          sorted(p._candidate_offsets(BOTH)))
    check("우측 금지면 우측 후보가 없다",
          sorted(p._candidate_offsets(LEFT_ONLY)) == [0.0, 1.75, 3.5],
          sorted(p._candidate_offsets(LEFT_ONLY)))
    check("양쪽 금지면 기준 경로만 남는다",
          p._candidate_offsets(NEITHER) == [0.0],
          p._candidate_offsets(NEITHER))
    check("차선 정보가 없으면 예전처럼 양쪽",
          sorted(p._candidate_offsets(None)) == [-3.5, -1.75, 0.0, 1.75, 3.5],
          sorted(p._candidate_offsets(None)))

    print()
    print("회피 동작")
    _, offset, blocked = run(fresh(load_planner), [car(15, 0)], BOTH)
    check("정면 정지차량을 비껴간다", offset != 0.0 and not blocked, "offset %.2f" % offset)
    check("이탈이 차선 폭 안이다", abs(offset) <= 3.5, "|offset| %.2f <= 3.5" % abs(offset))

    _, offset, _ = run(fresh(load_planner), [car(15, 0)], LEFT_ONLY)
    check("우측 금지 구간에서는 좌측으로만", offset > 0, "offset %+.2f" % offset)

    _, offset, blocked = run(fresh(load_planner), [car(15, 0)], NEITHER)
    check("양쪽 금지면 회피하지 않는다", offset == 0.0 and blocked,
          "offset %.2f, blocked %s" % (offset, blocked))

    _, offset, blocked = run(fresh(load_planner),
                             [car(15, 0), car(15, 3.5), car(15, -3.5)], BOTH)
    check("좌우가 다 막히면 기준 경로 유지", offset == 0.0 and blocked,
          "offset %.2f, blocked %s" % (offset, blocked))

    _, offset, _ = run(fresh(load_planner), [person(15, 0)], BOTH)
    check("보행자는 비껴가지 않는다 (ACC 가 선다)", offset == 0.0, "offset %.2f" % offset)

    print()
    print("할 수 있는 기동인가 (2026-09-14 실측에서 낙관적 회피가 제동을 늦췄다)")
    _, offset, blocked = run(fresh(load_planner), [car(15, 0)], BOTH, velocity=14.3)
    check("고속에서는 시작하지 않고 ACC 에 넘긴다", offset == 0.0 and blocked,
          "14.3 m/s, offset %.2f, blocked %s" % (offset, blocked))

    p = fresh(load_planner)
    required = 6.0 * 3.5 * (14.3 / 10.0) ** 2
    check("판정 근거: 필요 횡가속도가 한계를 넘는다",
          not p._is_feasible(3.5, 14.3, 10.0),
          "%.1f m/s^2 > %.1f" % (required, lattice["max_lateral_accel"]))
    check("같은 기동도 저속이면 가능하다", p._is_feasible(3.5, 1.0, 10.0),
          "%.2f m/s^2" % (6.0 * 3.5 * (1.0 / 10.0) ** 2))

    p = fresh(load_planner)
    run(p, [car(15, 0)], BOTH, velocity=1.0)          # 저속에서 기동 시작
    started = p.selected_offset
    _, offset, _ = run(p, [car(15, 0)], BOTH, velocity=14.3)   # 속도가 붙어도
    check("시작한 기동은 속도가 붙어도 유지한다", offset == started != 0.0,
          "%.2f -> %.2f" % (started, offset))

    # 2026-09-14 2차 실측 재현. 4.4 m 뒤에 정지한 채 60초 넘게 못 빠져나왔다.
    # 하한 램프가 8 m 라 장애물 지점에서 2.01 m 밖에 못 벌려 계속 막힘이었다.
    _, offset, blocked = run(fresh(load_planner), [car(4.4, 0)], BOTH, velocity=0.0)
    check("장애물 4.4 m 뒤에 서 있어도 빠져나간다", offset != 0.0 and not blocked,
          "offset %.2f, blocked %s" % (offset, blocked))

    p = fresh(load_planner)
    check("근접 램프가 장애물 앞에서 끝난다", p._transition_length(4.4) < 4.4,
          "reach 4.4 m -> 램프 %.2f m" % p._transition_length(4.4))
    check("먼 거리에서는 여유를 두고 잡는다", abs(p._transition_length(24.0) - 19.0) < 0.01,
          "reach 24 m -> 램프 %.2f m" % p._transition_length(24.0))

    # 2026-09-14 1차 실측 재현. 14.28 m/s 로 달리다 24 m 앞 정지차량을 만난 상황이다.
    # 예전 코드는 여기서 회피를 시작했다가 10.2 m 앞에서 포기했고, 그때는 이미
    # 제동거리(11.2 m)가 모자랐다. 지금은 처음부터 막힘으로 넘겨야 한다.
    BRAKE_DECEL = 9.09          # 실측 최대 제동 [m/s^2]
    _, offset, blocked = run(fresh(load_planner), [car(24, 0)], BOTH, velocity=14.28)
    stopping = 14.28 ** 2 / (2 * BRAKE_DECEL)
    check("실측 상황(24 m 앞 정지차)에서 즉시 ACC 에 넘긴다", offset == 0.0 and blocked,
          "offset %.2f, blocked %s" % (offset, blocked))
    check("그 거리면 제동으로 설 수 있다", stopping < 24.0,
          "제동거리 %.1f m < 24 m (예전엔 10.2 m 에서 시작해 부족했다)" % stopping)

    print()
    print("회피 중 속도 제한 / 복귀 (2026-09-14 3차 실측: 회피 중 가속해 5.41 m 이탈)")
    p = fresh(load_planner)
    _, offset, _ = run(p, [car(4.4, 0)], BOTH, velocity=0.0)
    check("회피를 고르면 속도 상한도 같이 낸다", p.speed_limit is not None,
          "offset %.2f 일 때 상한 %s" % (offset, p.speed_limit))
    check("그 상한이 기동을 감당할 수 있는 값이다",
          p.speed_limit is not None
          and p._is_feasible(offset, p.speed_limit, p._transition_length(4.5)),
          "상한 %.2f m/s (= %.1f km/h)" % (p.speed_limit, p.speed_limit * 3.6))

    p = fresh(load_planner)
    check("장애물이 없으면 상한을 풀어준다",
          run(p, [], BOTH, velocity=10.0) and p.speed_limit is None,
          "speed_limit %s" % p.speed_limit)

    # 복귀: 비껴갔다가 장애물이 사라진 상황. **비껴간 적이 있어야** 복귀 램프를
    # 그린다 - 그냥 추종 오차를 복귀로 오해하면 진동이 된다(아래 검사).
    p = fresh(load_planner)
    path = straight_path()
    run(p, [car(4.4, 0)], BOTH, velocity=0.0)         # 먼저 실제로 비껴간다
    check("비껴가면 복귀할 것을 기억한다", p.returning, "returning=%s" % p.returning)
    state = VehicleState(0.0, 3.5, 0.0, 9.0)          # 좌측으로 3.5 m 나가 있다
    returned = p.plan(path, [], state, (), lane=BOTH)
    step = abs(returned[1].y - state.position.y)
    check("복귀를 계단이 아니라 램프로 만든다", step < 0.5 and returned is not path,
          "첫 점과의 횡방향 차이 %.3f m" % step)
    check("복귀 램프가 속도에 비례한다",
          abs(returned[-1].y) < 0.5,
          "25 m 끝점 횡위치 %.3f m (9 m/s x %.1f s = %.0f m 램프)"
          % (returned[-1].y, lattice["return_time"], 9.0 * lattice["return_time"]))

    # 회피한 적이 없는데 경로에서 조금 벗어나 있으면 **기준 경로를 그대로** 줘야 한다.
    # 차가 있는 자리에서 시작하는 경로를 주면 pure pursuit 의 목표점이 오차를
    # 그대로 품어 보정이 약해지고 진동으로 굳는다
    # (실측 run 20260916_103148: 추월 직후 남은 오차 0.2 m 가 ±0.45 m 진동이 됐다.
    #  같은 구간을 회피 끄고 달리면 0.016 m).
    p = fresh(load_planner)
    drift = VehicleState(0.0, 0.4, 0.0, 17.0)
    kept = p.plan(path, [], drift, (), lane=BOTH)
    check("추종 오차만 있을 때는 복귀 램프를 그리지 않는다", kept is path,
          "0.4 m 벗어난 상태에서 경로를 %s" % ("그대로 줌" if kept is path else "다시 그림"))

    print()
    print("신호등 앞 정지차량")
    light = [ObjectInfo(18, 0, 0.0, 3, "L1")]
    hold = int(lattice["wait_timeout"] * config["common"]["sampling_rate"]) + 5

    _, offset, _ = run(fresh(load_planner), [car(15, 0)], BOTH, light,
                       velocity=0.0, go_signal=False, frames=hold)
    check("빨간불이면 오래 기다려도 추월하지 않는다", offset == 0.0,
          "%d 프레임(%.1f s) 후 offset %.2f" % (hold, hold / 30.0, offset))

    _, offset, _ = run(fresh(load_planner), [car(15, 0)], BOTH, light,
                       velocity=0.0, go_signal=True, frames=3)
    check("초록불이어도 잠깐은 기다린다", offset == 0.0, "3 프레임 후 offset %.2f" % offset)

    _, offset, _ = run(fresh(load_planner), [car(15, 0)], BOTH, light,
                       velocity=0.0, go_signal=True, frames=hold)
    check("초록불에 계속 안 움직이면 고장차로 보고 회피", offset != 0.0,
          "%d 프레임(%.1f s) 후 offset %.2f" % (hold, hold / 30.0, offset))

    # 초록에 타임아웃이 걸린 뒤 빨간불로 바뀌면, 정지선을 넘지 않도록 다시 참아야 한다.
    p = fresh(load_planner)
    run(p, [car(15, 0)], BOTH, light, velocity=0.0, go_signal=True, frames=hold)
    _, offset, _ = run(p, [car(15, 0)], BOTH, light, velocity=0.0, go_signal=False)
    check("타임아웃 뒤 빨간불이 되면 다시 멈춘다", offset == 0.0, "offset %.2f" % offset)

    print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
