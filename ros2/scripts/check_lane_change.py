#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""추월 기동(차선 변경)의 판단을 시뮬레이터 없이 검사한다.

S15P21A205-140. 실제 config.json 값으로 OvertakePlanner 를 세우고, 직선 경로와
실제 KIAPI 경로(ROUTE_A) 위에서 앞차를 놓아 한 주기씩 돌린다. 보는 것은
**계획기의 판단**이다 - 경로 추종 자체는 check_steering.py 가 본다.

    python3 ros2/scripts/check_lane_change.py

검사 항목
  1 느린 앞차를 만나면 추월한다 (지시등 -> 옮김 -> 유지 -> 복귀)
  2 지시등이 옮기기 전에 설정 시간 이상 켜지고, 복귀가 끝나면 꺼진다
  3 옮기는 동안 횡가속도가 한계 이내다 (실제 궤적에서 수치미분으로 잰다)
  4 추월 전 감속이 완만하다 (설정한 approach_decel 이내)
  5 차선 변경이 금지된 구간·옆 차로에 차가 있을 때·신호 정지 중에는 안 한다
  6 비슷한 속도로 가는 앞차는 추월하지 않는다
  7 벌어지는 양이 경로 재탐색 거리(5 m)보다 작다 - 넘으면 조향이 초기화된다
"""
import os
import sys
import json
import math

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
sys.path.insert(0, PACKAGE)

from morai_standard.autonomous_driving.localization.point import Point              # noqa: E402
from morai_standard.autonomous_driving.localization.path_manager import PathManager  # noqa: E402
from morai_standard.autonomous_driving.vehicle_state import VehicleState            # noqa: E402
from morai_standard.autonomous_driving.perception.object_info import ObjectInfo     # noqa: E402
from morai_standard.autonomous_driving.planning.overtake_planner import OvertakePlanner  # noqa: E402
from morai_standard.autonomous_driving.mgeo.lane_map import LaneInfo                # noqa: E402

CONFIG_PATH = os.path.join(PACKAGE, "morai_standard", "autonomous_driving",
                           "config", "config.json")
SPACING = 0.5
DT = 1.0 / 30.0
# 종방향 추종 모델. 실측 제동 권한은 9.09 m/s^2 지만 평소 제어가 내는 값으로 둔다.
ACCEL_LIMIT = 2.0
DECEL_LIMIT = 4.0
# ACC 흉내: 이 감속도로 앞차 뒤에 선다 (adaptive_cruise_control.COMFORT_DECEL)
ACC_DECEL = 3.5
ACC_SPACE = 5.0
VEHICLE_LENGTH = 4.8

failures = []


def check(name, ok, detail=""):
    print("  %s %s%s" % ("통과" if ok else "실패", name, (" — " + detail) if detail else ""))
    if not ok:
        failures.append(name)


class FakeLane(object):
    """LaneInfo 와 같은 모양. window() 결과 자리에 넣는다."""

    def __init__(self, left=True, right=False, width=3.5):
        self.can_move_left = left
        self.can_move_right = right
        self.width = width
        self.ego_lane = 2
        self.link_id = "TEST"


class FakeLaneMap(object):
    """구간별로 차선 변경 허가를 돌려준다 (경로점 번호 -> LaneInfo)."""

    def __init__(self, size, left=True, right=False, width=3.5, deny_from=None):
        self.size = size
        self.lane = LaneInfo(left, right, width, 2, "TEST")
        self.denied = LaneInfo(False, False, width, 2, "TEST")
        self.deny_from = deny_from

    def at(self, index):
        index %= self.size
        if self.deny_from is not None and index >= self.deny_from:
            return self.denied
        return self.lane

    def window(self, start, count):
        return self.at(start)


def straight_path(length_m=1200.0):
    count = int(length_m / SPACING)
    return [Point(i * SPACING, 0.0) for i in range(count)]


def load_config():
    with open(CONFIG_PATH, encoding="utf-8") as f:
        return json.load(f)


def make_planner(config, path, lane_map, is_closed=False, **override):
    common = config["common"]
    front = common["wheelbase"] + common["front_overhang"]
    settings = dict(config["planning"]["overtake"])
    settings.update(override)
    return OvertakePlanner(
        path, lane_map, is_closed,
        sampling_rate=common["sampling_rate"],
        front_length=front,
        rear_length=common["vehicle_length"] - front,
        **settings)


class Run(object):
    """한 번의 주행 기록."""

    def __init__(self):
        self.t = []
        self.v = []
        self.offset = []
        self.state = []
        self.lamp = []
        self.s = []
        self.lead_s = []
        self.clearance = []     # 앞차와의 실제 2차원 거리 [m]
        self.limit = []         # 계획기가 낸 목표속도 상한 [m/s]
        self.shift_len = None   # 옮기기 시작할 때 잡은 램프 길이
        self.shift_speed = None

    @property
    def states(self):
        return set(self.state)

    def first_time(self, state):
        for t, s in zip(self.t, self.state):
            if s == state:
                return t
        return None

    def lamp_distance_before(self, state):
        """state 에 처음 들어가기 직전까지 지시등을 켠 채 달린 거리 [m]."""
        index = next((i for i, s in enumerate(self.state) if s == state), None)
        if index is None:
            return 0.0
        first = index
        for i in range(index - 1, -1, -1):
            if self.lamp[i] == 0:
                break
            first = i
        return self.s[index] - self.s[first]

    def lamp_run_before(self, state):
        """state 에 처음 들어가기 직전까지 지시등이 연속으로 켜져 있던 시간 [s]."""
        index = next((i for i, s in enumerate(self.state) if s == state), None)
        if index is None:
            return 0.0
        count = 0
        for i in range(index - 1, -1, -1):
            if self.lamp[i] == 0:
                break
            count += 1
        return count * DT

    def max_lateral_accel(self, states=None):
        """실제로 그린 횡오프셋을 두 번 미분해서 잰다 (시간 기준).

        상태가 바뀐 직후 두 프레임은 뺀다. 램프가 시작하는 지점에서 오프셋이
        0 에서 곡선으로 갈아타므로, 그 경계에 걸친 차분은 실제 곡률이 아니라
        이산화 오차를 재게 된다 (한 프레임짜리 12 m/s^2 같은 값이 나온다).
        """
        worst = 0.0
        for i in range(2, len(self.offset)):
            if self.state[i] != self.state[i - 2]:
                continue
            if states is not None and self.state[i] not in states:
                continue
            accel = (self.offset[i] - 2 * self.offset[i - 1] + self.offset[i - 2]) / (DT * DT)
            worst = max(worst, abs(accel))
        return worst

    def max_decel(self, until=None):
        """계획기가 **요구한** 감속도 [m/s^2].

        차의 실제 감속이 아니라 목표속도 상한의 기울기를 잰다. 이 하네스의
        속도 추종은 목표와 다르면 가감속 한계로 붙는(bang-bang) 단순 모델이라,
        목표가 0.5 m/s 만 떨어져도 실제 감속은 한계값이 찍힌다. 우리가 고르는
        것은 목표이지 추종기가 아니다.
        """
        worst = 0.0
        for i in range(1, len(self.limit)):
            if until is not None and self.state[i] != until:
                continue
            before, after = self.limit[i - 1], self.limit[i]
            if before is None or after is None:
                continue
            worst = max(worst, (before - after) / DT)
        return worst


def simulate(planner, path, lane, lead_speed, lead_s0, ego_speed, profile_speed,
             seconds=90.0, side_car=None, stop_pending=False, lane_of=None,
             is_closed=False):
    """앞차 한 대(와 옆 차로 차 한 대)를 놓고 한 주기씩 돌린다.

    차량은 계획한 목표속도를 가감속 한계 안에서 따라가고, 횡방향은 계획기가 낸
    오프셋을 그대로 따라간다고 본다 (추종 오차는 이 검사의 대상이 아니다).
    """
    manager = PathManager(path, is_closed, 50)
    manager.velocity_profile = [profile_speed] * len(path)

    run = Run()
    s_ego, v_ego, s_lead = 0.0, ego_speed, lead_s0
    size = len(path)
    for step in range(int(seconds / DT)):
        index = int(s_ego / SPACING) % size
        offset = planner.offset_at(s_ego)
        normal = planner._normals[index]
        position = Point(path[index].x + normal[0] * offset, path[index].y + normal[1] * offset)
        heading = math.atan2(path[(index + 1) % size].y - path[index].y,
                             path[(index + 1) % size].x - path[index].x)
        state = VehicleState(position.x, position.y, heading, v_ego)

        lead_index = int(s_lead / SPACING) % size
        objects = [ObjectInfo(path[lead_index].x, path[lead_index].y, lead_speed, 1, "lead")]
        if side_car is not None:
            car_index = int(side_car[0] / SPACING) % size
            car_normal = planner._normals[car_index]
            objects.append(ObjectInfo(path[car_index].x + car_normal[0] * side_car[1],
                                      path[car_index].y + car_normal[1] * side_car[1],
                                      side_car[2], 1, "side"))
            side_car = (side_car[0] + side_car[2] * DT, side_car[1], side_car[2])

        manager.get_local_path(state)
        current_lane = lane if lane_of is None else lane_of(manager.current_waypoint)
        planner.update(manager.current_waypoint, state, objects, profile_speed,
                       lane=current_lane, stop_pending=stop_pending)

        # 목표속도: 프로파일 / 추월 계획 / ACC (추월 기동이 비껴간 차는 ACC 가 안 본다)
        target = profile_speed
        if planner.speed_limit is not None:
            target = min(target, planner.speed_limit)
        if s_lead > s_ego and not planner.clears(objects[0]):
            gap = (s_lead - s_ego) - VEHICLE_LENGTH - ACC_SPACE
            if gap < 0.0:
                target = 0.0
            else:
                target = min(target, math.sqrt(2 * ACC_DECEL * gap) + lead_speed)

        v_ego += max(-DECEL_LIMIT * DT, min(ACCEL_LIMIT * DT, target - v_ego))
        v_ego = max(0.0, v_ego)
        s_ego += v_ego * DT
        s_lead += lead_speed * DT

        if run.shift_len is None and planner.state == planner.SHIFT:
            run.shift_len, run.shift_speed = planner.shift_len, v_ego
        run.t.append(step * DT)
        run.v.append(v_ego)
        run.limit.append(planner.speed_limit)
        run.offset.append(planner.offset_at(s_ego))
        run.state.append(planner.state)
        run.lamp.append(planner.turn_signal)
        run.s.append(s_ego)
        run.lead_s.append(s_lead)
        lead_point = path[int(s_lead / SPACING) % size]
        run.clearance.append(math.hypot(position.x - lead_point.x, position.y - lead_point.y))
        if planner.state == planner.IDLE and step * DT > 5.0 and run.first_time("return"):
            break
    return run


def case_slow_lead(config):
    print("\n[1] 60 km/h 로 달리다 20 km/h 앞차를 만난다 (직선)")
    path = straight_path()
    planner = make_planner(config, path, FakeLaneMap(len(path)))
    run = simulate(planner, path, FakeLane(), lead_speed=5.6, lead_s0=80.0,
                   ego_speed=16.7, profile_speed=16.7)

    limit = config["planning"]["overtake"]
    check("추월한다 (옮김 단계까지 간다)", "shift" in run.states,
          "거친 상태 %s" % sorted(run.states))
    check("앞차를 지나 복귀한다", "return" in run.states and run.state[-1] == "idle")
    if "shift" not in run.states:
        return run
    lead_time = run.lamp_run_before("shift")
    lead_distance = run.lamp_distance_before("shift")
    # 도로교통법은 일반도로 30 m 전이다. 저속에서는 그 거리가 과해 시간으로 친다.
    need = min(limit["signal_lead_distance"], limit["signal_lead_time"] * run.shift_speed)
    check("지시등이 옮기기 전 %.0f m(또는 %.0f s) 켜진다" % (
              limit["signal_lead_distance"], limit["signal_lead_time"]),
          lead_distance >= need - 1.0 or lead_time >= limit["signal_lead_time"] - 2 * DT,
          "%.1f m / %.2f s (필요 %.1f m)" % (lead_distance, lead_time, need))
    check("복귀가 끝나면 지시등이 꺼진다", run.lamp[-1] == 0)
    planned = 6.0 * 3.5 * (run.shift_speed / run.shift_len) ** 2
    check("계획한 횡가속도가 한계 이내", planned <= limit["lateral_accel"] * 1.15,
          "%.2f m/s^2 (한계 %.1f, 램프 %.0f m, %.1f m/s)"
          % (planned, limit["lateral_accel"], run.shift_len, run.shift_speed))
    # 궤적에서 잰 값. 램프가 시작하는 순간 곡률이 0 -> 6A/L^2 로 계단처럼 뛰므로
    # 이산화 오차가 붙는다 (0.033 s 간격에서 20% 남짓).
    # 나갈 때와 돌아올 때의 한계가 다르다 - 복귀는 비어 있는 원래 차로로 들어가는
    # 것뿐이라 더 큰 횡가속도를 허용한다(return_accel).
    out = run.max_lateral_accel(("shift", "pass"))
    check("나갈 때 궤적 횡가속도가 한계 근처", out <= limit["lateral_accel"] * 1.3,
          "%.2f m/s^2 (한계 %.1f)" % (out, limit["lateral_accel"]))
    back = run.max_lateral_accel(("return",))
    check("돌아올 때 궤적 횡가속도가 한계 근처", back <= limit["return_accel"] * 1.3,
          "%.2f m/s^2 (한계 %.1f)" % (back, limit["return_accel"]))
    # 감속은 기동 전(지시등 단계)만 본다. ACC 제동은 이 항목의 대상이 아니다.
    decel = run.max_decel(until="signal")
    check("추월 전 감속이 완만하다", decel <= limit["approach_decel"] * 1.3,
          "%.2f m/s^2 (계획 %.1f)" % (decel, limit["approach_decel"]))
    peak = max(abs(o) for o in run.offset)
    check("벌어진 양이 경로 재탐색 거리(5 m)보다 작다", peak < 5.0, "%.2f m" % peak)
    check("앞차와 스치지 않는다", min(run.clearance) >= 2.2,
          "가장 가까웠을 때 %.2f m" % min(run.clearance))
    check("앞차를 실제로 앞질렀다", run.s[-1] > run.lead_s[-1],
          "내 %.0f m vs 앞차 %.0f m" % (run.s[-1], run.lead_s[-1]))
    # 미리 감속: 옮기기 시작할 때 속도가 프로파일보다 낮아야 한다
    shift_at = next(i for i, s in enumerate(run.state) if s == "shift")
    print("      옮기기 시작: t=%.1f s, v=%.1f m/s (%.0f km/h), 램프 %.0f m, 가장 가까웠을 때 %.1f m"
          % (run.t[shift_at], run.shift_speed, run.shift_speed * 3.6, run.shift_len,
             min(run.clearance)))
    return run


def case_stopped_lead(config):
    print("\n[2] 정지한 차 앞에서")
    path = straight_path()
    planner = make_planner(config, path, FakeLaneMap(len(path)))
    run = simulate(planner, path, FakeLane(), lead_speed=0.0, lead_s0=70.0,
                   ego_speed=16.7, profile_speed=16.7, seconds=120.0)
    check("정지한 차도 추월한다", "shift" in run.states, "거친 상태 %s" % sorted(run.states))
    if "shift" in run.states:
        shift_at = next(i for i, s in enumerate(run.state) if s == "shift")
        gap = run.lead_s[shift_at] - run.s[shift_at]
        # 차폭 1.89 m 짜리 둘이 스치지 않으려면 중심 사이가 최소 1.9 m 는 돼야 한다.
        check("들이받지 않는다", min(run.clearance) >= 1.9,
              "가장 가까웠을 때 %.2f m" % min(run.clearance))
        print("      옮기기 시작: v=%.1f m/s, 앞차까지 %.1f m, 램프 %.0f m"
              % (run.shift_speed, gap, run.shift_len))
        planned = 6.0 * 3.5 * (run.shift_speed / run.shift_len) ** 2
        check("계획한 횡가속도가 한계 이내",
              planned <= config["planning"]["overtake"]["lateral_accel"] * 1.15,
              "%.2f m/s^2" % planned)
        out = run.max_lateral_accel(("shift", "pass"))
        check("나갈 때 궤적 횡가속도가 한계 근처",
              out <= config["planning"]["overtake"]["lateral_accel"] * 1.3,
              "%.2f m/s^2" % out)
        back = run.max_lateral_accel(("return",))
        check("돌아올 때 궤적 횡가속도가 한계 근처",
              back <= config["planning"]["overtake"]["return_accel"] * 1.3,
              "%.2f m/s^2" % back)
    return run


def case_not_allowed(config):
    print("\n[3] 하지 말아야 할 때")
    path = straight_path()

    planner = make_planner(config, path, FakeLaneMap(len(path), left=False))
    run = simulate(planner, path, FakeLane(left=False), lead_speed=5.6, lead_s0=80.0,
                   ego_speed=16.7, profile_speed=16.7, seconds=30.0)
    check("차선 변경 금지 구간에서는 안 한다", run.states == {"idle"},
          "상태 %s" % sorted(run.states))
    check("금지 구간에서 지시등도 안 켠다", max(run.lamp) == 0)

    planner = make_planner(config, path, FakeLaneMap(len(path)))
    run = simulate(planner, path, FakeLane(), lead_speed=5.6, lead_s0=80.0,
                   ego_speed=16.7, profile_speed=16.7, seconds=40.0,
                   side_car=(75.0, 3.5, 5.6))
    check("옆 차로에 차가 있으면 옮기지 않는다", "shift" not in run.states,
          "상태 %s" % sorted(run.states))

    planner = make_planner(config, path, FakeLaneMap(len(path)))
    run = simulate(planner, path, FakeLane(), lead_speed=5.6, lead_s0=80.0,
                   ego_speed=16.7, profile_speed=16.7, seconds=30.0, stop_pending=True)
    check("정지선 앞에서는 시작하지 않는다", run.states == {"idle"},
          "상태 %s" % sorted(run.states))

    planner = make_planner(config, path, FakeLaneMap(len(path)))
    run = simulate(planner, path, FakeLane(), lead_speed=15.0, lead_s0=80.0,
                   ego_speed=16.7, profile_speed=16.7, seconds=30.0)
    check("비슷한 속도로 가는 차는 추월하지 않는다", run.states == {"idle"},
          "상태 %s" % sorted(run.states))


def case_route_a(config):
    print("\n[4] 실제 경로 (ROUTE_A, 곡선 포함)")
    from morai_standard.autonomous_driving.mgeo.calc_mgeo_path import mgeo_dijkstra_path
    mgeo = config["map"]["mgeo"]
    route = config["map"]["routes"]["ROUTE_A"]
    planner_map = mgeo_dijkstra_path(config["map"]["name"])
    path = planner_map.calc_dijkstra_path(
        route["start_node"], route["end_node"], close_loop=True,
        point_spacing=mgeo["point_spacing"])
    lane_map = planner_map.lane_map

    planner = make_planner(config, path, lane_map, is_closed=True)
    # wp 887 부근은 긴 직선이다 (A/B 주행에서 쓰는 구간).
    start = 887 * SPACING
    lane_of = lambda wp: lane_map.window(wp, 50) if wp is not None else None
    run = simulate_from(planner, path, start, lane_of, lead_speed=5.6, lead_gap=80.0,
                        ego_speed=16.7, profile_speed=16.7)
    check("실제 경로에서도 추월한다", "shift" in run.states, "상태 %s" % sorted(run.states))
    if "shift" in run.states:
        out = run.max_lateral_accel(("shift", "pass"))
        back = run.max_lateral_accel(("return",))
        check("곡선이 섞여도 횡가속도가 한계 근처",
              out <= config["planning"]["overtake"]["lateral_accel"] * 1.3
              and back <= config["planning"]["overtake"]["return_accel"] * 1.3,
              "나갈 때 %.2f / 돌아올 때 %.2f m/s^2" % (out, back))
        peak = max(abs(o) for o in run.offset)
        check("벌어진 양이 차로 폭 수준", 3.0 <= peak <= 4.0, "%.2f m" % peak)


def simulate_from(planner, path, start_s, lane_of, lead_speed, lead_gap, ego_speed,
                  profile_speed, seconds=90.0):
    """닫힌 경로 위 임의 지점에서 시작하는 주행."""
    size = len(path)
    manager = PathManager(path, True, 50)
    manager.velocity_profile = [profile_speed] * size

    run = Run()
    size = len(path)
    s_ego, v_ego, s_lead = start_s, ego_speed, start_s + lead_gap
    for step in range(int(seconds / DT)):
        index = int(s_ego / SPACING) % size
        offset = planner.offset_at(s_ego)
        normal = planner._normals[index]
        position = Point(path[index].x + normal[0] * offset, path[index].y + normal[1] * offset)
        heading = math.atan2(path[(index + 1) % size].y - path[index].y,
                             path[(index + 1) % size].x - path[index].x)
        state = VehicleState(position.x, position.y, heading, v_ego)

        lead_index = int(s_lead / SPACING) % size
        objects = [ObjectInfo(path[lead_index].x, path[lead_index].y, lead_speed, 1, "lead")]

        manager.get_local_path(state)
        planner.update(manager.current_waypoint, state, objects, profile_speed,
                       lane=lane_of(manager.current_waypoint))

        target = profile_speed
        if planner.speed_limit is not None:
            target = min(target, planner.speed_limit)
        if s_lead > s_ego and not planner.clears(objects[0]):
            gap = (s_lead - s_ego) - VEHICLE_LENGTH - ACC_SPACE
            target = 0.0 if gap < 0.0 else min(target, math.sqrt(2 * ACC_DECEL * gap) + lead_speed)
        v_ego += max(-DECEL_LIMIT * DT, min(ACCEL_LIMIT * DT, target - v_ego))
        v_ego = max(0.0, v_ego)
        s_ego += v_ego * DT
        s_lead += lead_speed * DT

        if run.shift_len is None and planner.state == planner.SHIFT:
            run.shift_len, run.shift_speed = planner.shift_len, v_ego
        run.t.append(step * DT)
        run.v.append(v_ego)
        run.limit.append(planner.speed_limit)
        run.offset.append(planner.offset_at(s_ego))
        run.state.append(planner.state)
        run.lamp.append(planner.turn_signal)
        run.s.append(s_ego)
        run.lead_s.append(s_lead)
        lead_point = path[int(s_lead / SPACING) % size]
        run.clearance.append(math.hypot(position.x - lead_point.x, position.y - lead_point.y))
        if planner.state == planner.IDLE and run.first_time("return"):
            break
    return run


def main():
    config = load_config()
    if not config["planning"].get("overtake"):
        print("config.json 에 planning.overtake 가 없다. 추월이 꺼져 있다.")
        return 1
    print("추월 설정: %s" % json.dumps(config["planning"]["overtake"], ensure_ascii=False))

    case_slow_lead(config)
    case_stopped_lead(config)
    case_not_allowed(config)
    try:
        case_route_a(config)
    except Exception as exc:                                  # MGeo 파일이 없는 환경
        print("  건너뜀 — 실제 경로를 못 읽었다: %s" % exc)

    print("\n실패 %d 건%s" % (len(failures), (": " + ", ".join(failures)) if failures else ""))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
