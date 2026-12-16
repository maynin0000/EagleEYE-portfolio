#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""주행 모듈을 **밖에서 가져다 쓸 수 있는지** 확인한다. 시뮬레이터 없이 돈다.

S15P21A205-70. 관리 패널(스토리 60)이 이 모듈을 import 해서 SUSPECT 를 몬다.
그러려면 `Config` 싱글턴도 MGeo 도 없이 경로만 주고 돌릴 수 있어야 한다.

    python3 ros2/scripts/check_shared_module.py

검사 항목
  1 config.json 도 MGeo 도 안 읽고, 밖에서 준 경로로 제어가 나온다
  2 주행 중에 경로를 갈아끼워도(set_path) 이어서 달린다
  3 지도가 없으면 정지선·추월만 조용히 꺼지고 나머지는 돈다
  4 차선 정보를 주면 추월이 살아난다
  5 우리 노드 방식(인자 없이 생성)은 그대로다
"""
import os
import sys
import math

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
sys.path.insert(0, PACKAGE)

from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving  # noqa: E402
from morai_standard.autonomous_driving.config.config import load_defaults           # noqa: E402
from morai_standard.autonomous_driving.localization.point import Point              # noqa: E402
from morai_standard.autonomous_driving.vehicle_state import VehicleState            # noqa: E402
from morai_standard.autonomous_driving.perception.object_info import ObjectInfo     # noqa: E402
from morai_standard.autonomous_driving.mgeo.lane_map import LaneInfo                # noqa: E402

SPACING = 0.5
failures = []


def check(name, ok, detail=""):
    print("  %s %s%s" % ("통과" if ok else "실패", name, (" — " + detail) if detail else ""))
    if not ok:
        failures.append(name)


class FakeLaneMap:
    """경로점 번호 -> 차선 정보. 패널은 link_set.json 으로 이런 걸 만든다."""

    def __init__(self, size):
        self.size = size
        self.lane = LaneInfo(True, False, 3.5, 2, "TEST")

    def at(self, index):
        return self.lane

    def window(self, start, count):
        return self.lane


def straight(length_m=400.0, y=0.0):
    return [Point(i * SPACING, y) for i in range(int(length_m / SPACING))]


def drive(driving, path, seconds=6.0, objects=(), start=0.0):
    """경로를 따라 몇 초 굴려 보고 (마지막 제어, 나온 조향들) 을 돌려준다."""
    dt = 1.0 / driving.config["common"]["sampling_rate"]
    s, v = start, 8.0
    steers, control = [], None
    for _ in range(int(seconds / dt)):
        index = min(int(s / SPACING), len(path) - 2)
        heading = math.atan2(path[index + 1].y - path[index].y,
                             path[index + 1].x - path[index].x)
        state = VehicleState(path[index].x, path[index].y, heading, v)
        control, _local = driving.execute(state, list(objects), None)
        steers.append(control.steering_angle)
        v = max(0.0, v + (control.accel * 5.1 - control.brake * 9.4) * dt)
        s += v * dt
    return control, steers


def case_injected():
    print("\n[1] 밖에서 준 경로로 돈다 (config.json·MGeo 안 읽음)")
    config = load_defaults({"planning": {"velocity_profile": {"max_velocity": 40.0}}})
    check("싱글턴 없이 기본 설정을 얻는다", isinstance(config, dict)
          and config["planning"]["velocity_profile"]["max_velocity"] == 40.0)
    check("지도 파일을 안 읽는다 (경로·신호등 목록이 비어 있다)",
          config["map"]["path"] == [] and config["map"]["traffic_light_list"] == [])

    path = straight()
    driving = AutonomousDriving(config=config, path=path, is_closed_path=False)
    control, steers = drive(driving, path)
    check("제어가 나온다", control is not None and abs(control.steering_angle) < 0.1,
          "조향 %.4f rad, 스로틀 %.2f" % (control.steering_angle, control.accel))
    check("직선에서 조향이 흔들리지 않는다", max(abs(x) for x in steers) < 0.05,
          "최대 %.4f rad" % max(abs(x) for x in steers))
    check("지도가 없으면 정지선·추월은 꺼진다",
          driving.stop_line_planner is None and driving.overtake_planner is None)
    check("회피는 살아 있다", driving.lattice_planner is not None)
    return config


def case_set_path(config):
    print("\n[2] 주행 중 경로 교체")
    first = straight()
    driving = AutonomousDriving(config=config, path=first, is_closed_path=False)
    drive(driving, first, seconds=3.0)
    before = driving.path_manager.current_waypoint

    second = straight(y=3.5)          # 3.5 m 옆으로 나란한 새 경로
    driving.set_path(second, is_closed_path=False)
    check("경로가 바뀐다", driving.path is second and driving.path_manager.current_waypoint is None,
          "이전 경로점 %s -> 새로 세움" % before)
    check("PID 적분항이 초기화된다", driving.pid.integral_error == 0)

    control, steers = drive(driving, second, seconds=4.0)
    check("새 경로로 이어서 달린다", control is not None
          and max(abs(x) for x in steers) < 0.05,
          "최대 조향 %.4f rad" % max(abs(x) for x in steers))

    try:
        driving.set_path([Point(0.0, 0.0)])
        check("점이 부족한 경로는 거부한다", False, "예외가 안 났다")
    except ValueError:
        check("점이 부족한 경로는 거부한다", True)


def case_lane_map(config):
    print("\n[3] 차선 정보를 주면 추월이 살아난다")
    path = straight(600.0)
    driving = AutonomousDriving(config=config, path=path, is_closed_path=False,
                                lane_map=FakeLaneMap(len(path)))
    check("추월 계획기가 선다", driving.overtake_planner is not None)

    lead = ObjectInfo(120.0, 0.0, 1.0, 1, "lead")      # 120 m 앞, 1 m/s
    drive(driving, path, seconds=8.0, objects=[lead])
    check("느린 앞차를 보면 기동을 시작한다",
          driving.overtake_planner.state != "idle" or driving.turn_signal,
          "상태 %s, 지시등 %s" % (driving.overtake_planner.state, driving.turn_signal))


def case_our_node():
    print("\n[4] 우리 노드 방식 (인자 없이 생성)")
    try:
        driving = AutonomousDriving()
    except Exception as exc:                                   # MGeo 가 없는 환경
        print("  건너뜀 — MGeo 를 못 읽었다: %s" % exc)
        return
    check("MGeo 경로가 선다", len(driving.path) > 1000, "경로점 %d" % len(driving.path))
    check("차선·정지선 지도가 붙는다",
          driving.lane_map is not None and driving.stop_line_map is not None)
    check("정지선·추월 계획기가 선다",
          driving.stop_line_planner is not None and driving.overtake_planner is not None)
    check("설정을 들고 있다", driving.config is not None
          and driving.config["map"]["use_mgeo_path"])


def main():
    config = case_injected()
    case_set_path(config)
    case_lane_map(config)
    case_our_node()
    print("\n실패 %d 건%s" % (len(failures), (": " + ", ".join(failures)) if failures else ""))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
