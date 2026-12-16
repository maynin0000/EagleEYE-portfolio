#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""경로점 -> 링크 매핑이 맞는지 확인한다. 시뮬레이터 없이 돈다.

S15P21A205-74. 회피 계획이 차선 정보를 보려면 "지금 몇 번 점에 있나"를
"어느 링크 위인가"로 바꿀 수 있어야 한다. 그 매핑이 실제 지오메트리와
맞는지 여기서 검사한다. 틀린 채로 시뮬을 돌리면 회피 방향이 조용히 뒤집힌다.

    python ros2/scripts/check_lane_map.py
"""
import os
import sys
import math
from collections import Counter

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.join(REPO, "ros2", "reference", "morai_standard"))

from morai_standard.autonomous_driving.mgeo.calc_mgeo_path import mgeo_dijkstra_path  # noqa: E402

MAP_NAME = "R_KR_PG_KIAPI"
START_NODE = "A119AR140249"
END_NODE = "A119AR140241"
POINT_SPACING = 0.5
LOCAL_PATH_SIZE = 50

# 재샘플링한 점은 링크 폴리라인 위에 있어야 한다. 곡선 구간의 현(chord) 오차만큼만
# 벗어날 수 있는데 KIAPI 최소 곡률에서 그 값은 1 mm 수준이다.
ON_LINK_TOLERANCE = 0.05


def point_to_segment(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 <= 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_to_link(px, py, link):
    points = link.points
    return min(point_to_segment(px, py, points[i][0], points[i][1],
                                points[i + 1][0], points[i + 1][1])
               for i in range(len(points) - 1))


def main():
    planner = mgeo_dijkstra_path(MAP_NAME)
    path = planner.calc_dijkstra_path(START_NODE, END_NODE, close_loop=True,
                                      point_spacing=POINT_SPACING)
    lane_map = planner.lane_map

    print("경로점 %d 개, 링크 id %d 개, 등장하는 링크 %d 종"
          % (len(path), len(lane_map.link_of_point), len(set(lane_map.link_of_point))))

    if len(path) != len(lane_map.link_of_point):
        print("실패: 점 개수와 링크 개수가 다르다")
        return 1

    # 1. 각 점이 자기 링크 위에 있는가
    worst, worst_index = 0.0, 0
    over_tolerance = 0
    for index, point in enumerate(path):
        link = planner.links[lane_map.link_of_point[index]]
        distance = point_to_link(point.x, point.y, link)
        if distance > worst:
            worst, worst_index = distance, index
        if distance > ON_LINK_TOLERANCE:
            over_tolerance += 1
    print("자기 링크와의 거리: 최대 %.4f m (점 %d), 허용치 %.2f m 초과 %d 개"
          % (worst, worst_index, ON_LINK_TOLERANCE, over_tolerance))

    # 2. 링크가 바뀌는 지점이 링크 개수만큼만 있는가 (중간에 튀면 매핑이 흔들린 것)
    changes = [i for i in range(1, len(path))
               if lane_map.link_of_point[i] != lane_map.link_of_point[i - 1]]
    print("링크가 바뀌는 지점: %d 곳" % len(changes))

    # 3. 차선 정보가 앞서 link_set.json 에서 직접 센 값과 맞는가
    lengths = Counter()
    for link_id in lane_map.link_of_point:
        lengths[link_id] += 1
    print()
    print("%-16s %6s %5s %5s %5s %6s" % ("link", "점", "차로", "좌", "우", "폭"))
    for link_id, count in sorted(lengths.items(), key=lambda kv: -kv[1])[:6]:
        info = lane_map._info[link_id]
        print("%-16s %6d %5s %5s %5s %6.2f"
              % (link_id, count, info.ego_lane,
                 "O" if info.can_move_left else ".",
                 "O" if info.can_move_right else ".", info.width))

    blocked_right = sorted({i for i in lengths if not lane_map._info[i].can_move_right})
    blocked_left = sorted({i for i in lengths if not lane_map._info[i].can_move_left})
    print()
    print("우측 회피 금지 링크: %s" % (blocked_right or "없음"))
    print("좌측 회피 금지 링크: %s" % (blocked_left or "없음"))

    # 4. window() 가 AND 로 좁혀지는가. 금지 링크 앞 25 m 부터 막혀야 한다.
    if blocked_right:
        target = blocked_right[0]
        first = lane_map.link_of_point.index(target)
        print()
        print("%s 진입(점 %d) 주변에서 window(%d) 의 우측 허가:" % (target, first, LOCAL_PATH_SIZE))
        for offset in (-LOCAL_PATH_SIZE - 10, -LOCAL_PATH_SIZE + 5, -10, 0, 10):
            info = lane_map.window(first + offset, LOCAL_PATH_SIZE)
            print("   점 %6d (%+5d) -> 우측 %s, 좌측 %s, 폭 %.2f, 링크 %s"
                  % (first + offset, offset,
                     "O" if info.can_move_right else "금지",
                     "O" if info.can_move_left else "금지", info.width, info.link_id))

    ok = over_tolerance == 0 and len(path) == len(lane_map.link_of_point)
    print()
    print("결과: %s" % ("성공" if ok else "실패"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
