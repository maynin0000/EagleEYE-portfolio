# -*- coding: utf-8 -*-
"""SUSPECT 의 신호 정지 — 경로 위 정지선 지도를 만들어 참값 AD 에 넘긴다(S15P21A205-232).

참값 AD 에는 신호를 지키는 길이 **둘** 있다.

    옛 방식   `config['map']['traffic_light_list']` 에 신호등 좌표를 넣으면
              `ForwardObjectDetector` 가 그것을 전방 객체로 내고 ACC 가 선다.
              신호등 좌표에서 차 길이를 뺀 거리로 서므로 교차로마다 정지 위치가
              달랐다 (`planning/stop_line_planner.py` 머리말의 실측)
    새 방식   `StopLinePlanner` 가 **정지선**까지의 앞범퍼 거리로 선다.
              `stop_line_map` 이 있어야 세워진다 (`autonomous_driving.py`)

우리는 새 방식을 쓴다. 그런데 `stop_line_map` 을 아무도 만들어 주지 않아
`StopLinePlanner` 가 `None` 이었고, 그러면 신호는 ACC 로 넘어가는데 ACC 가 볼
`traffic_light_list` 도 비어 있어 **SUSPECT 는 적색을 그냥 지나갔다.** PATROL 은
제 신호 판정기(`eagleeye_control.driving.signal_gate`)로 서 있었으므로, 신호를
적색으로 걸면 PATROL·NPC 만 서고 SUSPECT 만 통과하는 장면이 나왔다.

여기서 만드는 것은 그 빠진 입력 하나뿐이다. 판정은 원본 `StopLinePlanner` 가
그대로 한다 — 황색 딜레마도, 정지선을 넘은 뒤의 통과도 거기 있다.

## 링크 꼬리표가 왜 필요한가

`StopLineMap` 은 경로가 정지선 폴리라인(`lane_boundary_set.json` 의 lane_type
530)을 가로지르는 곳을 찾고, **그 지점 앞뒤 경로점의 링크**로 그 정지선을 맡은
신호를 고른다. 그래서 점마다 링크 id 가 필요하다. 좌표로 링크를 되찾는 방법은
쓰지 못한다 — 차선 변경 구간에서 옆 차선을 가리킨다(`runner._lane_map` 과 같은
까닭).

경로를 만든 `mgeo/graph.py` 가 `route['link_of_point']` 로 이미 준다. gRPC 폴백은
그것을 그대로 쓰고, ROS 2 전송은 파라미터로 실어 보낸다(`pack`·`unpack`).
"""
from __future__ import annotations

import os

from . import StopLineMap

# 링크 꼬리표를 파라미터 한 줄로 만들 때 쓰는 구분자. 링크 id 는 영숫자라
# (`A219AR140049`) 섞일 일이 없다.
RUN_SEPARATOR = '*'


def build(map_dir, points, link_of_point, is_closed=False):
    """경로 위 정지선 지도. 만들 수 없으면 ValueError.

    `map_dir` 은 MGeo 맵 폴더다 (`mgeo/graph.py:map_dir`). 폴더에
    `lane_boundary_set.json` 이나 `traffic_light_set.json` 이 없으면 원본이
    정지선 0 곳짜리 지도를 돌려준다 — 그 경우 신호 정지만 조용히 빠지고 주행은
    그대로 간다.
    """
    if not map_dir or not os.path.isdir(map_dir):
        raise ValueError('맵 폴더가 아니다: %r' % (map_dir,))
    labels = list(link_of_point or [])
    if len(labels) != len(points):
        # 한 칸만 밀려도 엉뚱한 링크의 신호를 정지선에 붙인다. 조용히 틀리는
        # 종류라 여기서 끊는다 (`mgeo/graph.py:_checked` 와 같은 판단).
        raise ValueError('경로점 %d 개에 링크 꼬리표 %d 개다'
                         % (len(points), len(labels)))
    xy = [(float(p[0]), float(p[1])) for p in points]
    return StopLineMap.from_folder(map_dir, xy, labels, is_closed=bool(is_closed))


def pack(link_of_point):
    """링크 꼬리표를 ROS 파라미터에 실을 모양으로 줄인다.

    `['A*3', 'B*2']` 처럼 **이어지는 같은 링크를 묶는다.** 점마다 한 줄로 보내면
    2 km 경로(0.5 m 간격 4000점)가 50 KB 짜리 파라미터가 되는데, 묶으면 링크
    개수만큼(수십 줄)이다. 꼬리표는 본래 링크별로 연속하므로 손해가 없다.
    """
    out = []
    for label in link_of_point or ():
        label = str(label)
        if out and out[-1][0] == label:
            out[-1][1] += 1
        else:
            out.append([label, 1])
    return ['%s%s%d' % (label, RUN_SEPARATOR, count) for label, count in out]


def unpack(packed):
    """`pack` 의 역. 형식이 틀린 줄이 있으면 ValueError."""
    out = []
    for item in packed or ():
        text = str(item)
        label, sep, count = text.rpartition(RUN_SEPARATOR)
        if not sep:
            raise ValueError('링크 꼬리표 형식이 아니다: %r' % text)
        try:
            repeat = int(count)
        except ValueError:
            raise ValueError('링크 꼬리표 개수가 숫자가 아니다: %r' % text)
        out.extend([label] * repeat)
    return out


def next_light_id(driver, x, y):
    """지금 앞에 있는 정지선을 맡은 신호 id. 없으면 None.

    gRPC 폴백이 쓴다. ROS 2 전송은 MORAI 가 `/ego_1/traffic_light_status` 로 지금
    볼 신호를 직접 알려 주지만, gRPC 에는 그런 통로가 없어 **설 정지선에서
    거꾸로** 신호를 찾는다. 찾은 id 로 색을 읽어 `execute` 에 넘기면 원본
    `StopLinePlanner` 가 `light_id in line.light_ids` 로 같은 정지선을 되찾는다.
    """
    planner = getattr(driver, 'stop_line_planner', None)
    if planner is None or planner.stop_line_map is None:
        return None
    manager = getattr(driver, 'path_manager', None)
    waypoint = None if manager is None else manager.current_waypoint
    if waypoint is None:
        return None
    smap = planner.stop_line_map
    s = smap.position_s(waypoint, float(x), float(y))
    for _, line in smap.ahead(s, planner.look_ahead):
        if line.light_ids:
            return line.light_ids[0]
    return None
