# -*- coding: utf-8 -*-
"""순찰 경로의 신호 정지선 — MGeo 신호 · 교차로 제어기 데이터를 읽는다. ROS 없이 돈다(S15P21A205-100).

  정지선        MGeo traffic_light_set.json 의 차량 신호(type car)마다 link_id_list 가 있고, 그 링크가 모두
                정지선 노드(on_stop_line)에서 시작한다(K-City 차량 신호 40개 전수 확인). 그래서 경로 링크
                체인에서 신호가 물린 링크의 **시작점**을 정지선으로 본다. 신호등 머리(point)는 정지선에서
                5~12 m 앞이라 쓰지 않는다.
  진행 방향      그 링크의 related_signal — straight · left · right · left_unprotected · right_unprotected.
                한 신호에 방향이 다른 링크가 같이 물린다(C119BS010001 = 직진 · 좌회전 · 비보호 우회전).
  교차로 제어기  intersection_controller_set.json 의 idx. morai_io_node 가 제어기 단위로 신호 상태를 읽고, 응답에 없는
                차량 신호(car_light_ids)는 id 로 읽는다 — 로컬 MGeo(ros2/data)의 K-City IntTL8 을 시뮬레이터가 모른다(2026-09-15).

경로를 만들 때 한 번 계산해 둔다(route.build_circuit → info['stop_lines']). 정지 판정은 제어 노드
(eagleeye_control.driving.signal_gate)가 한다.

색 비트는 eagleeye_msgs/TrafficLight 와 같다. 메시지를 import 하지 않아 eagleeye_msgs 없이 테스트가 돈다.
값이 메시지 상수와 같은지는 test_traffic_light 가 본다.
"""

import collections
import json
import os

RED = 1
YELLOW = 4
GREEN = 16          # 직진 녹색
LEFT = 32           # 좌회전 녹색 화살표

# s — 경로 위 거리(m, 첫 웨이포인트가 0). 신호가 물린 링크의 시작점이다.
StopLine = collections.namedtuple('StopLine', 's light_id link_id turn')


def _load(map_dir, name):
    path = os.path.join(map_dir, name)
    if not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def car_lights_by_link(map_dir):
    """<맵 폴더>/traffic_light_set.json → {링크 id: 차량 신호 idx}. 파일이 없으면 빈 사전."""
    out = {}
    for light in _load(map_dir, 'traffic_light_set.json') or ():
        if light.get('type') != 'car':
            continue
        for lid in light.get('link_id_list') or ():
            out[lid] = light['idx']
    return out


def car_light_ids(map_dir):
    """<맵 폴더>/traffic_light_set.json 의 차량 신호 idx 목록(정렬). 파일이 없으면 빈 목록."""
    return sorted({light['idx'] for light in _load(map_dir, 'traffic_light_set.json') or ()
                   if light.get('type') == 'car'})


def intersection_ids(map_dir):
    """<맵 폴더>/intersection_controller_set.json → 교차로 제어기 idx 목록. 파일이 없으면 빈 목록."""
    return [c['idx'] for c in _load(map_dir, 'intersection_controller_set.json') or () if c.get('idx')]


def stop_lines(links, chain, lights_by_link):
    """링크 체인 → 경로 위 정지선 목록. links 는 route.LinkMap(L · length 를 쓴다)."""
    out, s = [], 0.0
    for lid in chain:
        light = lights_by_link.get(lid)
        if light is not None:
            out.append(StopLine(s, light, lid, links.L[lid].get('related_signal') or ''))
        s += links.length(lid)
    return out
