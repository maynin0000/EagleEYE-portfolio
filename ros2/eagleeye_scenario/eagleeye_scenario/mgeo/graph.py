# -*- coding: utf-8 -*-
"""MGeo 링크 그래프 — 지도 렌더링과 경로 탐색의 공용 기반.

`link_set.json` 과 `node_set.json` 만 직접 읽는다. `reference/morai_standard`
아래의 MGeo 라이브러리(`class_defs/`)를 끌어오지 않는 이유는 셋이다.

  · 그 라이브러리는 `reference/` 에 있고 빌드 대상이 아니다. 빌드 대상으로
    올리면 `morai_ros2_msgs` 를 직접 import 하는 `network/ros_manager.py` 까지
    딸려 들어와 전송 경계 규칙이 깨진다.
  · 우리가 쓰는 것은 링크 좌표열과 노드 연결뿐이다. `mgeo_path.py` 가 이미
    같은 방식(link_set.json 직접 파싱)으로 주행 기준선을 만들어 실측까지 마쳤다.
  · 지도를 브라우저로 보내려면 어차피 원본 JSON 을 우리가 들고 있어야 한다.

KIAPI 규모 (2026-09-14 실측)
    링크 274 · 노드 270 · 링크 점 합계 12,332 · link_set.json 1.6 MB
매 요청 Dijkstra 를 돌려도 부담이 없다. 힙 기반이라 O(E log V) 다.
(참고: `reference` 의 `e_dijkstra.py` 는 O(V^2) 가중치 행렬을 기동 시 만든다.)

**도달 불가 판정을 Dijkstra 앞에 따로 둔다.** `e_dijkstra.py` 는 도달할 수 없는
노드를 넣으면 조용히 2노드짜리 엉뚱한 경로를 만들고, 그 뒤 링크를 찾는 단계에서
죽는다. 사용자가 지도를 아무 데나 찍는 이상 이 경우는 항상 생기므로, 먼저 BFS 로
걸러서 "왜 안 되는지" 를 화면에 돌려준다.
"""
from __future__ import annotations

import argparse
import collections
import heapq
import io
import json
import math
import os
import sys

from ..paths import find_upwards, searched_places

# 지도 원본 위치. 레포의 morai/MGeoData 를 기본으로 본다.
#   colcon 이 --symlink-install 로 깔면 __file__ 은 build/ 안의 심볼릭 링크다.
#   realpath 로 풀어야 레포 안 실제 경로가 나온다
#   (recording/trace_logger.py 가 같은 함정을 이미 기록해 두었다).
ENV_MGEO_DIR = 'EAGLEEYE_MGEO_DIR'
DEFAULT_MAP = 'R_KR_PG_KIAPI'

# 교차로 **안쪽** 링크의 `link_type`. MGeo 는 교차로를 진입 링크와 진출 링크를
# 잇는 짧은 연결로로 그리고, 그 연결로에 이 타입을 준다.
#   KIAPI 실측 2026-09-17 — 274개 중 55개가 이 타입이고 길이 12~37 m(중앙 26 m)다.
#   그중 35개가 25도 이상 꺾이고(좌 25 · 우 10) 20개는 직진 통과다. 나머지 219개는
#   타입 '6'(일반 도로)이다. **교차로 회전은 이 링크를 밟는 것으로 정의한다**
#   (`mgeo/shapes.py` 의 `turn_candidates`).
INTERSECTION_LINK_TYPE = '1'

# ── 좌표 색인 ──────────────────────────────────────────────
#
# `nearest_links` 는 클릭 지점 **30 m 안**의 링크를 찾는데, 예전에는 그러려고
# 맵의 모든 링크의 모든 점을 훑었다. 경로 하나를 만들 때마다(`route_between`)
# 출발·도착 두 번이고, 대량 수집의 카탈로그 훑기는 그것을 수백 번 부른다.
#
# 실측 2026-09-19 — Sangam 은 점이 268,538개다. 미리보기 한 번(카탈로그 생성 +
# 후보 235곳 거르기)이 **146초**였고 프로파일을 뜨면 그중 92%가 이 함수였다.
# 정작 최단경로 탐색(`shortest_path`)은 1.5초다. KIAPI(12,332점)에서 드러나지
# 않던 까닭도 이것이다 — 스캔 비용이 맵 크기에 그대로 비례한다.
#
# 그래서 점을 격자 칸에 미리 담아 두고 질의할 때 **주변 칸만** 본다. 칸 크기는
# 질의 반경(30 m)과 비슷하게 둔다 — 너무 작으면 훑을 칸이 제곱으로 늘고, 너무
# 크면 칸 하나에 든 점이 많아 격자를 쓰는 뜻이 없어진다.
#
# 실측(Sangam · 25 m 칸) — 칸 2,288개 · 칸당 평균 117점 · 색인 만드는 데 0.10초.
# `nearest_links` 단독 **101배**, 카탈로그 생성 + 거르기는 146초 -> 9.7초다
# (`REACHABLE_CACHE` 까지 더하면 5.0초, 관리 페이지의 미리보기 전체로는 11.8초).
#
# 무작위 300회 질의에서 답이 다른 경우는 0건이다. **답이 같아야 한다** — 이
# 함수가 고르는 링크가 곧 run 이 달리는 길이다. 그래서 전수로 훑던 옛 계산을
# 시험에 남겨 두고 대조한다 (`test_mgeo_graph.py` 의 `_brute_nearest_links`).
GRID_CELL_M = 25.0

# 도달 노드 집합을 몇 개까지 기억하는가 (`reachable_from`).
#
# **전부 기억하면 안 된다.** Sangam 은 노드 2,154개에 도달집합이 평균 1,359개라
# 다 들고 있으면 약 176 MB 다 (KIAPI 는 270개·평균 55개로 1 MB). 최근 것만
# 남기면 Sangam 기준 약 21 MB 고, 카탈로그를 훑는 동안은 후보들이 같은 노드를
# 거듭 물으므로 이만큼이면 대개 맞는다.
REACHABLE_CACHE = 256



def default_mgeo_dir():
    """레포의 morai/MGeoData. 못 찾으면 None.

    올라가는 횟수를 세지 않는다 — 설치 공간에서는 8단계가 필요해 예전 한계값에
    딱 걸쳤고, 레포가 ROS 워크스페이스 아래에 있으면 닿지 못했다
    (`paths.find_upwards` 참고).
    """
    env = os.environ.get(ENV_MGEO_DIR)
    if env:
        return env
    return find_upwards('morai', 'MGeoData', start=__file__)


def map_dir(map_name, mgeo_dir=None):
    """<MGeo 디렉터리>/<맵 이름>. 없으면 None.

    `LinkGraph` 를 세우지 않고 맵 폴더만 필요할 때 쓴다 — 정지선 지도는 폴더의
    json 두 개만 읽으므로(`ad/stoplines.py`) 링크 그래프까지 적재할 이유가 없다.
    """
    base = mgeo_dir or default_mgeo_dir()
    if not base:
        return None
    path = os.path.join(base, map_name)
    return path if os.path.isdir(path) else None


class MGeoError(RuntimeError):
    pass


def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def polyline_length(points):
    return sum(_dist(points[i - 1], points[i]) for i in range(1, len(points)))


def _checked(points, labels):
    """점과 꼬리표의 길이가 같은지 확인한다. 어긋나면 여기서 죽는다.

    한 칸만 밀려도 이후 모든 점이 엉뚱한 링크의 차선 허가를 가리키고, 회피가
    갈 수 없는 방향으로 나간다. 증상이 조용해서 나중에 원인을 못 찾는다.
    `reference` 의 `calc_mgeo_path` 도 같은 이유로 여기서 예외를 던진다.
    """
    if len(points) != len(labels):
        raise MGeoError('점 %d 개에 링크 %d 개다. 꼬리표가 어긋났다'
                        % (len(points), len(labels)))
    return points, labels


def resample(points, spacing):
    """폴리라인을 일정 간격으로 다시 샘플링한다. 마지막 점은 항상 남긴다.

    `reference/morai_standard` 의 `calc_mgeo_path._resample` 과 같은 알고리즘이다.
    MGeo 원본은 KIAPI 기준 2.36 m/점이라 K-City path.csv(0.50 m/점)의 4.7배다.
    그대로 두면 pure pursuit 목표점이 듬성듬성 건너뛰어 조향이 진동한다.
    """
    return resample_labeled(points, spacing, None)[0]


def resample_labeled(points, spacing, labels):
    """`resample` 에 점별 꼬리표를 함께 태운다. (점, 꼬리표) 를 돌려준다.

    꼬리표는 그 점이 어느 링크에서 나왔는지다. 차선 변경 허가와 차선 폭은
    **링크에만** 있어서, 점을 만들 때 같이 들고 가지 않으면 나중에 좌표로
    링크를 되찾아야 한다. 그 방법은 못 쓴다 — 나란한 차로가 3.5 m 간격이라
    회피로 벌어져 있으면 가장 가까운 링크가 옆 차선이 되고, 그 차선의 허가를
    보고 또 옆으로 나간다.

    새로 찍은 점은 구간의 두 끝 중 **가까운 쪽** 꼬리표를 물려받는다.
    labels 가 None 이면 꼬리표 없이 점만 다룬다.
    """
    tag = labels is not None
    if tag and len(labels) != len(points):
        raise MGeoError('점 %d 개에 꼬리표 %d 개다' % (len(points), len(labels)))

    if len(points) < 2 or not spacing:
        return [list(p[:2]) for p in points], (list(labels) if tag else None)

    out = [list(points[0][:2])]
    out_labels = [labels[0]] if tag else None
    carry = 0.0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        seg = _dist(a, b)
        if seg <= 0.0:
            continue
        t = spacing - carry
        while t <= seg:
            r = t / seg
            out.append([a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r])
            if tag:
                out_labels.append(labels[i] if r < 0.5 else labels[i + 1])
            t += spacing
        carry = (carry + seg) % spacing

    last = points[-1]
    if _dist(out[-1], last) > spacing * 0.5:
        out.append([last[0], last[1]])
        if tag:
            out_labels.append(labels[-1])
    return out, out_labels


def cumulative_length(points):
    """각 점까지의 누적 호길이 [m]. points 와 길이가 같다."""
    out = [0.0]
    total = 0.0
    for i in range(1, len(points)):
        total += _dist(points[i - 1], points[i])
        out.append(total)
    return out


def lane_offsets(base_points, other_points, step=10, trim=0.1):
    """다른 경로가 기준 경로의 어느 쪽에 있는지 — **부호 있는** 횡편차 표본 [m].

    좌측이 양수다 (`lateral_offset` · `rel_y` 와 같은 축).

    양 끝 `trim` 비율은 버린다. **인접 링크는 노드에서 만난다** — 실측
    (`A219AR140001`·`A219AR140004`)에서 두 링크의 from·to 노드가 같아 양 끝의
    횡편차가 0 으로 수렴한다. 끝을 넣으면 멀쩡한 이웃이 "붙어 있다" 로 보인다.
    """
    if not base_points or not other_points:
        return []
    cum = cumulative_length(base_points)
    vals = []
    for q in other_points[::max(1, int(step))]:
        pr = project_on_path(base_points, q, cum)
        vals.append(lateral_offset(base_points, pr['index'], q))
    if not vals:
        return []
    k = int(len(vals) * trim)
    return vals[k:len(vals) - k] or vals


def lane_offset_median(base_points, other_points, step=10, trim=0.1):
    """부호 있는 횡편차의 중앙값. 양수면 왼쪽, 음수면 오른쪽 차선이다."""
    vals = sorted(lane_offsets(base_points, other_points, step, trim))
    return vals[len(vals) // 2] if vals else 0.0


def _nearest_point_index(points, xy):
    """폴리라인에서 xy 에 가장 가까운 점 번호. 인접 차선 경로를 자를 때 쓴다."""
    best_i, best_d = 0, float('inf')
    for i, p in enumerate(points):
        d = math.hypot(p[0] - xy[0], p[1] - xy[1])
        if d < best_d:
            best_i, best_d = i, d
    return best_i


def project_on_path(points, xy, cumulative=None):
    """점을 경로에 투영한다. 이상주행 구간을 호길이로 다루기 위한 것.

    구간을 좌표 거리로 판정하면 순환로에서 차가 같은 지점 근처를 두 번 지날 때
    오작동한다. 경로상 위치 s 로 판정하면 그런 일이 없다.

    돌려주는 dict — index(최근접 점 번호) · s(호길이 m) · distance(횡거리 m) ·
    position(경로 위의 점)
    """
    if not points:
        raise MGeoError('경로가 비어 있다')
    cum = cumulative if cumulative is not None else cumulative_length(points)
    best_i, best_d = 0, float('inf')
    for i, p in enumerate(points):
        d = math.hypot(p[0] - xy[0], p[1] - xy[1])
        if d < best_d:
            best_i, best_d = i, d
    return {
        'index': best_i,
        's': cum[best_i],
        'distance': best_d,
        'position': list(points[best_i]),
        'heading': heading_at(points, best_i),
    }


def trim_path(points, start=None, goal=None):
    """이어 붙인 링크 점열을 **차가 실제로 달릴 구간**으로 자른다.

    밟을 링크는 링크를 통째로 세는데 차는 링크 **중간**에서 출발하고 중간에서
    멈춘다 (`runtime/app._route_npc` · `runtime/traffic.py`). 안 자르면 —

        지도    그린 길이 차 뒤에서 시작하고 도착점 너머까지 이어진다. 목록의
                거리가 그 차가 갈 거리와 다르다
        주행    동행 차량의 참값 AD 가 **제 뒤에서 시작하는 경로**를 받는다.
                원본은 경로 첫머리부터 훑으므로 되돌아가려 들 수 있다

    **자르기만 한다. 탐색하지 않는다** — 링크를 든 차에 Dijkstra 를 돌리지
    않는다는 규약은 그대로다 (`runtime/app._npc_path`).

    순환로에서는 뒤집힐 수 있다(도착 번호가 출발보다 앞). 그때는 손대지 않는다 —
    자르면 한 바퀴가 통째로 사라진다.
    """
    i, j = trim_bounds(points, start, goal)
    return points[i:j + 1]


def trim_bounds(points, start=None, goal=None):
    """`trim_path` 가 자를 구간 — (시작 번호, 끝 번호).

    **점마다 딸린 것이 있을 때 쓴다.** 링크 꼬리표가 그렇다 — 점만 자르고
    꼬리표를 안 자르면 한 칸씩 밀려 엉뚱한 링크의 신호가 정지선에 붙는다
    (`ad/stoplines.build` 가 길이를 대조해 끊는다).
    """
    if len(points) < 2:
        return 0, len(points) - 1
    i = project_on_path(points, start)['index'] if start else 0
    j = project_on_path(points, goal)['index'] if goal else len(points) - 1
    if j <= i:                      # 순환로에서 뒤집힐 수 있다. 손대지 않는다
        return 0, len(points) - 1
    return i, j


def heading_at(points, index=0, baseline=5.0):
    """폴리라인 index 지점의 진행 방향(도). 좌회전이 증가 방향이다.

    MGeo 로컬 좌표는 시뮬레이터 좌표와 같고 yaw 규약도 같다 (morai/README.md).
    차량을 링크 진행 방향에 맞춰 배치할 때 이 값을 그대로 rotation.z 로 쓴다.

    **기준선을 점 개수가 아니라 거리로 잡는다.** 점 간격이 경우마다 다르기
    때문이다 — MGeo 원본은 2.36 m/점인데 재샘플링하면 0.5 m/점이다. 개수로
    잡으면 재샘플링된 경로에서 기준선이 1.5 m 로 짧아져 방위가 흔들리고,
    그 값으로 차를 놓으면 처음부터 경로와 어긋난 채 출발한다(실측 — 곡선
    구간에서 22도 어긋났고 차가 경로를 따라가지 못했다).

    끝에 가까우면 뒤쪽으로 잡는다. 방향은 같다.
    """
    n = len(points)
    if n < 2:
        return 0.0
    i = max(0, min(n - 1, int(index)))

    j, walked = i, 0.0
    while j + 1 < n and walked < baseline:
        walked += _dist(points[j], points[j + 1])
        j += 1
    if walked < baseline * 0.5:
        # 앞이 모자라면 뒤로 잡는다
        j, walked = i, 0.0
        while j - 1 >= 0 and walked < baseline:
            walked += _dist(points[j], points[j - 1])
            j -= 1
        if j == i:
            return 0.0
        dx = points[i][0] - points[j][0]
        dy = points[i][1] - points[j][1]
        return math.degrees(math.atan2(dy, dx))

    dx = points[j][0] - points[i][0]
    dy = points[j][1] - points[i][1]
    return math.degrees(math.atan2(dy, dx))


def lateral_offset(points, index, xy, baseline=5.0):
    """경로 기준 **부호 있는** 횡편차 [m]. 좌측이 양수다.

    `project_on_path` 의 `distance` 는 부호가 없어 "어느 쪽으로" 벗어났는지
    알 수 없다. 사행은 좌우를 오가는 거동이라 부호가 없으면 기록만으로 구분되지
    않는다 — `gt.csv` 의 `sus_cte`·`pat_cte` 가 이 값이다.

    부호 규약은 `rel_y` 와 같다(좌측 양수). 두 값을 같은 축으로 읽을 수 있어야
    "경로에서 왼쪽으로 벗어났고 순찰차 기준으로도 왼쪽" 이 성립하는지 확인된다.
    """
    n = len(points)
    if n == 0:
        return 0.0
    i = max(0, min(n - 1, int(index)))
    yaw = math.radians(heading_at(points, i, baseline))
    dx = xy[0] - points[i][0]
    dy = xy[1] - points[i][1]
    return -dx * math.sin(yaw) + dy * math.cos(yaw)


def _index_at_length(cum, s):
    """호길이 s 이상인 첫 점 번호. 이분 탐색이다."""
    s = max(0.0, min(cum[-1], float(s)))
    lo, hi = 0, len(cum) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if cum[mid] < s:
            lo = mid + 1
        else:
            hi = mid
    return lo


def _point_at_length(points, cum, s):
    """호길이 s 에 있는 점."""
    return list(points[_index_at_length(cum, s)][:2])


def smoothstep(u):
    """0 -> 1 로 넘어가는 가중치. **양 끝에서 기울기가 0 이다.**

    차선 변경의 횡방향 이동을 이 곡선으로 그린다. 선형으로 옮기면 시작·끝에서
    횡방향 속도가 계단처럼 튀어 조향이 꺾이고, 그 꺾임이 그대로 학습 데이터의
    거동이 된다. 3u²-2u³ 는 실제 차선 변경의 횡가속 곡선과 같은 모양이다.
    """
    u = max(0.0, min(1.0, float(u)))
    return u * u * (3.0 - 2.0 * u)


# ── 차선 변경 전이 거리 ────────────────────────────────────
#
# **거리가 아니라 시간을 고정한다.** 까닭과 실측은 `runtime/kinds.py` 의
# `LaneChange` 머리말에 있다 — 그쪽이 이 값들의 출처다. 여기에 둔 것은 대량
# 수집(`kinds`)과 경유 경로(`route_through`)가 **같은 전이 거리를 써야** 하기
# 때문이다. 두 군데에 적어 두면 한쪽만 고쳐져 같은 40 km/h 가 서로 다른 거동이
# 된다. `kinds.LaneChange` 는 이 값을 물려받아 쓴다.
LANE_CHANGE_SEC = 4.0
LANE_CHANGE_MIN_M = 20.0
LANE_CHANGE_MAX_M = 70.0
# 속도를 받지 못했을 때 쓰는 값 [km/h]. `runtime/config.py` 의
# `suspect.max_velocity_kmh` 기본값과 같다 — 이 모듈은 설정을 import 하지
# 않는다 (기하가 운용 설정에 매이면 시험이 설정을 끌고 와야 한다).
LANE_CHANGE_FALLBACK_KMH = 40.0


def lane_change_length(kmh):
    """목표 속도에서 차선 하나를 옮겨 가는 데 쓰는 거리 [m]."""
    return min(LANE_CHANGE_MAX_M,
               max(LANE_CHANGE_MIN_M, float(kmh) / 3.6 * LANE_CHANGE_SEC))


def _refine_index(points, cum, anchor_s, xy, window=10.0):
    """`anchor_s` 언저리에서 `xy` 에 가장 가까운 점 번호.

    경유점이 경로의 **어디에 놓였는가**를 잴 때 쓴다. 경로 전체에 투영하면
    순환로에서 다른 바퀴의 같은 자리에 붙으므로 창을 좁혀서 본다.

    leg 의 끝을 그대로 쓰지 않는 까닭은 그것이 몇 m 어긋날 수 있어서다 —
    옆 차선 경로는 링크 꼭짓점에서 잘리고 그 오차가 칸마다 쌓인다 (실측: 두 칸
    옆 경유점에서 3.2 m 일렀다). 달리는 경로는 그래도 경유점을 0.2 m 옆으로
    지나가는데, **기록에 남는 위치가 3 m 어긋나면** 사후에 "이 점을 지났는가"
    를 확인할 수 없다.
    """
    lo = _index_at_length(cum, anchor_s - window)
    hi = _index_at_length(cum, anchor_s + window)
    best, best_d = lo, float('inf')
    for i in range(lo, hi + 1):
        d = math.hypot(points[i][0] - xy[0], points[i][1] - xy[1])
        if d < best_d:
            best, best_d = i, d
    return best


def _mark_name(n, total):
    """경유 경로에서 n 번째 점을 사람에게 뭐라고 부를 것인가."""
    return '도착점' if n >= total - 1 else '경유점 %d' % n


class LinkGraph:
    """MGeo 한 장. 링크 기하 + 노드 연결 + 경로 탐색."""

    def __init__(self, map_name=DEFAULT_MAP, mgeo_dir=None):
        base = mgeo_dir or default_mgeo_dir()
        if not base:
            # 어디를 뒤졌는지 보여 준다. "못 찾았다" 만 말하면 다음 수가 없다 —
            # 실행 위치에 따라 찾는 곳이 달라지므로 더 그렇다.
            tried = searched_places('morai', 'MGeoData', start=__file__)
            raise MGeoError(
                'MGeo 디렉터리를 찾지 못했다. 환경변수 %s 로 지정하거나 레포의 '
                'morai/MGeoData 가 있는지 확인할 것.\n찾아본 곳 (%d):\n  %s'
                % (ENV_MGEO_DIR, len(tried), '\n  '.join(tried[:12])))
        if not os.path.isdir(base):
            raise MGeoError(
                'MGeo 디렉터리가 아니다: %s%s'
                % (base, ('  (환경변수 %s 값이다)' % ENV_MGEO_DIR
                          if os.environ.get(ENV_MGEO_DIR) else '')))
        self.map_name = map_name
        self.dir = os.path.join(base, map_name)
        if not os.path.isdir(self.dir):
            have = sorted(n for n in os.listdir(base)
                          if os.path.isdir(os.path.join(base, n)))
            raise MGeoError('맵 디렉터리가 없다: %s\n%s 안에 있는 맵: %s'
                            % (self.dir, base, ' · '.join(have) or '(없음)'))

        self.links = {}       # idx -> dict(points, from, to, length, 차선 정보)
        self.nodes = {}       # idx -> (x, y)
        self.out_links = collections.defaultdict(list)   # from_node -> [link idx]
        self.in_links = collections.defaultdict(list)    # to_node   -> [link idx]
        self._signals = None                             # signals() 가 채운다
        self._controllers = None                         # controllers() 가 채운다
        self._synced = None                              # synced_groups() 가 채운다
        # 좌표 색인과 도달 집합 기억. **게으르게 만든다** — 지도만 그리고
        # 경로는 안 만드는 쓰임(`map_payload`)에 색인 값이 없다.
        self._grid = None
        self._link_order = None
        self._bounds = None
        self._reachable = collections.OrderedDict()
        # 차선 변경 링크를 빼고 잰 도달 집합. 같은 차선으로 갈 수 있는 곳이다.
        self._reachable_in_lane = collections.OrderedDict()
        # (링크, 방향) -> 옆 차선 링크. 그래프는 적재 뒤 바뀌지 않으므로 답은
        # 늘 같다. 경유 경로는 후보 조합마다 이것을 묻고(`_pick_leg`), 한 번이
        # 링크 점열의 중앙값 계산이다.
        self._neighbours = {}

        self._load()

    # ── 적재 ────────────────────────────────────────────────
    def _read(self, name):
        path = os.path.join(self.dir, name)
        if not os.path.exists(path):
            raise MGeoError('%s 가 없다' % path)
        with io.open(path, encoding='utf-8') as f:
            return json.load(f)

    def _load(self):
        for raw in self._read('link_set.json'):
            pts = [[float(p[0]), float(p[1])] for p in (raw.get('points') or [])]
            if len(pts) < 2:
                continue        # 점이 없는 링크는 기하도 경로도 만들 수 없다
            idx = raw['idx']
            self.links[idx] = {
                'idx': idx,
                'points': pts,
                'from': raw.get('from_node_idx'),
                'to': raw.get('to_node_idx'),
                'length': polyline_length(pts),
                'max_speed': raw.get('max_speed') or 0,
                # 차선 정보. 회피(lattice)가 갈 수 있는 방향을 여기서 본다
                # (`mgeo/lanes.py`). 쓰지 않으면 무시해도 되는 값들이다.
                'can_move_left_lane': bool(raw.get('can_move_left_lane')),
                'can_move_right_lane': bool(raw.get('can_move_right_lane')),
                'left_dst': raw.get('left_lane_change_dst_link_idx'),
                'right_dst': raw.get('right_lane_change_dst_link_idx'),
                'opp_traffic': bool(raw.get('opp_traffic')),
                'width_start': raw.get('width_start'),
                'width_end': raw.get('width_end'),
                'ego_lane': raw.get('ego_lane'),
                # 교차로 안쪽 연결로인가. 회전 후보 탐색이 이것으로 교차로를
                # 찾는다 — 링크 안의 커브와 교차로 회전은 다른 것이다.
                'link_type': str(raw.get('link_type') or ''),
                'intersection': (str(raw.get('link_type') or '')
                                 == INTERSECTION_LINK_TYPE),
                # 차선 변경용으로 그려진 링크인지. 그 위에서는 또 바꾸지 않는다.
                'is_lane_change': bool(raw.get('lane_change_dir')
                                       or raw.get('lazy_init')),
            }

        # 노드 좌표. node_set.json 을 쓰되 (0,0) 인 미사용 노드는 링크 끝점으로 메운다.
        #   실측 — KIAPI 270개 중 (0,0) 은 1개뿐이고, 나머지는 링크 시작점과 1 m 안에서 일치한다.
        for raw in self._read('node_set.json'):
            p = raw.get('point') or [0.0, 0.0, 0.0]
            self.nodes[raw['idx']] = (float(p[0]), float(p[1]))

        for link in self.links.values():
            if link['from']:
                self.out_links[link['from']].append(link['idx'])
            if link['to']:
                self.in_links[link['to']].append(link['idx'])
            for node_idx, pt in ((link['from'], link['points'][0]),
                                 (link['to'], link['points'][-1])):
                if node_idx is None:
                    continue
                cur = self.nodes.get(node_idx)
                if cur is None or (abs(cur[0]) < 1e-9 and abs(cur[1]) < 1e-9):
                    self.nodes[node_idx] = (pt[0], pt[1])

        if not self.links:
            raise MGeoError('%s 에 쓸 수 있는 링크가 없다' % self.dir)

    def signals(self, car_only=True):
        """신호등 목록. 좌표는 **신호가 물린 링크의 시작점**(= 정지선)이다.

        `traffic_light_set.json` 의 `point` 는 신호등 **머리** 좌표라 정지선과
        5~12 m 어긋난다 (morai_standard README 가 K-City MGeo 와 대조해 확인한
        사실이다). ACC 는 정지선 기준으로 판단해야 하므로 링크 시작점을 쓴다.

        `car_only` 면 보행자 신호를 뺀다. KIAPI 는 40개 중 22개가 차량 신호다.
        """
        if self._signals is None:
            out = []
            try:
                raw = self._read('traffic_light_set.json')
            except MGeoError:
                raw = []
            for item in raw:
                kind = item.get('type')
                links = item.get('link_id_list') or []
                link = self.links.get(links[0]) if links else None
                if link is None:
                    continue
                out.append({
                    'idx': item['idx'],
                    'type': kind,
                    'link': link['idx'],
                    'position': list(link['points'][0]),
                    'head': [float(v) for v in (item.get('point') or [0, 0, 0])[:2]],
                })
            self._signals = out
        if car_only:
            return [s for s in self._signals if s['type'] == 'car']
        return list(self._signals)

    def controllers(self):
        """교차로 제어기 목록 — `[{'idx': 'IntTL1', 'lights': [신호 id…]}]`.

        `intersection_controller_set.json` 이 없는 맵이면 빈 목록이다. 제어기
        하나를 `GetIntersectionTLInfo` 로 읽으면 그 아래 신호 색이 한 번에 오므로,
        신호마다 낱개로 묻는 것보다 훨씬 싸다 — `morai_io_node` 의 신호 조회도
        같은 파일을 같은 방식으로 쓴다.
        """
        if self._controllers is None:
            try:
                raw = self._read('intersection_controller_set.json')
            except MGeoError:
                raw = []
            out = []
            for item in raw or []:
                lights = []
                # TL 은 [[신호 id], [신호 id]…] 로 한 겹 더 싸여 있다.
                for group in item.get('TL') or []:
                    for lid in (group if isinstance(group, (list, tuple)) else [group]):
                        if lid and lid not in lights:
                            lights.append(lid)
                out.append({'idx': item['idx'], 'lights': lights})
            self._controllers = out
        return [dict(c, lights=list(c['lights'])) for c in self._controllers]

    def synced_groups(self):
        """연동 신호 묶음 — `[{'idx': 'SSN000090', 'controller': 'IntTL31', 'lights': […]}]`.

        **신호를 하나만 걸면 그 접근로의 머리 하나만 바뀐다.** MORAI 맵은 같이
        켜져야 하는 신호를 `synced_traffic_light_set.json` 으로 묶어 두는데,
        묶음의 나머지는 교차로 주기대로 돌아 적색이 된다 — 지도는 신호를 낱개로
        그리므로 "녹색으로 고정했는데 적색으로 보인다" 가 된다.

        Sangam 실측 2026-09-24 — 묶음 149개, 그중 83개가 4개짜리다. 사람이 6개를
        걸었을 때 같이 켜졌어야 하는데 안 걸린 신호가 17개였다. 쌍둥이(같은 링크에
        물린 두 머리)는 정지선 좌표가 같아 **지도에서 같은 픽셀에 겹친다.**

        파일이 없는 맵이면 빈 목록이고, 그때는 신호가 낱개로 다뤄진다.
        """
        if self._synced is None:
            try:
                raw = self._read('synced_traffic_light_set.json')
            except MGeoError:
                raw = []
            out = []
            for item in raw or []:
                lights = [lid for lid in (item.get('signal_id_list') or []) if lid]
                if not lights:
                    continue
                out.append({'idx': item['idx'],
                            'controller': item.get('intersection_controller_id'),
                            'lights': lights})
            self._synced = out
        return [dict(g, lights=list(g['lights'])) for g in self._synced]

    def synced_with(self, light_id):
        """이 신호와 **같이 켜져야 하는** 신호 목록. 자기 자신이 늘 맨 앞이다.

        묶음에 없으면 자기 자신 하나만 돌려준다 — 묶음 정보가 없는 맵에서도
        지금까지처럼 낱개로 동작한다.
        """
        lid = str(light_id)
        for group in self.synced_groups():
            if lid in group['lights']:
                return [lid] + [other for other in group['lights'] if other != lid]
        return [lid]

    # ── 조회 ────────────────────────────────────────────────
    def bounds(self):
        xs, ys = [], []
        for link in self.links.values():
            for x, y in link['points']:
                xs.append(x)
                ys.append(y)
        return (min(xs), min(ys), max(xs), max(ys))

    # ── 좌표 색인 ───────────────────────────────────────────
    def _point_grid(self):
        """(격자, 링크 적재 순서). 처음 쓸 때 한 번 만든다 (머리말 참고).

        격자는 칸 -> [(링크, 점 번호, x, y)] 다. 좌표를 칸에 같이 넣어 두는 것은
        질의마다 `links[idx]['points'][i]` 를 되짚지 않기 위해서다.

        **적재 순서를 같이 들고 있어야 한다.** 예전에는 링크를 적재 순서대로
        훑었으므로 거리가 같을 때 그 순서가 곧 답이었다. 격자는 칸 순서로 훑어
        순서가 흐트러지므로, 여기 적어 둔 번호로 그 순서를 되살린다.
        """
        if self._grid is None:
            grid = {}
            order = {}
            cell = GRID_CELL_M
            for n, link in enumerate(self.links.values()):
                idx = link['idx']
                order[idx] = n
                for i, p in enumerate(link['points']):
                    grid.setdefault((int(p[0] // cell), int(p[1] // cell)),
                                    []).append((idx, i, p[0], p[1]))
            self._grid = grid
            self._link_order = order
        return self._grid, self._link_order

    def _points_near(self, x, y, radius):
        """(x, y) 에서 `radius` 안에 있을 **수 있는** 점들. 칸 단위라 넉넉하다.

        부르는 쪽이 실제 거리를 다시 잰다 — 여기서 하는 일은 훑을 점을 줄이는
        것뿐이고, 칸에 걸친 점을 빠뜨리지 않는 것이 이 함수의 계약이다.
        """
        grid, _ = self._point_grid()
        cell = GRID_CELL_M
        r = int(math.ceil(radius / cell))
        cx, cy = int(x // cell), int(y // cell)
        for gx in range(cx - r, cx + r + 1):
            for gy in range(cy - r, cy + r + 1):
                for item in grid.get((gx, gy), ()):
                    yield item

    def _search_limit(self, x, y):
        """(x, y) 에서 맵의 **가장 먼 모서리**까지 [m]. 넓혀 가는 탐색의 멈춤선이다.

        맵 대각선을 쓰면 안 된다 — 지도 **밖**을 찍으면 거기서 맵까지의 거리가
        대각선보다 멀 수 있고, 그러면 아무것도 못 찾은 채 멈춘다 (실측 — 경계
        밖 2 km 에서 `nearest_link` 가 None 을 냈다).

        이 값에 닿으면 훑은 사각형이 맵 전체를 덮는다. 사각형의 반폭이 반지름
        이상이고 반지름이 어느 모서리까지의 거리보다 크기 때문이다.
        """
        if self._bounds is None:
            self._bounds = self.bounds()
        x0, y0, x1, y1 = self._bounds
        return max(math.hypot(cx - x, cy - y)
                   for cx in (x0, x1) for cy in (y0, y1))

    def nearest_link(self, x, y):
        """(link idx, 점 번호, 거리). 링크 점 단위로 찾는다.

        **거리 제한이 없다** — 지도 밖을 찍어도 답을 내야 한다 (`snap`). 그래서
        격자를 넓혀 가며 본다. 반지름 r 안에서 찾은 최단거리가 r 이하일 때만
        멈추는데, 그러지 않으면 훑은 사각형의 모서리 너머에 더 가까운 점이 남아
        있을 수 있다.
        """
        radius = GRID_CELL_M
        limit = max(self._search_limit(x, y), GRID_CELL_M)
        while True:
            best = self._nearest_within(x, y, radius)
            if best[0] is not None and best[2] <= radius:
                return best
            if radius >= limit:
                return best         # 맵을 다 훑었다. 이보다 가까운 점은 없다
            radius = min(radius * 2.0, limit)

    def _nearest_within(self, x, y, radius):
        """`radius` 안에서 가장 가까운 (링크, 점 번호, 거리). 없으면 거리가 inf.

        거리가 같으면 **링크 적재 순서 · 점 번호** 순이다. 전수로 훑던 때는 그
        순서로 만나 먼저 만난 것이 이겼다 (`d < best[2]` — 같은 값은 안 바꿨다).
        """
        _, order = self._point_grid()
        best = (None, 0, float('inf'))
        best_key = None
        for idx, i, px, py in self._points_near(x, y, radius):
            d = math.hypot(px - x, py - y)
            key = (d, order[idx], i)
            if best_key is None or key < best_key:
                best_key = key
                best = (idx, i, d)
        return best

    def nearest_links(self, x, y, k=6, max_distance=30.0):
        """클릭 지점 근처 링크 후보를 가까운 순으로. 링크당 한 개씩.

        **가장 가까운 링크 하나만 쓰면 안 된다.** 왕복 2차로의 중앙을 찍으면
        차선 폭(3.5 m)의 절반 거리에 차로가 둘 있고, 그중 하나는 목적지 쪽으로
        이어지지 않는 반대 차로이거나 짧은 진출 링크다. 실측 — KIAPI 스폰 지점
        (666.38, -1021.31) 에서 가장 가까운 링크는 1.08 m 의 A219AR140197 인데
        이 링크의 끝 노드에서는 목적지로 가는 길이 없다. 검증된 시나리오가 쓰는
        것은 그 옆 차로인 A219AR140196 이다.

        `max_distance` 안만 보면 되므로 격자로 훑을 점을 줄인다 (머리말 참고).
        **답은 전수로 훑던 때와 같아야 한다** — 같은 거리에서의 순서까지 그렇다.
        """
        _, order = self._point_grid()
        best = {}
        for idx, i, px, py in self._points_near(x, y, max_distance):
            d = math.hypot(px - x, py - y)
            cur = best.get(idx)
            # 링크 안에서는 거리가 같으면 **점 번호가 작은 쪽**이다. 전수로
            # 훑던 때는 점을 번호순으로 만나 먼저 만난 것이 이겼다.
            if cur is None or d < cur[1] or (d == cur[1] and i < cur[0]):
                best[idx] = (i, d)
        found = [(idx, i, d) for idx, (i, d) in best.items() if d <= max_distance]
        # 링크끼리는 거리가 같으면 **적재 순서**다. 예전에는 그 순서로 `best` 에
        # 들어갔고 정렬이 안정적이라 그대로 남았다.
        found.sort(key=lambda t: (t[2], order[t[0]]))
        return found[:k]

    def snap(self, x, y):
        """클릭 좌표를 경로 탐색이 쓸 수 있는 노드로 붙인다.

        가장 가까운 링크를 찾아 그 링크의 양 끝 노드를 함께 돌려준다.
        출발점은 `from_node`, 도착점은 `to_node` 를 쓰는 것이 기본이고,
        어느 쪽을 쓸지는 호출자가 정한다.
        """
        link_idx, point_i, dist = self.nearest_link(x, y)
        if link_idx is None:
            return None
        link = self.links[link_idx]
        return {
            'link': link_idx,
            'point_index': point_i,
            'distance': dist,
            'from_node': link['from'],
            'to_node': link['to'],
            'position': list(link['points'][point_i]),
            'heading': heading_at(link['points'], point_i),
        }

    # ── 연결성 ──────────────────────────────────────────────
    def reachable_from(self, node_idx, in_lane=False):
        """node_idx 에서 링크를 따라 갈 수 있는 노드 집합 (자기 자신 포함).

        **돌려주는 집합을 고치지 말 것** — 기억해 둔 것을 그대로 준다.

        그래프는 적재 뒤 바뀌지 않으므로 같은 노드는 늘 같은 답이다. 그런데
        `route_between` 이 스냅 후보(최대 6개)마다 이것을 부르고, 대량 수집의
        카탈로그 훑기는 그 `route_between` 을 후보마다 여러 번 부른다 — 같은
        노드를 수십 번 다시 BFS 했다. 실측 2026-09-19(Sangam · 후보 235곳
        거르기): 격자 색인을 넣은 뒤 남은 3.5초 중 2.7초가 여기였다.

        **전부 기억하지는 않는다.** 그러면 Sangam 에서 176 MB 다 (`REACHABLE_CACHE`
        머리말). 최근 것만 남긴다.

        `in_lane` 이면 **차선 변경 링크를 밟지 않고** 갈 수 있는 곳만 준다.
        이 구분이 없으면 옆 차로가 "이어져 있다" 로 나온다 — Sangam 은 MGeo 가
        자동 생성한 차선 변경 링크가 1,937개(전체의 45%)라 차로끼리 그래프상
        연결되어 있다. 실측 2026-09-22 — `A219AS318019` 끝에서 갈 수 있는 노드가
        전부 1,757개인데 차선 변경 링크를 빼면 1,368개다.

        **경유 경로는 이 구분에 기댄다.** 같은 차선 앞쪽을 찍은 것과 옆 차선을
        찍은 것을 가르는 잣대가 이것이다. 없이 판단하면 상암에서 같은 차선을
        찍어도 차선 변경으로 읽었다 (실측 — 같은 차선 앞 링크 196건 중 125건).
        KIAPI·KATRI 는 차선 변경 링크가 0개라 두 답이 같다.
        """
        cache = self._reachable_in_lane if in_lane else self._reachable
        seen = cache.get(node_idx)
        if seen is not None:
            cache.move_to_end(node_idx)
            return seen

        seen = {node_idx}
        queue = collections.deque([node_idx])
        while queue:
            cur = queue.popleft()
            for link_idx in self.out_links.get(cur, ()):
                if in_lane and self.links[link_idx].get('is_lane_change'):
                    continue
                nxt = self.links[link_idx]['to']
                if nxt is not None and nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)

        cache[node_idx] = seen
        if len(cache) > REACHABLE_CACHE:
            cache.popitem(last=False)               # 가장 오래된 것부터 버린다
        return seen

    def reachable_links_from(self, x, y, candidates=6, max_snap=30.0):
        """클릭 지점에서 갈 수 있는 링크 집합. 지도에서 도착 후보를 칠할 때 쓴다.

        어느 후보 링크를 최종적으로 쓸지는 도착점이 정해져야 알 수 있으므로,
        출발 후보 전체에 대한 합집합을 돌려준다.

        **KIAPI 는 생각보다 잘게 끊겨 있다.** 실측 — 검증된 스폰 링크
        A219AR140196 의 끝에서 도달 가능한 노드는 270개 중 13개뿐이다(짧은
        막다른 가지). 옆 차로 A219AR140192 에서는 104개다. 화면에 표시하지
        않으면 사용자가 "왜 경로가 안 나오는지" 를 알 길이 없다.
        """
        out = set()
        for link_idx, _i, _d in self.nearest_links(x, y, candidates, max_snap):
            link = self.links[link_idx]
            out.add(link_idx)
            nodes = self.reachable_from(link['to'])
            for other in self.links.values():
                if other['from'] in nodes:
                    out.add(other['idx'])
        return out

    def link_between(self, from_node, to_node):
        """두 노드를 직접 잇는 링크 중 가장 짧은 것. 없으면 None."""
        best = None
        for link_idx in self.out_links.get(from_node, ()):
            link = self.links[link_idx]
            if link['to'] == to_node:
                if best is None or link['length'] < best['length']:
                    best = link
        return best

    # ── 경로 탐색 ───────────────────────────────────────────
    def shortest_path(self, start_node, end_node, close_loop=False,
                      point_spacing=None, in_lane=False):
        """start_node -> end_node 최단 경로. 실패하면 MGeoError 를 던진다.

        돌려주는 dict
            node_path   지나는 노드 목록
            link_path   지나는 링크 목록
            raw_points  링크 점을 그대로 이어 붙인 것 (문서의 점 수와 대조용)
            points      주행에 쓰는 점열 (중복 제거 + close_loop + 재샘플링)
            length      raw_points 의 총 길이 [m]
            gap         close_loop 로 메운 이음매 길이 [m] (안 쓰면 0)
        """
        if start_node not in self.nodes:
            raise MGeoError('출발 노드를 모른다: %s' % start_node)
        if end_node not in self.nodes:
            raise MGeoError('도착 노드를 모른다: %s' % end_node)
        if start_node == end_node:
            # 되돌아오는 경로가 아니라 빈 경로가 나온다. 순환로는 가장 짧은
            # 링크에서 끊어 서로 다른 노드를 주는 것이 규약이다.
            raise MGeoError(
                '출발과 도착이 같은 노드다 (%s). 순환로는 한 링크를 빼고 '
                'close_loop 로 닫는다' % start_node)
        if end_node not in self.reachable_from(start_node, in_lane):
            raise MGeoError(
                '%s 에서 %s 로 가는 길이 없다. MGeo 링크는 일방통행이라 '
                '반대편 차로는 이어지지 않는다%s'
                % (start_node, end_node,
                   ' (차선을 바꾸지 않고 재는 중이다)' if in_lane else ''))

        dist = {start_node: 0.0}
        prev = {}
        heap = [(0.0, start_node)]
        done = set()
        while heap:
            cost, node = heapq.heappop(heap)
            if node in done:
                continue
            done.add(node)
            if node == end_node:
                break
            for link_idx in self.out_links.get(node, ()):
                link = self.links[link_idx]
                # 차선을 지키라고 했으면 차선 변경 링크는 밟지 않는다. 상암의
                # 그 링크는 점 2개짜리 자동 생성 연결선이라 차가 따라가면
                # 꺾인다 (`lane_change_route` 머리말).
                if in_lane and link.get('is_lane_change'):
                    continue
                nxt = link['to']
                if nxt is None or nxt in done:
                    continue
                cand = cost + link['length']
                if cand < dist.get(nxt, float('inf')):
                    dist[nxt] = cand
                    prev[nxt] = (node, link_idx)
                    heapq.heappush(heap, (cand, nxt))

        if end_node not in dist:
            raise MGeoError('경로를 찾지 못했다 (%s -> %s)' % (start_node, end_node))

        node_path = [end_node]
        link_path = []
        cur = end_node
        while cur != start_node:
            cur, link_idx = prev[cur]
            node_path.append(cur)
            link_path.append(link_idx)
        node_path.reverse()
        link_path.reverse()

        raw_points = []
        for link_idx in link_path:
            raw_points.extend([list(p) for p in self.links[link_idx]['points']])

        points, link_of_point = self._join(link_path)
        gap = 0.0
        if close_loop:
            closing = self.link_between(end_node, start_node)
            if closing is None:
                raise MGeoError(
                    'close_loop 인데 %s -> %s 링크가 없다' % (end_node, start_node))
            gap = closing['length']
            tail = [list(p) for p in closing['points']]
            if points and _dist(points[-1], tail[0]) < 0.5:
                tail = tail[1:]
            points.extend(tail)
            link_of_point.extend([closing['idx']] * len(tail))
        _checked(points, link_of_point)

        if point_spacing:
            points, link_of_point = resample_labeled(
                points, float(point_spacing), link_of_point)

        return {
            'map': self.map_name,
            'start_node': start_node,
            'end_node': end_node,
            'node_path': node_path,
            'link_path': link_path,
            'raw_points': raw_points,
            'points': points,
            'link_of_point': link_of_point,
            'length': polyline_length(raw_points),
            'gap': gap,
            'closed': bool(close_loop),
        }

    def join_links(self, link_ids, tol=0.5):
        """링크 id 목록을 점열로 — (점, 링크 id). 모르는 id 가 있으면 MGeoError.

        이미 정해진 길을 **그리기 위해** 쓴다. 관리 페이지가 NPC 가 갈 길을
        지도에 그릴 때(`runtime/app._npc_path`), 대량 수집이 놓은 NPC 는 밟을
        링크를 이미 들고 있어(`runtime/traffic.py`) 탐색할 까닭이 없다.
        """
        missing = [lid for lid in link_ids if lid not in self.links]
        if missing:
            raise MGeoError('이 맵에 없는 링크다: %s' % ' '.join(missing[:5]))
        return self._join(list(link_ids), tol=tol)

    def _join(self, link_path, tol=0.5):
        """링크 점을 이어 붙이되 이음매의 중복점을 뺀다. (점, 링크 id) 를 돌려준다.

        **중복점을 뺄 때 꼬리표도 같이 빼야 한다.** 한 군데라도 어긋나면 이후
        모든 점이 한 칸씩 밀려 엉뚱한 링크의 차선 허가를 읽는다. 조용히 틀리는
        종류의 버그라 `_checked` 로 길이를 대조한다.
        """
        out = []
        labels = []
        for link_idx in link_path:
            pts = [list(p) for p in self.links[link_idx]['points']]
            if out and _dist(out[-1], pts[0]) < tol:
                pts = pts[1:]
            out.extend(pts)
            labels.extend([link_idx] * len(pts))
        return _checked(out, labels)

    # ── 클릭 두 점으로 경로 만들기 ──────────────────────────
    def route_between(self, start_xy, goal_xy, point_spacing=0.5,
                      candidates=6, max_snap=30.0):
        """지도에서 찍은 두 점을 잇는 주행 경로.

        **링크를 클릭 지점에서 자른다.** 노드로만 스냅하면 경로가 링크 시작점까지
        되돌아가고 차량도 거기 놓인다. KIAPI 주력 루프는 링크 평균 길이가 184 m 라
        클릭한 곳에서 100 m 넘게 뒤로 밀리는 일이 실제로 생긴다.

            출발  고른 링크의 클릭 지점부터 그 링크 끝까지
            중간  링크 끝 노드 -> 도착 링크 시작 노드 최단 경로
            도착  도착 링크 시작부터 클릭 지점까지

        어느 링크를 고를지는 후보를 여러 개 놓고 **경로가 성립하는 조합 중
        스냅 거리 합이 가장 작은 것**으로 정한다. 가까운 링크 하나만 쓰면 옆
        차로나 짧은 진출 링크에 붙어 "길이 없다" 가 된다 (`nearest_links` 참고).
        """
        src_list = self.nearest_links(start_xy[0], start_xy[1], candidates, max_snap)
        dst_list = self.nearest_links(goal_xy[0], goal_xy[1], candidates, max_snap)
        if not src_list or not dst_list:
            raise MGeoError(
                '클릭 지점 %.0f m 안에 링크가 없다. 도로 위를 찍을 것' % max_snap)

        best = None
        reasons = []
        for src_idx, src_i, src_d in src_list:
            src_link = self.links[src_idx]
            reach = self.reachable_from(src_link['to'])
            for dst_idx, dst_i, dst_d in dst_list:
                dst_link = self.links[dst_idx]
                same_forward = (src_idx == dst_idx and dst_i >= src_i)
                if not same_forward and dst_link['from'] not in reach:
                    reasons.append('%s -> %s 연결 없음' % (src_idx, dst_idx))
                    continue
                score = (round(src_d + dst_d, 3), )
                if best is not None and score >= best[0]:
                    continue
                built = self._build_route(src_link, src_i, dst_link, dst_i,
                                          same_forward)
                best = (score, src_d, dst_d, built)

        if best is None:
            raise MGeoError(
                '두 지점을 잇는 길이 없다. MGeo 링크는 일방통행이라 반대 차로로는 '
                '이어지지 않는다 (후보 %d x %d 조합을 모두 확인했다)'
                % (len(src_list), len(dst_list)))

        _, src_d, dst_d, built = best
        points = built['points']
        link_of_point = built['link_of_point']
        raw_length = polyline_length(points)
        if point_spacing:
            points, link_of_point = resample_labeled(
                points, float(point_spacing), link_of_point)

        return {
            'map': self.map_name,
            'start': {
                'position': built['start_point'],
                'heading': built['start_heading'],
                'link': built['link_path'][0],
                'snap_distance': src_d,
            },
            'goal': {
                'position': built['goal_point'],
                'link': built['link_path'][-1],
                'snap_distance': dst_d,
            },
            'link_path': built['link_path'],
            'node_path': built['node_path'],
            'points': points,
            # 점마다 그 점이 나온 링크 id. points 와 길이가 같다.
            # 회피(lattice)가 차선 정보를 되찾는 유일한 통로다 (`mgeo/lanes.py`).
            'link_of_point': link_of_point,
            'length': raw_length,
            'closed': False,
        }

    # ── 인접 차선 경로 ──────────────────────────────────────
    #
    # 옆 차선에서 나란히 달리는 시나리오를 만들려면 SUSPECT 전용 경로가
    # 필요하다. **좌표를 차선 폭만큼 밀어 `route_between` 을 다시 돌리면 안 된다**
    # (실측 2026-09-17) — 스냅 후보 중 거리 합으로 고르기 때문에 KIAPI 에서
    # 기대한 인접 링크(`A219AR140004`) 대신 두 칸 옆(`A219AR140100`)이 잡히고
    # 두 경로 횡거리가 3.5 m 가 아니라 4.9 m 가 됐다. 그래서 MGeo 가 들고 있는
    # 차선 변경 목적지 링크(`left_dst`·`right_dst`)를 직접 따라간다.
    #
    # 실측 — 200 m 이상 기준 체인 95개 중 우측 인접 체인이 끊기지 않는 것 67개
    # (71%). 나머지는 짧은 연결 링크 하나가 빠진 경우라 아래 `bridge_m` 로 메운다.
    LANE_SIDES = ('left', 'right')

    # 이웃으로 인정할 횡편차 범위 [m]. 차선 폭(KIAPI 274개 전부 3.5)에서 이만큼
    # 벗어나면 옆 차선이 아니라 다른 도로다 — 실측으로 16.6 m 짜리가 있다
    # (`A219AR140026`).
    LANE_GAP_RANGE = (2.0, 6.5)
    # 이웃의 진행 방향이 이만큼 넘게 다르면 옆 차선이 아니다 (역주행·교차).
    #   **`opp_traffic` 플래그로는 걸러지지 않는다** — KIAPI 274개 전부 False 인데
    #   `A219AR140063` 과 `A219AR140093` 은 차선 변경 이웃으로 적혀 있으면서
    #   진행 방향이 169도 다르다 (실측 2026-09-17).
    LANE_HEADING_TOL_DEG = 60.0

    def lane_neighbour(self, link_idx, side):
        """`link_idx` 의 `side` 쪽 옆 차선 링크. 없으면 None.

        **MGeo 의 좌/우 플래그를 그대로 쓰지 않는다.** KIAPI 의 5차로 구간
        (`A219AR140056`~`140060`)은 `right_lane_change_dst_link_idx` 가 기하적으로
        **왼쪽** 링크를 가리킨다 (실측 2026-09-17 — 140056 의 right_dst 인 140057 은
        +4.43 m, 즉 좌측). 플래그를 믿으면 "1칸 우측" 을 요청한 run 이 좌측 차선을
        달리고, 그 사실이 `lane_side` 라벨에는 남지 않는다. 실제로 20세트 중 3회
        그렇게 나왔다 (`runs/20260917-123204-batch-lane_relative` 의 run 4·10·15).

        그래서 **양쪽 후보를 다 놓고 부호로 고른다.** 플래그는 "여기서 차선을
        바꿀 수 있다" 는 힌트로만 쓰고, 어느 쪽인지는 기하가 답한다.
        """
        if side not in self.LANE_SIDES:
            raise MGeoError('모르는 차선 방향이다: %r' % (side,))
        key = (link_idx, side)
        if key in self._neighbours:
            return self._neighbours[key]
        found = self._lane_neighbour(link_idx, side)
        self._neighbours[key] = found
        return found

    def _lane_neighbour(self, link_idx, side):
        link = self.links.get(link_idx)
        if link is None or link.get('is_lane_change'):
            return None
        want_left = (side == 'left')
        lo, hi = self.LANE_GAP_RANGE

        best = None
        for key in ('left_dst', 'right_dst'):
            other = self.links.get(link.get(key))
            if other is None or other.get('opp_traffic'):
                continue
            offset = lane_offset_median(link['points'], other['points'])
            if (offset > 0) != want_left:
                continue
            if not (lo <= abs(offset) <= hi):
                continue
            delta = (heading_at(other['points'], len(other['points']) // 2)
                     - heading_at(link['points'], len(link['points']) // 2)
                     + 540.0) % 360.0 - 180.0
            if abs(delta) > self.LANE_HEADING_TOL_DEG:
                continue
            if best is None or abs(offset) < abs(best[1]):
                best = (other['idx'], offset)
        return None if best is None else best[0]

    def parallel_route(self, base, side, point_spacing=0.5, bridge_m=40.0):
        """기준 경로의 한 칸 옆 차선을 달리는 경로. 없으면 MGeoError.

        `route_between` 과 **같은 모양의 dict** 를 돌려준다. 받는 쪽(참값 AD ·
        `LaneMap` · 기록)이 기준 경로와 구분 없이 쓸 수 있어야 하기 때문이다.

        기준 경로의 링크마다 인접 링크를 찾아 이어 붙이고, 양 끝은 기준 경로의
        시작·도착 지점을 인접 링크에 투영한 곳에서 자른다. 자르지 않으면 경로가
        링크 시작점까지 되돌아가 두 차의 출발선이 어긋난다 (`route_between`
        머리말의 같은 이유다).
        """
        if side not in self.LANE_SIDES:
            raise MGeoError('모르는 차선 방향이다: %r' % (side,))
        korean = '좌' if side == 'left' else '우'

        # 1) 기준 링크 -> 인접 링크. **어느 쪽인지는 기하가 정한다**
        #    (`lane_neighbour` 머리말의 실측). 중복은 접는다 — 짧은 링크 둘이 같은
        #    인접 링크를 가리키는 일이 있다.
        chain = []
        for link_idx in base['link_path']:
            link = self.links.get(link_idx)
            if link is None:
                raise MGeoError('기준 경로에 없는 링크가 있다: %s' % link_idx)
            if link.get('is_lane_change'):
                raise MGeoError('기준 경로가 차선 변경 링크(%s)를 지난다. '
                                '그 위에서는 옆 차선을 정의할 수 없다' % link_idx)
            other = self.lane_neighbour(link_idx, side)
            if other is None:
                raise MGeoError('%s 의 %s 쪽에 옆 차선이 없다' % (link_idx, korean))
            if not chain or chain[-1] != other:
                chain.append(other)

        # 2) 종방향 연결. 끊긴 곳은 짧은 연결 링크로 메운다 — 그보다 길면
        #    옆 차선이 아니라 다른 길로 새는 것이다.
        bridged = []
        full = [chain[0]]
        for a, b in zip(chain, chain[1:]):
            la, lb = self.links[a], self.links[b]
            if la['to'] == lb['from']:
                full.append(b)
                continue
            try:
                mid = self.shortest_path(la['to'], lb['from'])
            except MGeoError:
                raise MGeoError('인접 차선 체인이 %s -> %s 에서 끊긴다' % (a, b))
            length = sum(self.links[m]['length'] for m in mid['link_path'])
            if length > bridge_m:
                raise MGeoError('인접 차선 체인이 %s -> %s 에서 %.0f m 벌어진다 '
                                '(한도 %.0f m)' % (a, b, length, bridge_m))
            bridged.extend(mid['link_path'])
            full.extend(mid['link_path'] + [b])

        # 3) 양 끝을 기준 경로의 시작·도착 지점에 맞춰 자른다
        head = self.links[full[0]]
        tail = self.links[full[-1]]
        start_i = _nearest_point_index(head['points'], base['start']['position'])
        goal_i = _nearest_point_index(tail['points'], base['goal']['position'])

        if len(full) == 1:
            if goal_i <= start_i:
                raise MGeoError('인접 링크 %s 에서 진행 방향이 뒤집힌다' % full[0])
            points = [list(p) for p in head['points'][start_i:goal_i + 1]]
            labels = [full[0]] * len(points)
        else:
            points = [list(p) for p in head['points'][start_i:]]
            labels = [full[0]] * len(points)
            for link_idx in full[1:-1]:
                chunk = [list(p) for p in self.links[link_idx]['points']]
                chunk_labels = [link_idx] * len(chunk)
                if points and chunk and _dist(points[-1], chunk[0]) < 0.5:
                    chunk, chunk_labels = chunk[1:], chunk_labels[1:]
                points.extend(chunk)
                labels.extend(chunk_labels)
            last = [list(p) for p in tail['points'][:goal_i + 1]]
            last_labels = [full[-1]] * len(last)
            if points and last and _dist(points[-1], last[0]) < 0.5:
                last, last_labels = last[1:], last_labels[1:]
            points.extend(last)
            labels.extend(last_labels)

        points, labels = _checked(points, labels)
        if len(points) < 2:
            raise MGeoError('인접 차선 경로에 점이 부족하다')

        # **만든 경로가 정말 그쪽에 있는지 확인한다.** 링크 단위로 골랐어도 이어
        # 붙이는 과정에서 다리(bridge) 링크가 섞이므로, 최종 기하로 한 번 더 본다.
        # 이 검사가 없어서 20세트 중 3회가 반대쪽 차선을 달렸다.
        offset = lane_offset_median(base['points'], points)
        if (offset > 0) != (side == 'left'):
            raise MGeoError(
                '만든 경로가 %s 쪽이 아니다 (횡편차 %+.2f m). 링크 %s'
                % (korean, offset, ' '.join(full[:4])))
        lo, hi = self.LANE_GAP_RANGE
        if not (lo <= abs(offset) <= hi):
            raise MGeoError('옆 차선 간격이 %.2f m 다 (허용 %.1f~%.1f m). 링크 %s'
                            % (abs(offset), lo, hi, ' '.join(full[:4])))
        raw_length = polyline_length(points)
        if point_spacing:
            points, labels = resample_labeled(points, float(point_spacing), labels)

        return {
            'map': self.map_name,
            'start': {
                'position': list(points[0]),
                'heading': heading_at(points, 0),
                'link': full[0],
                'snap_distance': _dist(points[0], base['start']['position']),
            },
            'goal': {
                'position': list(points[-1]),
                'link': full[-1],
                'snap_distance': _dist(points[-1], base['goal']['position']),
            },
            'link_path': full,
            'node_path': [],
            'points': points,
            'link_of_point': labels,
            'length': raw_length,
            'closed': False,
            # 아래 셋은 인접 경로에만 있다. 무엇을 기준으로 만든 것인지 기록에
            # 남겨야 사후에 "정말 한 칸 옆이었는가" 를 확인할 수 있다.
            'lane_side': side,
            # 기준 경로에 대한 부호 있는 횡편차 [m]. 좌측 양수.
            # **라벨이 아니라 실측이다** — 이 값과 `lane_side` 가 어긋나면 위에서
            # 거절된다.
            'lane_offset_m': round(offset, 2),
            'base_link_path': list(base['link_path']),
            'bridge_links': bridged,
        }

    # ── 차선 변경 경로 ──────────────────────────────────────
    #
    # 곧게 달리다 한 칸 옆으로 옮겨 가는 SUSPECT 전용 경로다. 나란한 두 경로를
    # **기하로 잇는다.** 대안 둘은 여기서 쓸 수 없다 (실측 2026-09-19) —
    #
    #   MGeo 의 차선 변경 링크   KIAPI·KATRI 에 **0개**다. Sangam 에만 1,937개
    #                            있는데 전부 점 2개짜리 자동 생성 연결선이라
    #                            차가 따라가면 꺾인다
    #   주행 중 AD 에 지령        회피(lattice)는 장애물 반응이라 **언제 어디서**
    #                            바꿀지 정할 수 없다. 의도 기록과 실제가 어긋난다
    #
    # 경로에 박아 두면 참값 AD·기록·NPC·미리보기가 지금까지의 경로 dict 를 그대로
    # 쓰고, "몇 m 지점에서 몇 m 에 걸쳐 바꿨는가" 가 기록과 정확히 일치한다.
    def lane_change_route(self, base, other, start_s, length, point_spacing=0.5):
        """`base` 를 달리다 `start_s` 부터 `length` 동안 `other` 로 옮겨 가는 경로.

        두 경로는 나란한 이웃이어야 한다 — `parallel_route` 가 만든 것을 넘긴다.
        `route_between` 과 **같은 모양의 dict** 를 돌려주고(받는 쪽이 구분 없이
        쓴다), `lane_change` 키에 무엇을 어디서 했는지를 담는다.

        **두 경로의 대응은 호길이로 잡는다.** 전이 시작점 하나만 목표 차선에
        투영하고, 그 뒤로는 같은 거리를 간 점끼리 짝지운다. 점마다 투영하면
        미리보기 한 줄이 그만큼 느려지는데(행 100개를 그린다), 나란한 차선이라
        답은 같다.
        """
        src, dst = base['points'], other['points']
        src_labels = base.get('link_of_point') or []
        dst_labels = other.get('link_of_point') or []
        if len(src) < 2 or len(dst) < 2:
            raise MGeoError('차선 변경에 쓸 경로에 점이 부족하다')
        if len(src_labels) != len(src) or len(dst_labels) != len(dst):
            # 꼬리표가 없으면 회피가 차선 허가를 되찾지 못한다 (`mgeo/lanes.py`).
            raise MGeoError('차선 변경에 쓸 경로에 링크 꼬리표가 없다')

        cum, dst_cum = cumulative_length(src), cumulative_length(dst)
        start_s, length = float(start_s), float(length)
        if length <= 0.0:
            raise MGeoError('차선 변경 구간이 0 m 다')
        end_s = start_s + length
        if start_s <= 0.0 or end_s >= cum[-1]:
            raise MGeoError(
                '차선 변경 구간(%.0f~%.0f m)이 경로(%.0f m) 안에 들어가지 않는다'
                % (start_s, end_s, cum[-1]))

        anchor = project_on_path(dst, _point_at_length(src, cum, start_s), dst_cum)
        if anchor['s'] + length >= dst_cum[-1]:
            raise MGeoError('옆 차선 경로(%.0f m)에 차선 변경을 끝낼 길이가 남지 않는다'
                            % dst_cum[-1])

        points, labels = [], []
        for i, p in enumerate(src):
            s = cum[i]
            if s > end_s:
                break
            if s <= start_s:
                points.append(list(p[:2]))
                labels.append(src_labels[i])
                continue
            w = smoothstep((s - start_s) / length)
            j = _index_at_length(dst_cum, anchor['s'] + (s - start_s))
            q = dst[j]
            points.append([p[0] + (q[0] - p[0]) * w, p[1] + (q[1] - p[1]) * w])
            # 꼬리표는 **가까운 쪽 차선**이다. 회피가 보는 차선 허가가 이것이고,
            # 절반을 넘은 차는 이미 옆 차선에 있다.
            labels.append(src_labels[i] if w < 0.5 else dst_labels[j])

        # 옮겨 간 뒤에는 목표 차선을 끝까지 탄다
        tail = _index_at_length(dst_cum, anchor['s'] + length)
        for k in range(tail + 1, len(dst)):
            points.append(list(dst[k][:2]))
            labels.append(dst_labels[k])

        points, labels = _checked(points, labels)
        if len(points) < 2:
            raise MGeoError('차선 변경 경로에 점이 부족하다')
        raw_length = polyline_length(points)
        if point_spacing:
            points, labels = resample_labeled(points, float(point_spacing), labels)

        link_path = []
        for label in labels:
            if not link_path or link_path[-1] != label:
                link_path.append(label)

        return {
            'map': self.map_name,
            'start': {
                'position': list(points[0]),
                'heading': heading_at(points, 0),
                'link': labels[0],
                'snap_distance': _dist(points[0], base['points'][0]),
            },
            'goal': {
                'position': list(points[-1]),
                'link': labels[-1],
                'snap_distance': _dist(points[-1], other['points'][-1]),
            },
            'link_path': link_path,
            'node_path': [],
            'points': points,
            'link_of_point': labels,
            'length': raw_length,
            'closed': False,
            # 차선 변경 경로에만 있다. **무엇을 어디서 했는가** 가 기록으로
            # 남아야 사후에 라벨과 실측을 맞춰 볼 수 있다.
            'lane_change': {
                'side': other.get('lane_side'),
                'start_s': round(start_s, 1),
                'length_m': round(length, 1),
                # 기준 차선에 대한 목표 차선의 부호 있는 횡편차 (좌측 양수)
                'offset_m': other.get('lane_offset_m'),
                'from_links': list(base['link_path']),
                'to_links': list(other['link_path']),
            },
        }

    # ── 경유점을 거치는 경로 ────────────────────────────────
    #
    # 시작점과 도착점 사이에 여러 점을 찍고 **그 점들을 순서대로 모두** 지난다.
    # 점 사이 한 구간을 leg 라 부른다.
    #
    # 두 가지를 지키지 않으면 조용히 틀린 경로가 나온다 —
    #
    #   이음매 고정   leg 마다 `route_between` 을 따로 부르면 안 된다. 그쪽은
    #                 양 끝 스냅 후보 중 **거리 합**으로 고르므로, 앞 leg 이
    #                 도착한 차로와 뒤 leg 이 출발하는 차로가 갈릴 수 있다
    #                 (차로 간격이 3.5 m 다). 앞 leg 의 도착 (링크, 점 번호) 를
    #                 다음 leg 의 출발로 **못 박는다**.
    #   차선 변경     옆 차선에 찍은 경유점은 탐색으로 갈 수 없다. KIAPI·KATRI 는
    #                 차선 변경 링크가 **0개**라(`lane_change_route` 머리말)
    #                 "길이 없다" 가 나거나, 있더라도 루프를 한 바퀴 도는 엉뚱한
    #                 경로가 나온다. 그래서 탐색보다 **먼저** 옆 차선인지 보고,
    #                 맞으면 기하로 전이를 합성한다.

    # 옆 차선으로 몇 칸까지 인정하는가. 두 칸은 전이를 두 번 이어 붙인다.
    LANE_MAX_STEPS = 2
    # 전이를 시작하기 전에 곧게 달리는 거리 [m]. 0 으로 두면 leg 이 시작하자마자
    # 조향이 들어가는데, 앞 leg 이 방금 차선 변경으로 끝났다면 그 꼬리에 바로
    # 겹친다.
    LANE_LEAD_M = 5.0
    # 두 칸을 옮길 때 전이 사이에 두는 거리 [m]. 붙여 놓으면 한 번에 7 m 를
    # 옮기는 것과 같아져 "한 칸씩 두 번" 이라는 기록과 거동이 어긋난다.
    LANE_SETTLE_M = 10.0
    # 전이를 끝내고 leg 끝까지 남겨 두는 꼬리 [m]. `lane_change_route` 가 구간이
    # 경로 안에 **들어가야** 한다고 요구한다.
    LANE_TAIL_M = 1.0
    # 이웃한 두 점이 이만큼도 안 떨어져 있으면 겹쳐 찍은 것이다 [m].
    MIN_MARK_GAP_M = 1.0
    LANE_OPPOSITE = {'left': 'right', 'right': 'left'}

    def mirror_link(self, link_idx, side, steps):
        """`side` 쪽으로 `steps` 칸 옆에 있는 링크에서 **되돌아온** 링크.

        `side` 쪽으로 옮겨 갈 때의 출발 차선을 찾는 데 쓴다. 없으면 None.
        """
        cur = link_idx
        for _ in range(steps):
            cur = self.lane_neighbour(cur, self.LANE_OPPOSITE[side])
            if cur is None:
                return None
        return cur

    def lane_change_plan(self, src_link, src_i, dst_idx):
        """`dst_idx` 로 가려면 어느 쪽으로 몇 칸인가. (방향, 칸수, 기준 링크) 또는 None.

        **목표 링크에서 되비춰 찾는다.** 출발 링크의 이웃만 훑으면 경유점이 링크
        하나를 넘어가는 순간 못 찾는데, KIAPI 는 링크 길이 중앙값이 35 m 라
        (274개 중 177개가 60 m 미만) 그쪽이 오히려 보통이다. 되비춘 링크가
        출발 링크에서 **앞으로 갈 수 있는 곳**이면 그 사이에서 차선을 바꾸면 된다.

        옆 차선 관계는 KIAPI 193쌍 중 190쌍(98%)이 양방향이라 되비추기가 성립한다.

        **차선을 지킨 채로 되비춘 링크에 닿는지 본다** (`reachable_from(in_lane)`).
        그냥 재면 상암에서 옆 차로가 늘 "이어져 있다" 로 나와 같은 차선 앞쪽을
        찍은 것까지 차선 변경으로 읽는다 — 자동 생성 차선 변경 링크가 차로끼리를
        이어 두기 때문이다 (실측 — 같은 차선 앞 링크 196건 중 125건을 오판했다).
        """
        for steps in range(1, self.LANE_MAX_STEPS + 1):
            for side in self.LANE_SIDES:
                mirror = self.mirror_link(dst_idx, side, steps)
                if mirror is None:
                    continue
                if mirror == src_link['idx']:
                    return side, steps, mirror
                if self.links[mirror]['from'] in self.reachable_from(
                        src_link['to'], in_lane=True):
                    return side, steps, mirror
        return None

    def _as_route(self, points, labels, snap_start=0.0, snap_goal=0.0):
        """점열과 꼬리표를 `route_between` 과 **같은 모양의 dict** 로 감싼다.

        받는 쪽(참값 AD · `LaneMap` · 기록 · 미리보기)이 어떻게 만든 경로인지
        구분하지 않는 것이 이 모듈의 규약이다.
        """
        points, labels = _checked(points, labels)
        if len(points) < 2:
            raise MGeoError('경로에 점이 부족하다')
        link_path = []
        for label in labels:
            if not link_path or link_path[-1] != label:
                link_path.append(label)
        return {
            'map': self.map_name,
            'start': {
                'position': list(points[0]),
                'heading': heading_at(points, 0),
                'link': labels[0],
                'snap_distance': snap_start,
            },
            'goal': {
                'position': list(points[-1]),
                'link': labels[-1],
                'snap_distance': snap_goal,
            },
            'link_path': link_path,
            # 경유 경로는 leg 마다 다른 방식으로 만들어져 노드 목록이 이어지지
            # 않는다. 지금 이것을 읽는 곳은 없다 (`route_between` 만 채운다).
            'node_path': [],
            'points': points,
            'link_of_point': labels,
            'length': polyline_length(points),
            'closed': False,
        }

    def _lane_change_leg(self, src_link, src_i, mirror_idx, goal_xy, side, steps,
                         change_m, point_spacing):
        """옆 차선에 찍은 경유점까지 가는 leg. 전이를 기하로 합성한다.

        기준 구간은 출발 자리에서 **되비춘 지점까지 탐색으로** 만든다 (`mirror_idx`
        는 경유점을 출발 차선으로 되비춘 링크다). 링크 하나에 가두면 안 된다 —
        KIAPI 링크는 중앙값이 35 m 인데 차선 변경에는 50 m 안팎이 필요해 지도의
        대부분에서 성립하지 않는다 (`lane_change_plan`).
        """
        mirror_link = self.links[mirror_idx]
        mirror_i = _nearest_point_index(mirror_link['points'], goal_xy)
        same_link = (mirror_idx == src_link['idx'])
        if same_link and mirror_i <= src_i:
            raise MGeoError('옆 차선 경유점이 진행 방향 뒤에 있다')

        built = self._build_route(src_link, src_i, mirror_link, mirror_i,
                                  same_link, in_lane=True)
        base_points, base_labels = built['points'], built['link_of_point']
        if point_spacing:
            base_points, base_labels = resample_labeled(
                base_points, float(point_spacing), base_labels)
        base = self._as_route(base_points, base_labels)

        # 되비춘 자리가 정말 경유점 옆인가. 되비추기가 끊기거나 엉뚱한 링크로
        # 이어지면 여기서 드러난다 — 기하로 한 번 더 본다.
        gap = _dist(base['points'][-1], goal_xy)
        limit = steps * self.LANE_GAP_RANGE[1] + 2.0
        if gap > limit:
            raise MGeoError('되비춘 기준 자리가 경유점에서 %.0f m 떨어져 있다 '
                            '(한도 %.0f m)' % (gap, limit))

        # 전이 길이 — 요청한 만큼 쓰되 구간에 안 들어가면 줄인다. 최소 아래로는
        # 줄이지 않는다. 그 밑은 조향이 꺾인다 (`LANE_CHANGE_MIN_M`).
        usable = (base['length'] - self.LANE_LEAD_M
                  - (steps - 1) * self.LANE_SETTLE_M - self.LANE_TAIL_M)
        length = min(float(change_m), usable / steps) if usable > 0 else 0.0
        if length < LANE_CHANGE_MIN_M:
            raise MGeoError(
                '앞 구간이 %.0f m 라 %d칸 차선 변경이 들어가지 않는다 '
                '(칸마다 최소 %.0f m 가 필요하다). 경유점을 더 앞에 찍을 것'
                % (base['length'], steps, LANE_CHANGE_MIN_M))

        # 한 칸씩 나란한 경로를 미리 만들어 둔다. 두 칸이면 첫 칸을 기준으로
        # 다시 한 칸 옆을 잡는다 — 좌표를 7 m 밀어 한 번에 찾으면 안 되는 까닭은
        # `parallel_route` 머리말에 있다.
        lanes = []
        prev = base
        for _ in range(steps):
            prev = self.parallel_route(prev, side, point_spacing=point_spacing)
            lanes.append(prev)

        route = base
        at = self.LANE_LEAD_M
        changes = []
        for lane in lanes:
            route = self.lane_change_route(route, lane, at, length,
                                           point_spacing=point_spacing)
            changes.append(dict(route['lane_change']))
            at += length + self.LANE_SETTLE_M
        done = at - self.LANE_SETTLE_M      # 마지막 전이가 끝나는 호길이

        # 끝을 경유점 바로 옆으로 다듬는다. 위의 자르기(`parallel_route`)는 링크
        # 점 간격(KIAPI 2.36 m)으로 끊기고 칸마다 한 번씩 쌓여, 두 칸이면 경유점을
        # 3 m 쯤 지나쳐 끝났다 (실측). 여기서는 0.5 m 간격 점열에 투영하므로
        # 오차가 점 간격 안으로 들어온다. **전이가 끝난 뒤에만** 자른다 —
        # 옮겨 가는 도중에 자르면 차선 사이에서 leg 이 끝난다.
        end = project_on_path(route['points'], goal_xy)
        if done < end['s'] < route['length']:
            cut = end['index'] + 1
            route = self._as_route(route['points'][:cut],
                                   route['link_of_point'][:cut])

        last = route['link_of_point'][-1]
        return route, changes, (last, _nearest_point_index(
            self.links[last]['points'], route['points'][-1]))

    def _normal_leg(self, src_link, src_i, dst_link, dst_i, same_forward,
                    point_spacing, in_lane=True):
        """탐색으로 가는 leg. `route_between` 이 쓰는 것과 같은 조립이다.

        **기본은 차선을 지키는 것이다.** 상암의 차선 변경 링크는 점 2개짜리
        자동 생성 연결선이라, 최단경로가 그리로 질러가면 차가 경유점 사이에서
        슬그머니 차로를 바꾸며 꺾인다. 차선을 바꾸는 것은 사람이 옆 차선을
        찍었을 때뿐이어야 한다.
        """
        built = self._build_route(src_link, src_i, dst_link, dst_i, same_forward,
                                  in_lane=in_lane)
        points, labels = built['points'], built['link_of_point']
        if point_spacing:
            points, labels = resample_labeled(points, float(point_spacing), labels)
        return self._as_route(points, labels), [], (dst_link['idx'], dst_i)

    # 같은 차선 앞쪽이라고 보려면 돌아가는 길이 직선거리의 몇 배까지 허용되나.
    SAME_LANE_DETOUR = 3.0
    SAME_LANE_SLACK_M = 50.0

    def near_in_lane(self, from_node, to_node, limit):
        """`limit` [m] 안에서 **차선을 지킨 채** `to_node` 에 닿는가.

        "같은 차선 앞쪽을 찍었나, 옆 차선을 찍었나" 를 가르는 잣대다. 닿는지만
        보면 안 된다 — KIAPI 는 순환로라 옆 차로도 **한 바퀴 돌면** 닿는다
        (실측 3.7 km). 그걸 같은 차선으로 읽으면 옆 차선을 찍어도 차선 변경이
        안 나온다. 그래서 거리를 함께 본다: 직선거리에 견줘 한참 돌아가야
        한다면 그것은 같은 차선이 아니다.

        한도를 넘는 가지는 더 펼치지 않는다. 지도가 커도(상암 4,309 링크) 비용이
        한도 안쪽에만 든다.
        """
        if from_node == to_node:
            return True
        dist = {from_node: 0.0}
        heap = [(0.0, from_node)]
        done = set()
        while heap:
            cost, node = heapq.heappop(heap)
            if node in done:
                continue
            done.add(node)
            if node == to_node:
                return True
            for link_idx in self.out_links.get(node, ()):
                link = self.links[link_idx]
                if link.get('is_lane_change') or link['to'] is None:
                    continue
                cand = cost + link['length']
                if cand > limit or cand >= dist.get(link['to'], float('inf')):
                    continue
                dist[link['to']] = cand
                heapq.heappush(heap, (cand, link['to']))
        return False

    def _lane_candidates(self, xy, candidates, max_snap):
        """찍은 자리의 스냅 후보 — **차선 변경 링크는 뺀다.**

        경유점은 "이 차로의 이 자리를 지나라" 는 뜻이다. 차로와 차로를 잇는
        연결선은 지나갈 자리가 아니다. 상암은 그 연결선이 전체 링크의 45%
        (1,937개)라 빼지 않으면 찍은 자리가 수시로 거기에 붙는다.
        """
        found = [c for c in self.nearest_links(xy[0], xy[1], candidates, max_snap)
                 if not self.links[c[0]].get('is_lane_change')]
        return found

    def _pick_leg(self, srcs, dsts, goal_xy, what, change_m, point_spacing):
        """한 leg 을 만든다. (경로, 차선 변경 목록, 다음 leg 의 출발 못).

        후보 조합을 **스냅 거리 합이 작은 순서로** 본다 (`route_between` 과 같은
        잣대다). 한 조합 안에서는 이 차례로 본다 —

            ① 같은 링크 앞쪽                    그대로 간다
            ② 차선을 지켜 멀지 않게 닿는 곳     그대로 간다
            ③ 옆 차선                           전이를 합성한다
            ④ 차선을 지켜 닿기는 하는 곳        그대로 간다
            ⑤ 차선을 바꿔야만 닿는 곳           탐색에 맡긴다

        **②의 "멀지 않게" 가 핵심이다.** 닿는지만 보면 KIAPI 의 옆 차로도 루프를
        한 바퀴(3.7 km) 돌아 닿으므로 옆 차선을 찍어도 직진이 되고, 거꾸로 ③을
        앞에 두면 상암에서 같은 차선 앞쪽을 찍어도 차선 변경으로 읽는다
        (실측 — 같은 차선 앞 링크 196건 중 125건). 둘을 가르는 것은 연결이
        아니라 **얼마나 돌아가는가** 다 (`near_in_lane`).
        """
        combos = sorted(
            ((src_d + dst_d, src_idx, src_i, dst_idx, dst_i)
             for src_idx, src_i, src_d in srcs
             for dst_idx, dst_i, dst_d in dsts),
            key=lambda t: t[0])

        reasons = []
        for rank, (_score, src_idx, src_i, dst_idx, dst_i) in enumerate(combos):
            src_link, dst_link = self.links[src_idx], self.links[dst_idx]

            if src_idx == dst_idx and dst_i > src_i:
                return self._normal_leg(src_link, src_i, dst_link, dst_i, True,
                                        point_spacing)

            # 같은 차선 앞쪽을 찍은 것인가. 차선을 지킨 채 **멀리 돌지 않고**
            # 닿으면 그렇다 (`near_in_lane`).
            straight = _dist(src_link['points'][src_i], goal_xy)
            if self.near_in_lane(src_link['to'], dst_link['from'],
                                 straight * self.SAME_LANE_DETOUR
                                 + self.SAME_LANE_SLACK_M):
                return self._normal_leg(src_link, src_i, dst_link, dst_i, False,
                                        point_spacing)

            plan = self.lane_change_plan(src_link, src_i, dst_idx)
            if plan is not None:
                try:
                    return self._lane_change_leg(
                        src_link, src_i, plan[2], goal_xy, plan[0], plan[1],
                        change_m, point_spacing)
                except MGeoError as exc:
                    # **가장 가까운 조합이면 여기서 멈춘다.** 찍은 자리에 가장
                    # 가까운 것이 옆 차선이라면 그것이 의도다. 다음 후보로
                    # 넘어가면 대개 같은 차선을 그대로 직진하는 leg 이 잡혀,
                    # 사용자는 차선을 바꾸라고 찍은 줄도 모르고 안 바뀐 경로를
                    # 받는다 (실측 — 9 m 앞 옆 차선을 찍으면 그냥 직진했다).
                    if rank == 0:
                        raise MGeoError('%s — %s' % (what, exc))
                    reasons.append('%s -> %s 차선 변경 불가: %s'
                                   % (src_idx, dst_idx, exc))
                    continue

            if dst_link['from'] in self.reachable_from(src_link['to'],
                                                       in_lane=True):
                return self._normal_leg(src_link, src_i, dst_link, dst_i, False,
                                        point_spacing)
            if dst_link['from'] in self.reachable_from(src_link['to']):
                # 차선을 바꿔야만 닿는다. 마지막 수단으로 탐색에 맡긴다 —
                # 상암의 자동 생성 연결선을 밟게 되지만 "길이 없다" 보다 낫다.
                return self._normal_leg(src_link, src_i, dst_link, dst_i, False,
                                        point_spacing, in_lane=False)
            reasons.append('%s -> %s 연결 없음' % (src_idx, dst_idx))

        raise MGeoError('%s 까지 가는 길이 없다 (후보 %d 조합을 모두 확인했다) — %s'
                        % (what, len(combos), ' · '.join(reasons[:3])))

    def route_through(self, waypoints, point_spacing=0.5, candidates=6,
                      max_snap=30.0, change_m=None):
        """경유점을 순서대로 모두 지나는 주행 경로.

        `waypoints` 는 [시작점, 경유점..., 도착점] 이고 두 개 이상이어야 한다.

        **점이 두 개여도 `route_between` 으로 넘기지 않는다.** 화면은 점을 찍을
        때마다 지금까지의 점을 통째로 보내므로(`web/static/app.js` 의 `postVia`)
        두 번째 클릭은 늘 점 두 개다. 넘겨 버리면 그 클릭에서만 차선 변경이
        빠지고, 그쪽은 스냅 거리 합으로 후보를 고르는 탓에 **옆 차선을 찍어도
        조용히 같은 차선으로** 붙는다. 경유 경로의 첫 구간도 다른 구간과 똑같이
        다뤄야 한다. 두 점을 그냥 잇는 것은 `route_between` 이 따로 한다.

        `change_m` 은 차선 변경 전이에 쓸 거리 [m] 다. 없으면 SUSPECT 기본
        속도에서 나온 값을 쓴다 (`lane_change_length`).

        `route_between` 에 더해 두 가지를 담는다 —
            vias          경유점이 경로의 어디에 놓였는가 (가운데 점만)
            lane_changes  어디서 몇 칸을 어느 쪽으로 바꾸는가
        둘 다 **기록에 남아야 한다.** 사후에 "정말 그 점을 지났는가 · 정말 옆
        차선으로 갔는가" 를 확인할 길이 이것뿐이다.
        """
        marks = [[float(p[0]), float(p[1])] for p in (waypoints or [])]
        if len(marks) < 2:
            raise MGeoError('경로에는 점이 두 개 이상 필요하다')
        # **겹쳐 찍은 점은 여기서 막는다.** 길이 0 인 leg 은 "같은 링크를 앞으로"
        # 가 성립하지 않아 탐색으로 넘어가고, 순환로에서는 제자리로 돌아오는 길이
        # 실제로 있어 경로에 한 바퀴가 통째로 붙는다.
        for n in range(1, len(marks)):
            if _dist(marks[n - 1], marks[n]) < self.MIN_MARK_GAP_M:
                raise MGeoError('%s 이 앞 점과 겹친다 (%.1f m). 떨어뜨려 찍을 것'
                                % (_mark_name(n, len(marks)),
                                   _dist(marks[n - 1], marks[n])))
        if change_m is None:
            change_m = lane_change_length(LANE_CHANGE_FALLBACK_KMH)

        srcs = self._lane_candidates(marks[0], candidates, max_snap)
        if not srcs:
            raise MGeoError('출발점 %.0f m 안에 링크가 없다. 도로 위를 찍을 것'
                            % max_snap)

        points, labels, lane_changes, via_index = [], [], [], []
        for n in range(1, len(marks)):
            goal_xy = marks[n]
            what = _mark_name(n, len(marks))
            dsts = self._lane_candidates(goal_xy, candidates, max_snap)
            if not dsts:
                raise MGeoError('%s 의 %.0f m 안에 링크가 없다. 도로 위를 찍을 것'
                                % (what, max_snap))

            leg, changes, pin = self._pick_leg(srcs, dsts, goal_xy, what,
                                               change_m, point_spacing)

            # 이음매의 중복점을 뺀다. 꼬리표도 같이 빼야 이후 점이 밀리지 않는다.
            leg_points, leg_labels = leg['points'], leg['link_of_point']
            if points and _dist(points[-1], leg_points[0]) < 0.5:
                leg_points, leg_labels = leg_points[1:], leg_labels[1:]
            at = max(0, len(points) - 1) if points else 0
            points.extend(leg_points)
            labels.extend(leg_labels)
            for change in changes:
                change['at'] = at
                lane_changes.append(change)
            via_index.append(len(points) - 1)
            # 다음 leg 은 방금 도착한 차로의 **그 자리에서** 출발한다
            srcs = [(pin[0], pin[1], 0.0)]

        points, labels = _checked(points, labels)
        # 점 번호를 호길이로 바꿔 둔다. 아래에서 점열을 다시 깔면 번호는 뜻을
        # 잃지만 호길이는 그대로다 — 재샘플링은 같은 선을 따라 걷는다.
        raw_cum = cumulative_length(points)
        via_s = [raw_cum[i] for i in via_index[:-1]]
        for change in lane_changes:
            change['start_s'] += raw_cum[change.pop('at')]

        # **이어 붙인 뒤 한 번 더 깐다.** leg 은 저마다 0.5 m 간격으로 깔려
        # 있지만 이음매는 그렇지 않다 — 못 박은 출발점이 MGeo 링크 꼭짓점이라
        # 앞 leg 이 끝난 자리와 최대 1.2 m(KIAPI 점 간격의 절반) 어긋난다.
        # 한 번에 깔면 경로 전체가 `route_between` 과 같은 규약이 된다.
        if point_spacing:
            points, labels = resample_labeled(points, float(point_spacing), labels)

        route = self._as_route(points, labels,
                               snap_start=_dist(points[0], marks[0]),
                               snap_goal=_dist(points[-1], marks[-1]))
        cum = cumulative_length(points)
        route['vias'] = []
        for n, s in enumerate(via_s, start=1):
            i = _refine_index(points, cum, s, marks[n])
            route['vias'].append({
                'order': n,
                'clicked': marks[n],
                'position': list(points[i]),
                's': round(cum[i], 1),
                'snap_distance': round(_dist(points[i], marks[n]), 2),
                'link': labels[i],
            })
        # 좌표도 같이 담는다: 화면이 호길이로 구간을 되찾으려면 솎아 보낸
        # 점열로 다시 재야 하는데, 그 판단은 서버에 둔다 (`web/static/app.js`).
        for change in lane_changes:
            start_s = change['start_s']
            change['start_s'] = round(start_s, 1)
            change['position'] = _point_at_length(points, cum, start_s)
            change['position_end'] = _point_at_length(
                points, cum, start_s + change['length_m'])
        route['lane_changes'] = lane_changes
        return route

    def _build_route(self, src_link, src_i, dst_link, dst_i, same_forward,
                     in_lane=False):
        """고른 링크 한 쌍으로 실제 점열을 만든다.

        점마다 그 점이 나온 링크 id 를 `link_of_point` 에 같이 쌓는다. 세 구간
        (출발 링크 꼬리 · 중간 최단경로 · 도착 링크 머리)에서 이음매 중복점을
        뺄 때 꼬리표도 같이 빼야 한다.
        """
        if same_forward:
            points = [list(p) for p in src_link['points'][src_i:dst_i + 1]]
            points, labels = _checked(points, [src_link['idx']] * len(points))
            return {
                'points': points,
                'link_of_point': labels,
                'link_path': [src_link['idx']],
                'node_path': [],
                'start_point': list(src_link['points'][src_i]),
                'start_heading': heading_at(src_link['points'], src_i),
                'goal_point': list(dst_link['points'][dst_i]),
            }

        points = [list(p) for p in src_link['points'][src_i:]]
        labels = [src_link['idx']] * len(points)
        link_path = []
        node_path = []
        if src_link['to'] != dst_link['from']:
            mid = self.shortest_path(src_link['to'], dst_link['from'],
                                     in_lane=in_lane)
            link_path = list(mid['link_path'])
            node_path = list(mid['node_path'])
            chunk = mid['points']
            chunk_labels = mid['link_of_point']
            if points and chunk and _dist(points[-1], chunk[0]) < 0.5:
                chunk, chunk_labels = chunk[1:], chunk_labels[1:]
            points.extend(chunk)
            labels.extend(chunk_labels)

        tail = [list(p) for p in dst_link['points'][:dst_i + 1]]
        tail_labels = [dst_link['idx']] * len(tail)
        if points and tail and _dist(points[-1], tail[0]) < 0.5:
            tail, tail_labels = tail[1:], tail_labels[1:]
        points.extend(tail)
        labels.extend(tail_labels)

        return {
            'points': points,
            'link_of_point': _checked(points, labels)[1],
            'link_path': [src_link['idx']] + link_path + [dst_link['idx']],
            'node_path': node_path,
            'start_point': list(src_link['points'][src_i]),
            'start_heading': heading_at(src_link['points'], src_i),
            'goal_point': list(dst_link['points'][dst_i]),
        }


# ── CLI · 자체 점검 ─────────────────────────────────────────
# reference/morai_standard/README.md 에 적힌 실측값이다. 이 둘이 재현되면
# 그래프 적재와 Dijkstra 가 기존 구현과 같은 결과를 낸다는 뜻이다.
KNOWN_ROUTES = [
    # (설명, start, end, 링크 수, 길이 m, raw 점 수, 이음매 m)
    ('주력 (이상주행 수집)', 'A119AR140249', 'A119AR140241', 20, 3686.5, 1555, 4.8),
    ('신호등 검증', 'A119AR140083', 'A119AR140194', 10, 765.9, 325, 4.4),
]


def _selftest(mgeo_dir=None):
    graph = LinkGraph(DEFAULT_MAP, mgeo_dir)
    print('%s — 링크 %d · 노드 %d · 링크 점 합계 %d'
          % (graph.map_name, len(graph.links), len(graph.nodes),
             sum(len(l['points']) for l in graph.links.values())))
    print()
    ok = True
    for label, start, end, n_link, length, n_point, gap in KNOWN_ROUTES:
        route = graph.shortest_path(start, end, close_loop=True, point_spacing=0.5)
        got = (len(route['link_path']), route['length'], len(route['raw_points']),
               route['gap'])
        good = (got[0] == n_link
                and abs(got[1] - length) < 1.0
                and got[2] == n_point
                and abs(got[3] - gap) < 0.1)
        ok = ok and good
        print('[%s] %s' % ('통과' if good else '불일치', label))
        print('    링크 수    기대 %-8d 실측 %d' % (n_link, got[0]))
        print('    길이 m     기대 %-8.1f 실측 %.1f' % (length, got[1]))
        print('    raw 점 수  기대 %-8d 실측 %d' % (n_point, got[2]))
        print('    이음매 m   기대 %-8.1f 실측 %.1f' % (gap, got[3]))
        print('    재샘플 후  점 %d · 평균 간격 %.3f m'
              % (len(route['points']),
                 polyline_length(route['points']) / max(1, len(route['points']) - 1)))
    print()
    print('자체 점검 %s' % ('전부 통과' if ok else '실패 — 위 불일치 항목을 볼 것'))
    return 0 if ok else 1


def _pair(text):
    parts = [p for p in text.replace(',', ' ').split() if p]
    if len(parts) != 2:
        raise argparse.ArgumentTypeError('x,y 형식이어야 한다: %r' % text)
    return (float(parts[0]), float(parts[1]))


def main(argv=None):
    # 윈도우 콘솔 기본 코드페이지(cp949)에서 한글·기호가 깨진다. CLI 로 직접
    # 실행할 때만 손본다 — ROS 노드가 import 할 때 표준 출력을 건드리면 안 된다.
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')

    ap = argparse.ArgumentParser(description='MGeo 링크 그래프 · 경로 탐색')
    ap.add_argument('--map', default=DEFAULT_MAP)
    ap.add_argument('--mgeo-dir', default=None)
    ap.add_argument('--selftest', action='store_true',
                    help='README 의 실측 경로 두 개를 재현해 본다')
    ap.add_argument('--start-node')
    ap.add_argument('--end-node')
    ap.add_argument('--from', dest='src', type=_pair, help='출발 좌표 x,y')
    ap.add_argument('--to', dest='dst', type=_pair, help='도착 좌표 x,y')
    ap.add_argument('--close-loop', action='store_true')
    ap.add_argument('--spacing', type=float, default=0.5)
    args = ap.parse_args(argv)

    if args.selftest:
        return _selftest(args.mgeo_dir)

    graph = LinkGraph(args.map, args.mgeo_dir)

    # 좌표 두 개 — 관리 페이지가 클릭으로 쓰는 경로다
    if args.src and args.dst:
        route = graph.route_between(args.src, args.dst, point_spacing=args.spacing)
        print('출발 (%.2f, %.2f) -> 링크 %s · 스냅 %.2f m · heading %.1f 도'
              % (args.src[0], args.src[1], route['start']['link'],
                 route['start']['snap_distance'], route['start']['heading']))
        print('도착 (%.2f, %.2f) -> 링크 %s · 스냅 %.2f m'
              % (args.dst[0], args.dst[1], route['goal']['link'],
                 route['goal']['snap_distance']))
        print('링크 %d · 길이 %.1f m · 재샘플 점 %d'
              % (len(route['link_path']), route['length'], len(route['points'])))
        print('경로: ' + ' -> '.join(route['link_path']))
        return 0

    # 노드 두 개 — 문서에 적힌 실측 경로를 그대로 확인할 때 쓴다
    if not args.start_node or not args.end_node:
        ap.error('--from 과 --to 를 함께 주거나, --start-node 와 --end-node 를 함께 줄 것')

    route = graph.shortest_path(args.start_node, args.end_node,
                                close_loop=args.close_loop,
                                point_spacing=args.spacing)
    print('링크 %d · 길이 %.1f m · raw 점 %d · 재샘플 점 %d%s'
          % (len(route['link_path']), route['length'], len(route['raw_points']),
             len(route['points']),
             (' · 이음매 %.1f m' % route['gap']) if route['gap'] else ''))
    print('경로: ' + ' -> '.join(route['link_path']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
