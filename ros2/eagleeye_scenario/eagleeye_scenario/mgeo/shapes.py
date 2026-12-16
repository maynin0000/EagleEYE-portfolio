# -*- coding: utf-8 -*-
"""맵에서 **유형에 맞는 주행 구간을 찾는다.** 대량 수집의 위치 후보다.

사람이 지도를 두 번 눌러 경로를 만드는 대신, 여기서 찾은 좌표 두 개를 그대로
`route_between` 에 넣는다. **경로를 만드는 코드는 하나로 둔다** — 배치가 다른
방법으로 경로를 만들면 수동 실행과 자동 실행의 데이터 성격이 갈린다.

## 회전은 **교차로**다 — 링크 안의 커브가 아니다 (2026-09-17)

처음에는 회전을 "경로 접선의 누적 변화" 로 정의했다. 그러면 KIAPI 에서 후보가
3개 나오는데 **전부 본선의 완만한 커브**다 (`A219AR140011`·`140012`·`140014` —
400~900 m 짜리 단일 차선 링크 안쪽). 사용자 보고 2026-09-17: *"회전 방향을
골랐는데 매 run 이 좌·우로 휘어진 단일 차선을 따라 달린다."* 커브 주행과 교차로
회전은 다른 데이터다.

MGeo 는 교차로를 **진입 링크와 진출 링크를 잇는 짧은 연결로**로 그리고 그
연결로에 `link_type` 1 을 준다 (`graph.INTERSECTION_LINK_TYPE`). 그래서 회전을
**그 연결로를 밟는 것**으로 정의한다 — 링크 기하가 아니라 도로망 구조가 기준이다.

    후보 하나 = [직선 진입] -> [꺾이는 교차로 연결로] -> [진출]

    진입  스폰 지점이 곧아야 한다 (커브에서 텔레포트하면 경로를 놓친다). 연결로
          앞에서 접선이 `TURN_APPROACH_TOL_DEG` 안에 머무는 만큼만 잡는다.
          **SUSPECT 는 여기서 추적 간격만큼 앞에 선다** — 진입이 그보다 짧으면
          교차로 안에서 출발한다. 그래서 `approach_m` 을 후보에 실어 보낸다
          (`runtime/kinds.py` 가 간격을 그만큼으로 줄인다).
    회전  연결로 자체가 `TURN_MIN_DEG` 이상 꺾인다. 부호가 방향이다 (좌 양수).
    진출  회전을 마칠 만큼. 곧을 필요는 없지만 또 꺾이기 전까지다.

**직진으로 통과하는 교차로는 지나가도 된다** — 그 연결로는 꺾이지 않으므로 "회전
한 번" 을 깨지 않는다. 꺾이는 연결로가 둘 이상 든 경로는 버린다.

`stage` 라벨(`docs/RUN_ARTIFACT.md` 의 LEFT_TURN · RIGHT_TURN)과는 `heading_change`
하나를 같이 쓴다. 생성 기준과 라벨 기준이 갈리면 "좌회전 데이터" 라고 모은 것이
라벨에서 직진으로 찍히는 일이 조용히 생긴다.

## 후보는 "출발점" 이지 "주행 구간" 이 아니다

예전에는 후보 하나가 곧 한 run 의 주행 구간이었다. 지금은 `extend_route` 가
모자란 만큼 앞으로 이어 붙이므로, 후보가 정하는 것은 **어디서 출발하는가**다.
그래서 길이 하한은 짧고(60 m — 주행 거리로 고를 수 있는 최솟값), 링크 하나에서
출발점을 100 m 마다 여러 개 뽑는다 (`CANDIDATE_START_STEP_M`).

## 실측 후보 수 (R_KR_PG_KIAPI · 274링크)

| 유형 | 후보 | 기준 |
|---|---|---|
| 직선 | 191곳 | 60 m 이상, 방향 변화 8도 이내 |
| 회전 | **좌 9 · 우 6** | 꺾이는 교차로 연결로 35개 중 진입 직선이 30 m 이상 |
| 옆 차선 | 우 98곳 · 좌 99곳 | 가운데 80% 에서 횡간격 3 m 이상 |

회전 후보가 연결로 35개에서 15개로 줄어드는 것은 **진입 직선이 없는 교차로가 많기
때문이다** — 연결로 바로 앞이 또 커브거나 8~16 m 짜리 짧은 링크다. 회전은 주행
거리를 흔들지 않으므로 출발점을 밀지도 않는다 — 진입 직선의 길이가 곧 데이터의
성격이라 자르면 안 된다.

옆 차선은 **링크** 기준으로는 우 40 · 좌 41곳이고 (우측 인접 차선이 있는 링크
95개 중 60 m 를 넘는 것), 거기서 출발점을 밀어 98 · 99곳이 된다. 걸러지는 것도
있다 — `A219AR140026` 의 우측 인접 링크는 **16.6 m** 떨어져 있어 옆 차선이 아니다.
"""
from __future__ import annotations

from .graph import (MGeoError, cumulative_length, heading_at, lane_offsets,
                    project_on_path)

# 직선 판정 — 이 안에서 방향이 이만큼 이하로 변하면 직선이다
STRAIGHT_TOL_DEG = 8.0
STRAIGHT_MIN_M = 60.0
# **직선은 창으로 본다** — 양끝만 재면 되돌아오는 길이 다 직선이 된다.
#
# 연장(`extend_route`)이 생기기 전에는 후보가 곧 주행 구간이었고, 그 구간은
# 링크 하나 안에서만 키우므로 양끝 방향차 하나로 충분했다. 지금은 후보 밖으로
# 길을 이어 붙이는데, `heading_change` 는 **시작과 끝의 접선 차이**라 좌로 꺾은
# 만큼 우로 꺾으면 0도가 되고 한 바퀴 돌면 360도 ≡ 0도다.
#
# 실측 2026-09-18(KIAPI, 1000 m 요청 · S15P21A205-202) — `A219AR140043@0` 은
# 양끝 방향차 **0.0도**로 통과했지만 누적 굴곡이 363.9도, 시작-끝 직선에서
# **61.4 m** 벗어났다. 주행로를 한 바퀴 돌아 제자리 방향으로 돌아온 경로다
# (`A219AR140061@0` 도 같은 모양 — 이탈 111.7 m). 400 m 요청이면 191회 중 5회,
# 1000 m 면 7회가 "직선 주행" 이라고 적힌 채 커브를 달렸다.
#
# 그래서 **어느 100 m 창을 봐도 방향차가 `STRAIGHT_TOL_DEG` 이내**를 쓴다
# (`straight_ok`). 누적 굴곡의 합을 쓰지 않는 까닭은 그것이 **길수록 가혹**하기
# 때문이다 — 곧은 길도 좌표 잡음이 쌓여 걸리고(133 m 후보가 이미 15.5도), 눅이면
# 다시 새다. 실측(1000 m 달성 곳 수 · 최대 이탈): 누적 30도 이하 16곳·33.0 m,
# 누적 15도 이하 13곳·8.6 m, **창 8도 이하 15곳·6.2 m**. 창 잣대는 한 곳을
# 내주고 이탈을 111.7 m 에서 6.2 m 로 막는다.
#
# 창 크기는 카탈로그의 길이 하한(60 m)보다 넉넉히 두되 완만한 커브를 놓치지
# 않을 만큼이다. 100 m 창에서 8도면 곡률 반경 700 m 언저리다.
STRAIGHT_WINDOW_M = 100.0

# 회전 판정 — 교차로 연결로가 이만큼 꺾이면 회전이다. 그 아래는 직진 통과다.
TURN_MIN_DEG = 25.0

# 진입 직선. 회전만 뚝 잘라 놓으면 차가 이미 돌고 있는 상태에서 스폰돼 물리가
# 초기화된 직후 경로를 놓친다 (README 「경로를 커브에 놓으면 실패한다」).
TURN_APPROACH_M = 80.0
TURN_APPROACH_MIN_M = 30.0
# 80 m 에서 12도면 곡률반경 380 m 다. 스폰과 경로 추종에 문제가 없다.
TURN_APPROACH_TOL_DEG = 12.0

# 진출 — 회전을 마치고 조금 더 달린다. 곧을 필요는 없지만 또 꺾이면 안 된다.
#   KIAPI 에는 연결로 뒤 8 m 에서 다음 교차로가 시작하는 곳이 있다 (사각 루프).
#   그런 곳도 후보로 남긴다 — 버리면 우회전 후보가 6개에서 2개로 준다.
TURN_EXIT_M = 60.0
TURN_EXIT_MIN_M = 6.0
TURN_EXIT_TOL_DEG = 30.0

# 도착점을 체인 끝에 딱 붙이지 않는다. 노드에서 스냅이 다음 링크로 넘어가
# 경로가 그쪽으로 새는 일이 있다 (실측 — `A219AR140236` 이 다음 교차로까지 갔다).
TURN_GOAL_MARGIN_M = 3.0

# 경로에 **큰** 회전이 둘 들었는지 보는 창. 교차로 표시와 무관한 본선 커브도
# 여기서 걸러진다 (`_turn_regions`).
TURN_WINDOW_M = 60.0
TURN_REGION_MIN_DEG = 45.0

# 링크를 거슬러(이어) 올라가는 횟수 한계. 짧은 링크가 이어진 구간에서 멈추지
# 않고 맵을 한 바퀴 도는 것을 막는다.
CHAIN_GUARD = 10

# ── 후보를 몇 개나 만드는가 ────────────────────────────────
#
# 예전에는 **후보가 곧 주행 구간**이었다. 그래서 길이 하한이 곧 "이만큼은
# 달린다" 는 약속이었고 (차선 120 m · 직선 150 m), 링크 하나에서 후보도
# 하나만 뽑았다.
#
# 이제는 `extend_route` 가 모자란 만큼 앞으로 이어 붙인다. 그러면 저 두 제약이
# **쓸 수 있는 장소를 까닭 없이 줄이는 일**만 한다 — 실측 2026-09-18(KIAPI,
# 1칸 우측): 우측 인접 차선이 있는 링크 95개 중 120 m 를 넘는 것은 40개뿐이라
# 후보가 31곳이었고, 1000 m 를 채울 수 있는 곳은 그중 12곳이었다.
#
# 그래서 둘 다 푼다 —
#
#   바닥      주행 거리로 고를 수 있는 가장 짧은 값(`factors.drive_m` 의 lo,
#             60 m)과 같게 둔다. 연장이 실패해도 run 이 그만큼은 달린다.
#   출발점    링크 안에서 `CANDIDATE_START_STEP_M` 마다 민다. 같은 도로라도
#             시작이 100 m 다르면 카메라에 담기는 초반 장면이 다르다.
#
# 실측(KIAPI · 1칸 우측) — 후보 31곳 -> **98곳**, 400 m 달성 25 -> 57곳,
# 1000 m 달성 12 -> 35곳. 직선은 44 -> 191곳, 1000 m 달성 6 -> 17곳.
#
# **경로가 서로 겹친다.** 이어지는 링크를 늘리면 같은 길로 수렴하고, 출발점만
# 다른 후보는 뒷부분을 공유한다 — 1000 m 요청이면 도로 한 칸을 여러 번 밟는다.
# 사용자 판단 2026-09-18: **run 마다 경로 일부가 겹쳐도 상관없다** (요소가
# 흔들려 장면이 다르다). 장소로 데이터를 나눠야 할 때를 위해 어떤 링크를
# 밟았는지는 `intent` 에 남는다.
CANDIDATE_START_STEP_M = 100.0

# 옆 차선 판정 — 가운데 구간에서 이만큼은 떨어져 있어야 한 칸 옆이다
LANE_MIN_GAP_M = 3.0
# 차선 폭에서 이만큼 넘게 벗어나면 옆 차선이 아니라 다른 도로다
LANE_WIDTH_TOL_M = 1.5
LANE_MIN_LENGTH_M = 60.0
# **늘린 구간에는 이 값을 쓴다** — 후보를 고를 때(`LANE_MIN_GAP_M`)보다 눅다.
#
# 3.0 m 는 링크 하나(120~200 m)를 재려고 잡은 값이다. 400~1000 m 로 늘린 경로에
# 같은 수를 쓰면 **한 지점이 좁아진 것만으로 경로 전체가 버려진다** —
# `lane_separation` 이 돌려주는 것은 가운데 80% 의 **최솟값**이라 긴 경로일수록
# 가혹해진다. 실측 2026-09-18(KIAPI, 400 m 요청): A219AR140129 · 140105 · 140111 은
# 연장 구간 어딘가에서 간격이 2.66~2.79 m 로 내려가 못 채웠고, 이 값을 2.6 m 로
# 두면 달성이 22/31 에서 25/31 로 는다.
#
# 2.7 m 는 같은 차선(0 m)도 두 칸 옆(7 m)도 아니고 분명히 한 칸 옆이다.
# **부호와 중앙값 검사는 그대로 둔다** — 엉뚱한 차선을 타는 것을 막는 것은 그
# 둘이고, 이 값이 정하는 것은 "좁아진 구간을 만났다고 버리지는 않는다" 뿐이다.
LANE_EXTEND_MIN_GAP_M = 2.6


def heading_change(points, i, j, baseline=5.0):
    """i 에서 j 까지의 **부호 있는** 접선 방향 변화 [도]. 좌회전이 양수다.

    `stage` 라벨과 회전 후보 탐색이 같이 쓴다. 두 곳이 다른 식을 쓰면 "좌회전"
    의 뜻이 갈린다.
    """
    a = heading_at(points, i, baseline)
    b = heading_at(points, j, baseline)
    return (b - a + 540.0) % 360.0 - 180.0


def _window_bends(points, window_m=STRAIGHT_WINDOW_M, step_m=25.0):
    """경로 위를 미는 창마다 그 안의 |방향차| — 판정과 기록이 같이 쓴다.

    창을 `step_m` 마다 **겹쳐 가며** 민다. 겹치지 않게 밀면 창 경계에 걸친 굽이를
    놓친다 (`_turn_regions` 에서 같은 일을 겪었다 — 겹치지 않는 60 m 창으로는
    회전 45개 중 8개만 찾았다).

    경로가 창보다 짧으면 양끝을 한 번 잰다. 그 길이에서는 창을 밀 곳이 없다.
    """
    if len(points) < 3:
        return
    cum = cumulative_length(points)
    if cum[-1] <= window_m:
        yield abs(heading_change(points, 0, len(points) - 1))
        return
    s = 0.0
    step = max(1.0, float(step_m))
    while s + window_m <= cum[-1]:
        yield abs(heading_change(points, _index_at(cum, s),
                                 _index_at(cum, s + window_m)))
        s += step


def straight_ok(points, tol_deg=STRAIGHT_TOL_DEG, window_m=STRAIGHT_WINDOW_M,
                step_m=25.0):
    """경로가 처음부터 끝까지 직선인가 — **어느 창을 봐도** 방향차가 tol 이내다.

    카탈로그(`straight_candidates`)와 연장(`runtime/kinds.py` 의 StraightDrive)
    이 같이 쓴다. 두 곳이 다른 식을 쓰면 "직선 구간에서 뽑았다" 와 "직선으로
    이어 붙였다" 의 뜻이 갈린다.
    """
    return all(bend <= tol_deg
               for bend in _window_bends(points, window_m, step_m))


def straight_bend_deg(points, window_m=STRAIGHT_WINDOW_M, step_m=25.0):
    """`straight_ok` 가 보는 창 중 가장 크게 꺾인 값 [도]. 기록에 남긴다.

    판정값이 아니라 **실제로 얼마나 꺾인 길을 달렸는가**다. 의도 기록에 이것이
    없으면 직선이 또 새더라도 meta.json 만 보고는 가릴 수 없다 — 양끝 방향차는
    한 바퀴 돈 run 에서도 0.0도였다.
    """
    return max(_window_bends(points, window_m, step_m), default=0.0)


def _point_at(points, cum, s):
    """호길이 s 에 있는 점. 범위를 넘으면 끝점."""
    s = max(0.0, min(cum[-1], float(s)))
    lo, hi = 0, len(cum) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if cum[mid] < s:
            lo = mid + 1
        else:
            hi = mid
    return list(points[lo])


def _start_offsets(points, floor, step):
    """경로 앞에서 `step` 마다 민 출발점들 — (점 번호, 좌표, 호길이, 남은 길이).

    **남은 길이가 `floor` 아래로 내려가면 멈춘다.** 그러지 않으면 링크 끝에
    20 m 짜리 후보가 생기고, 연장이 막힌 run 이 20 m 만 달린다.
    """
    cum = cumulative_length(points)
    out, s = [], 0.0
    step = max(1.0, float(step))
    while cum[-1] - s >= floor:
        i = _index_before(cum, s)
        out.append((i, list(points[i]), cum[i], cum[-1] - cum[i]))
        s += step
    # 바닥에 못 미치는 짧은 구간이라도 후보 하나는 남긴다 — 부르는 쪽이 이미
    # 길이를 걸렀으므로 여기서 통째로 버리면 그쪽 판단과 어긋난다.
    return out or [(0, list(points[0]), 0.0, cum[-1])]


def _index_before(cum, s):
    """호길이 s 를 **넘지 않는** 마지막 점 번호.

    `_index_at` 은 s 이상인 첫 점으로 올려 스냅한다. 출발점을 밀 때 그것을
    쓰면 남은 길이가 요청보다 짧아져 바닥이 샌다 — 실측: 60 m 바닥에 59.0 m
    짜리 후보가 나왔다 (`A219AR140164`, 점 간격이 3.9 m 인 구간).
    """
    lo, hi = 0, len(cum) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if cum[mid] <= s:
            lo = mid
        else:
            hi = mid - 1
    return lo


def _straight_segments(points, min_length, tol_deg):
    """점열 안에서 **곧게 이어지는** 구간들 — (시작 점번호, 끝 점번호).

    `straight_candidates`(직선 주행)와 `lane_pair_candidates(straight_only=True)`
    (직선 도로에서의 차선 주행)가 같이 쓴다. 두 곳이 다르게 자르면 한쪽 데이터가
    "직선" 이라고 적힌 채 다른 잣대의 길을 달린다.
    """
    cum = cumulative_length(points)
    n = len(points)
    i = 0
    while i < n - 1:
        # **허용오차를 넘긴 점은 구간에 넣지 않는다.** 넣으면 기록된
        # 방향변화가 허용오차를 넘어(실측 -11.1도) "직선" 이 아니게 된다.
        j = i + 1
        while j + 1 < n and abs(heading_change(points, i, j + 1)) <= tol_deg:
            j += 1
        # 구간을 키울 때는 시작점에서 재므로 되돌아오는 굽이가 상쇄될 수
        # 있다. 연장과 **같은 잣대**로 한 번 더 본다 (`straight_ok`).
        # 실측 2026-09-18(KIAPI) — 걸러지는 후보는 없다. 링크 하나 안에서만
        # 키우니 원래 곧다. 그래도 두는 것은 잣대를 한 개로 두기 위해서다.
        if (cum[j] - cum[i] >= min_length
                and abs(heading_change(points, i, j)) <= tol_deg
                and straight_ok(points[i:j + 1], tol_deg)):
            yield i, j
            i = j
        else:
            i = max(i + 1, j)


def straight_candidates(graph, min_length=STRAIGHT_MIN_M, tol_deg=STRAIGHT_TOL_DEG,
                        start_step=CANDIDATE_START_STEP_M):
    """직선 주행 후보. 링크 하나 안에서 방향이 거의 안 바뀌는 구간이다.

    링크를 넘어가며 이어 붙이지 않는다 — 넘어가게 만들면 노드에서 꺾이는 것까지
    직선으로 셀 위험이 생긴다. 요청한 주행 거리가 구간보다 길면 이어 붙이는 것은
    `extend_route` 가 하고, 그쪽은 늘린 구간까지 직선인지 다시 본다.

    구간 하나에서 출발점을 `start_step` 마다 여러 개 뽑는다 (머리말 참고).
    """
    out = []
    for link in graph.links.values():
        pts = link['points']
        if len(pts) < 3 or link['length'] < min_length:
            continue
        cum = cumulative_length(pts)
        for i, j in _straight_segments(pts, min_length, tol_deg):
            # 구간 하나에서 출발점을 여러 개 뽑는다. 도착점은 구간 끝
            # 그대로다 — 모자란 만큼은 `extend_route` 가 잇는다.
            seg = pts[i:j + 1]
            for k, start, offset, rest in _start_offsets(seg, min_length,
                                                         start_step):
                out.append({
                    'id': '%s@%d' % (link['idx'], round(cum[i] + offset)),
                    'link': link['idx'],
                    'start_s': round(cum[i] + offset, 1),
                    'length': round(rest, 1),
                    'start': start,
                    'goal': list(pts[j]),
                    # 민 만큼 다시 잰다. 구간 값을 그대로 쓰면 앞쪽 굽이가
                    # 빠진 후보에도 그 값이 적힌다.
                    'turn_deg': round(heading_change(pts, i + k, j), 1),
                })
    out.sort(key=lambda c: -c['length'])
    return out


def _turn_regions(points, cum, window_m, min_turn_deg, step_m=10.0):
    """회전이 일어나는 호길이 구간 목록 — (s_a, s_b, 부호 있는 회전량).

    **창을 겹쳐 가며 민다.** 겹치지 않게 밀면 창 경계에 걸친 회전을 놓친다
    (실측 — 겹치지 않는 60 m 창으로는 8개만 찾았고, 겹치게 밀면 45개다).
    이어지는 창들은 하나의 회전으로 합친다. 합치지 않으면 한 커브가 후보
    여러 개로 쪼개져 배치가 같은 곳을 반복해서 뽑는다.
    """
    n = len(points)
    if n < 4 or cum[-1] < window_m:
        return []
    hits = []
    s = 0.0
    while s + window_m <= cum[-1] + 1e-6:
        i = _index_at(cum, s)
        j = _index_at(cum, s + window_m)
        turn = heading_change(points, i, j)
        if abs(turn) >= min_turn_deg:
            hits.append((cum[i], cum[j], turn))
        s += step_m

    out = []
    for a, b, turn in hits:
        if out and a <= out[-1][1] and (turn > 0) == (out[-1][2] > 0):
            prev = out[-1]
            out[-1] = (prev[0], max(prev[1], b), prev[2] + 0.0)
        else:
            out.append((a, b, turn))
    # 합친 구간의 실제 회전량으로 다시 잰다. 창 하나의 값을 그대로 쓰면
    # 90도 커브가 45도로 적힌다.
    fixed = []
    for a, b, _turn in out:
        i, j = _index_at(cum, a), _index_at(cum, b)
        fixed.append((a, b, heading_change(points, i, j)))
    return fixed


def _index_at(cum, s):
    s = max(0.0, min(cum[-1], float(s)))
    lo, hi = 0, len(cum) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if cum[mid] < s:
            lo = mid + 1
        else:
            hi = mid
    return lo


def _delta(a, b):
    """방향 a 에서 b 까지의 부호 있는 차이 [-180, 180]."""
    return (b - a + 540.0) % 360.0 - 180.0


def link_turn_deg(link):
    """링크 하나가 처음부터 끝까지 꺾이는 각 [도]. 좌가 양수."""
    pts = link['points']
    return heading_change(pts, 0, len(pts) - 1)


def turning_intersection(graph, link_idx, min_turn_deg=TURN_MIN_DEG):
    """**꺾이는** 교차로 연결로인가. 직진 통과 연결로는 아니다.

    교차로 표시는 MGeo 의 `link_type` 이 들고 있다 (`graph.INTERSECTION_LINK_TYPE`).
    꺾이는지는 기하로 다시 본다 — 같은 타입 55개 중 20개는 직진 통과다.
    """
    link = graph.links.get(link_idx)
    if link is None or not link.get('intersection'):
        return False
    return abs(link_turn_deg(link)) >= min_turn_deg


def _successors(graph, link, forward, min_turn_deg, allow_turn=False):
    """이어 붙일 수 있는 앞(뒤) 링크들 — **곧은 것부터**. 없으면 빈 목록.

    `allow_turn` 이 거짓이면 **꺾이는 교차로는 밟지 않는다** — 그 너머는 또 다른
    회전이고, 회전 후보의 진입·진출에 섞이면 "회전 한 번" 이 아니게 된다.
    직진 통과 연결로는 그때도 지나간다.
    """
    if forward:
        pool = graph.out_links.get(link['to'], [])
        here = heading_at(link['points'], len(link['points']) - 1)

        def head(other):
            return heading_at(other['points'], 0)
    else:
        pool = graph.in_links.get(link['from'], [])
        here = heading_at(link['points'], 0)

        def head(other):
            return heading_at(other['points'], len(other['points']) - 1)

    cands = [graph.links[i] for i in pool
             if i != link['idx'] and not graph.links[i].get('opp_traffic')
             and (allow_turn
                  or not turning_intersection(graph, i, min_turn_deg))]
    return sorted(cands, key=lambda other: abs(_delta(here, head(other))))


def _next_link(graph, link, forward, min_turn_deg):
    """가장 곧게 이어지는 앞(뒤) 링크. 없으면 None.

    갈림길을 하나만 보고 되돌아오지 않는다. **회전 후보의 진입·진출은 그래야
    한다** — 거기서 찾는 것은 "가장 멀리 가는 길" 이 아니라 "스폰해도 되는 곧은
    진입" 이고, 갈림길을 뒤져 먼 길을 찾아 봐야 그 성격만 흐려진다. 주행 거리를
    채우는 쪽은 `_corridor_ahead` 가 따로 본다.
    """
    cands = _successors(graph, link, forward, min_turn_deg)
    return cands[0] if cands else None


def _chain(graph, link, want_m, min_turn_deg, forward):
    """연결로 앞(뒤)으로 `want_m` 만큼 이어 붙인 점열. 진행 방향 순서다."""
    pts = []
    cur = link
    got = 0.0
    for _ in range(CHAIN_GUARD):
        if got >= want_m:
            break
        nxt = _next_link(graph, cur, forward, min_turn_deg)
        if nxt is None:
            break
        if forward:
            pts = pts + [list(p) for p in nxt['points'][1:]]
        else:
            pts = [list(p) for p in nxt['points'][:-1]] + pts
        got += nxt['length']
        cur = nxt
    return pts


def _straight_tail(points, want_m, tol_deg):
    """끝에서 거슬러 **곧은 만큼만** — (시작 좌표, 길이). 점이 없으면 (None, 0).

    끝 접선과 `tol_deg` 안에 있는 점까지만 남긴다. 진입 구간은 스폰 지점이라
    곧아야 한다.
    """
    if len(points) < 2:
        return None, 0.0
    cum = cumulative_length(points)
    end = heading_at(points, len(points) - 1)
    i = len(points) - 1
    while i > 0:
        if cum[-1] - cum[i - 1] > want_m:
            break
        if abs(_delta(heading_at(points, i - 1), end)) > tol_deg:
            break
        i -= 1
    return list(points[i]), cum[-1] - cum[i]


def _straight_head(points, want_m, tol_deg):
    """시작에서 나아가며 접선이 시작 접선과 `tol_deg` 안에 머무는 길이 [m]."""
    if len(points) < 2:
        return 0.0
    cum = cumulative_length(points)
    start = heading_at(points, 0)
    i = 0
    while i + 1 < len(points):
        if cum[i + 1] > want_m:
            break
        if abs(_delta(heading_at(points, i + 1), start)) > tol_deg:
            break
        i += 1
    return cum[i]


def turn_candidates(graph, min_turn_deg=TURN_MIN_DEG, approach_m=TURN_APPROACH_M,
                    exit_m=TURN_EXIT_M, min_approach_m=TURN_APPROACH_MIN_M,
                    min_exit_m=TURN_EXIT_MIN_M):
    """**교차로**에서 좌·우회전하는 후보. 링크 안의 커브는 회전이 아니다.

    꺾이는 교차로 연결로마다 [직선 진입 -> 연결로 -> 진출] 좌표를 잡고,
    **경로를 실제로 만들어 경로 위에서 검증한다** (`_check_turn_route`).
    링크 기하만 보고 좌표를 내놓으면 진입이 다른 교차로를 거쳐 잡히거나
    (실측 — 진입 60 m 가 44도 도는 후보가 나왔다) 스냅이 옆 차로를 골라 회전이
    두 번 든 경로가 섞인다.

    주행 루프의 "경로 끝" 판정이 그대로 시나리오 종료가 되므로 종료 조건을 새로
    만들지 않는다 (`runtime/runner.py`).
    """
    out = []
    for link in graph.links.values():
        if not turning_intersection(graph, link['idx'], min_turn_deg):
            continue
        turn = link_turn_deg(link)

        back = _chain(graph, link, approach_m, min_turn_deg, forward=False)
        start, lead = _straight_tail(back, approach_m, TURN_APPROACH_TOL_DEG)
        if start is None or lead < min_approach_m:
            continue        # 진입이 이미 돌고 있다. 스폰하면 경로를 놓친다
        fwd = _chain(graph, link, exit_m, min_turn_deg, forward=True)
        if len(fwd) < 2:
            continue
        fcum = cumulative_length(fwd)
        run_out = min(_straight_head(fwd, exit_m, TURN_EXIT_TOL_DEG),
                      max(1.0, fcum[-1] - TURN_GOAL_MARGIN_M))
        goal = _point_at(fwd, fcum, max(1.0, run_out))

        try:
            route = graph.route_between(start, goal)
        except MGeoError:
            continue
        checked = _check_turn_route(graph, route, link['idx'], turn,
                                    min_turn_deg, min_approach_m, min_exit_m)
        if checked is None:
            continue
        out.append({
            # 꺾이는 교차로 연결로. "어느 교차로인가" 가 이 값이다.
            'link': link['idx'],
            'side': 'LEFT' if turn > 0 else 'RIGHT',
            'turn_deg': round(checked['turn_deg'], 1),
            'length': round(route['length'], 1),
            'turn_s': [round(checked['s_a'], 1), round(checked['s_b'], 1)],
            # 진입 직선 길이. **추적 간격을 이 안으로 줄여야** SUSPECT 가
            # 교차로 앞에서 출발한다 (`runtime/kinds.py`).
            'approach_m': round(checked['s_a'], 1),
            'exit_m': round(route['length'] - checked['s_b'], 1),
            'start': list(start),
            'goal': list(goal),
            # 지나는 링크 — 교차로를 실제로 밟는다는 근거다
            'link_path': list(route['link_path']),
        })
    out.sort(key=lambda c: (-abs(c['turn_deg']), c['link']))
    return out


def _check_turn_route(graph, route, link_idx, want_turn, min_turn_deg,
                      min_approach_m, min_exit_m):
    """경로가 "직선 진입 -> 그 교차로에서 한 번 회전 -> 진출" 인지. 아니면 None.

    `link_of_point` 로 연결로가 경로의 어디인지 찾는다. 기하로 찾으면 같은 각도의
    본선 커브와 구분되지 않는다 — 그것이 애초의 결함이었다.
    """
    pts = route['points']
    labels = route['link_of_point']
    if link_idx not in labels:
        # 스냅이 옆 차로를 골라 그 교차로를 안 지난다
        return None
    turning = [i for i in route['link_path']
               if turning_intersection(graph, i, min_turn_deg)]
    if turning != [link_idx]:
        # 꺾이는 교차로가 둘 이상이면 "한 번 돌고 끝" 이 아니다
        return None

    cum = cumulative_length(pts)
    i_a = labels.index(link_idx)
    i_b = len(labels) - 1 - labels[::-1].index(link_idx)
    turn = heading_change(pts, i_a, i_b)
    if abs(turn) < min_turn_deg or (turn > 0) != (want_turn > 0):
        return None
    if cum[i_a] < min_approach_m or cum[-1] - cum[i_b] < min_exit_m:
        return None
    # 진입 구간이 직선인가. 스폰 지점이 커브면 텔레포트 직후 물리가 초기화된
    # 상태에서 이미 돌고 있다.
    if abs(heading_change(pts, 0, i_a)) > TURN_APPROACH_TOL_DEG:
        return None
    # 경로에 큰 회전이 둘 들면 안 된다. 교차로 표시와 무관한 본선 커브가
    # 진출 구간에 들어오는 것도 여기서 걸린다.
    regions = _turn_regions(pts, cum, TURN_WINDOW_M, TURN_REGION_MIN_DEG)
    if len(regions) > 1:
        return None
    if regions and (regions[0][2] > 0) != (want_turn > 0):
        return None
    return {'turn_deg': turn, 's_a': cum[i_a], 's_b': cum[i_b]}


def lane_separation(base_points, other_points, step=10, trim=0.1):
    """두 경로의 횡간격 **크기** — (중앙값, 최소, 최대) [m]. 부호는 버린다.

    "한 칸 옆인가" 를 재는 값이다. **"어느 쪽인가" 는 이 값으로 알 수 없으므로**
    `graph.lane_offset_median` 을 따로 본다 — 크기만 보고 넘겼다가 20세트 중 3회가
    반대쪽 차선을 달렸다 (`lane_pair_candidates` 참고).

    양 끝 `trim` 비율은 뺀다. 인접 링크는 노드에서 만나 양 끝 간격이 0 으로
    수렴한다 (`graph.lane_offsets` 머리말).
    """
    vals = [abs(v) for v in lane_offsets(base_points, other_points, step, trim)]
    if not vals:
        return (0.0, 0.0, 0.0)
    vals.sort()
    return (vals[len(vals) // 2], vals[0], vals[-1])


def lane_pair_candidates(graph, side, min_length=LANE_MIN_LENGTH_M,
                         min_gap=LANE_MIN_GAP_M, width_tol=LANE_WIDTH_TOL_M,
                         start_step=CANDIDATE_START_STEP_M,
                         straight_only=False, tol_deg=STRAIGHT_TOL_DEG):
    """옆 차선 주행 후보. 기준 경로와 인접 경로가 **둘 다 성립하는** 구간이다.

    후보를 만들 때 `parallel_route` 를 실제로 돌려 본다. 링크 사상만 확인하고
    넘기면 주행 직전에 실패해 배치가 그 run 을 버린다 — 100회 중 30회가 그렇게
    날아가면 "규모 100" 이 뜻을 잃는다.

    `side` 는 SUSPECT 가 달릴 쪽이다 ('left' 또는 'right').

    **부호를 확인한다.** MGeo 의 좌/우 플래그가 기하와 어긋난 구간이 있어
    (`graph.lane_neighbour` 머리말) 크기만 보면 반대쪽 차선이 후보로 들어온다.
    실측 2026-09-17 — 우측 후보 31개 중 3개가 그랬고, 20세트 배치에서 3회
    반대쪽으로 주행했다.

    `straight_only` 면 **링크 안의 곧은 부분 구간에서만** 후보를 만든다
    (`_straight_segments` — 직선 주행 유형과 같은 잣대). 링크가 통째로 곧은
    것만 남기지 않는 까닭은 앞이 곧고 끝이 굽은 링크에서 곧은 앞부분까지
    버리게 되기 때문이다. 늘린 구간까지 곧은지는 `runtime/kinds.py` 의 연장
    판정이 본다.
    """
    out = []
    for link in graph.links.values():
        if graph.lane_neighbour(link['idx'], side) is None:
            continue
        if link['length'] < min_length or len(link['points']) < 4:
            continue
        pts = link['points']
        try:
            base = graph.route_between(pts[1], pts[-2])
        except MGeoError:
            continue
        # **링크가 아니라 후보 길이로 거른다.** 후보는 양 끝 점을 뺀
        # 구간이라 링크보다 짧고, 링크만 보고 통과시키면 바닥에 못 미치는
        # 후보가 새어 나온다 (실측 — `A219AR140114` 는 링크 61 m 에 후보 56 m).
        if base['length'] < min_length:
            continue
        pair = lane_pair_ok(graph, base, side, link,
                            min_gap=min_gap, width_tol=width_tol)
        if pair is None:
            continue
        med, lo, hi = pair['gap']
        # **옆 차선 검사는 링크마다 한 번만 한다.** 출발점마다 다시 하면
        # `parallel_route` 를 후보 수만큼 부르는데, 같은 링크의 같은 차선 쌍을
        # 재는 일이라 값이 달라지지 않는다.
        pts_base = base['points']
        cum = cumulative_length(pts_base)
        # 곧기를 따지지 않으면 구간은 후보 전체 하나뿐이고, 그때 도착점은
        # 예전 그대로 경로의 도착점이다.
        spans = (list(_straight_segments(pts_base, min_length, tol_deg))
                 if straight_only else [(0, len(pts_base) - 1)])
        for a, b in spans:
            seg = pts_base[a:b + 1]
            goal = (list(pts_base[b]) if straight_only
                    else list(base['goal']['position']))
            for _, start, offset, rest in _start_offsets(seg, min_length,
                                                         start_step):
                out.append({
                    'id': '%s@%d' % (link['idx'], round(cum[a] + offset)),
                    'link': link['idx'],
                    'start_s': round(cum[a] + offset, 1),
                    'lane_link': pair['route']['link_path'][0],
                    'side': side,
                    'length': round(rest, 1),
                    'start': start,
                    'goal': goal,
                    'gap_median': round(med, 2),
                    'gap_min': round(lo, 2),
                    'gap_max': round(hi, 2),
                    # 부호 있는 값 — 좌측 양수. 후보가 정말 그쪽인지의 근거다.
                    'offset_median': round(pair['offset'], 2),
                    # 실제로 얼마나 굽은 길인가. 곧기를 따져 뽑았으면 그 근거고,
                    # 아니면 이 후보가 굽었다는 사실이 화면과 기록에 남는다.
                    'bend_max_deg': round(straight_bend_deg(seg), 1),
                })
    out.sort(key=lambda c: -c['length'])
    return out


def lane_pair_ok(graph, base, side, link, min_gap=LANE_MIN_GAP_M,
                 width_tol=LANE_WIDTH_TOL_M):
    """기준 경로 옆에 한 칸 옆 차선이 **끝까지** 있는가. 없으면 None.

    후보를 고를 때와 그 후보를 늘릴 때가 **같은 잣대**를 써야 한다. 다르면
    카탈로그가 통과시킨 구간이 연장에서 막히거나, 더 나쁘게는 카탈로그가 거른
    구간을 연장이 통과시켜 SUSPECT 가 차선이 아닌 곳을 탄다. 그래서 이 검사를
    한 곳에 둔다 — `lane_pair_candidates` 와 `runtime/kinds.py` 의 연장 판정이
    이 함수 하나를 부른다.

    `link` 는 차선 폭을 재는 기준 링크다 — 경로가 여러 링크를 지나도
    "처음 탄 차선의 폭" 을 기준으로 본다.

    돌려주는 dict — route(인접 경로) · gap(중앙·최소·최대) · offset(부호 있는 값)
    """
    try:
        other = graph.parallel_route(base, side)
    except MGeoError:
        return None
    if not other.get('link_path'):
        return None
    # **횡편차는 한 번만 잰다.** `lane_separation` 과 `lane_offset_median` 은 둘 다
    # 같은 인자로 `lane_offsets` 를 부르므로 그대로 쓰면 같은 계산을 두 번 한다 —
    # 그 안의 `project_on_path` 가 경로 점 수에 비례하고, 연장 판정은 1000 m
    # (점 2000개) 경로를 후퇴할 때마다 부른다. 실측 2026-09-18: 확인 한 번이
    # 12초였고 그중 16초어치(누적)가 여기였다.
    offs = lane_offsets(base['points'], other['points'])
    if not offs:
        return None
    sizes = sorted(abs(v) for v in offs)
    med, lo, hi = sizes[len(sizes) // 2], sizes[0], sizes[-1]
    signed = sorted(offs)[len(offs) // 2]
    if lo < min_gap or abs(med - _lane_width(link)) > width_tol:
        return None
    # 부호가 요청한 쪽과 같아야 한다. 여기까지 왔으면 parallel_route 가 이미
    # 확인했지만, 후보 목록이 "어느 쪽" 을 담는 계약이므로 한 번 더 본다.
    if (signed > 0) != (side == 'left'):
        return None
    return {'route': other, 'gap': (med, lo, hi), 'offset': signed}


def lane_chain(graph, base, sides, link, min_gap=LANE_MIN_GAP_M,
               width_tol=LANE_WIDTH_TOL_M):
    """기준 경로에서 옆으로 `sides` 만큼 차례로 옮긴 결과들. 한 칸이라도 없으면 None.

    `lane_pair_ok` 를 이어 부른다 — "한 칸 옆인가" 를 재는 잣대를 한 곳에 둔다.
    두 칸 옆(`('left', 'left')`)도, 옆 차선에서 되돌아오는 이동
    (`('right', 'left')` — 기준 차선으로 끼어드는 경우)도 이것으로 표현된다.

    차선 폭 기준은 **옮길 때마다 그 차선 링크**로 바꾼다. 처음 링크의 폭으로
    두 칸 옆까지 재면 폭이 다른 도로에서 멀쩡한 이웃이 걸러진다.
    """
    out = []
    current, ref = base, link
    for side in sides:
        pair = lane_pair_ok(graph, current, side, ref,
                            min_gap=min_gap, width_tol=width_tol)
        if pair is None:
            return None
        current = pair['route']
        ref = graph.links.get(current['link_path'][0]) or ref
        out.append(pair)
    return out


def lane_change_candidates(graph, chains, min_length=LANE_MIN_LENGTH_M,
                           tol_deg=STRAIGHT_TOL_DEG,
                           start_step=CANDIDATE_START_STEP_M):
    """차선 변경 후보 — **곧은 구간**이면서 `chains` 의 차선 이동이 다 되는 곳.

    `chains` 는 설정이 뽑을 수 있는 차선 이동 목록들이다
    (예: `[('right',), ('right', 'left')]`). **전부 되는 곳만 남긴다** — 한쪽만
    되는 구간에서 반대쪽이 뽑히면 그 run 이 통째로 날아간다. 규모 100을 걸어
    두고 절반이 그렇게 날아가면 뜻이 없다 (`lane_pair_candidates` 와 같은 까닭).

    길이 하한은 **부르는 쪽이 정한다.** 차선 변경은 주행 거리를 흔들지 않고
    `추적 간격 + 진입 직선 + 전이 + 이탈` 로 길이가 정해지므로, 그 합만큼
    곧은 길이 있으면 된다 (`runtime/kinds.py:LaneChange`).
    """
    chains = [tuple(sides) for sides in chains]
    out = []
    for link in graph.links.values():
        if link['length'] < min_length or len(link['points']) < 4:
            continue
        pts = link['points']
        try:
            base = graph.route_between(pts[1], pts[-2])
        except MGeoError:
            continue
        if base['length'] < min_length:
            continue
        # **차선 확인은 링크마다 한 번만 한다.** 출발점을 밀어도 같은 링크의
        # 같은 차선 쌍을 재는 일이라 답이 달라지지 않는다
        # (`lane_pair_candidates` 의 같은 판단).
        #
        # **하나라도 안 되면 거기서 멈춘다.** 여섯 조합을 다 열어 두면 링크마다
        # `parallel_route` 를 아홉 번까지 부르는데, 떨어질 링크는 대개 첫 조합에서
        # 떨어진다 (실측 2026-09-19 · KATRI — 다 돌려 보면 106초, 멈추면 43초다.
        # 후보는 12곳으로 같다).
        found = []
        for sides in chains:
            info = lane_chain(graph, base, sides, link)
            if info is None:
                break
            found.append(info)
        if len(found) != len(chains):
            continue

        cum = cumulative_length(base['points'])
        goal = list(base['goal']['position'])
        for i, start, offset, rest in _start_offsets(base['points'], min_length,
                                                     start_step):
            # **달릴 만큼만 곧으면 된다.** 남은 구간 전체를 보면 링크 끝의
            # 커브 때문에 멀쩡한 출발점이 버려진다 — run 은 `min_length` 에서
            # 끝나고 그 뒤는 밟지 않는다.
            seg = base['points'][i:_index_at(cum, cum[i] + min_length) + 1]
            if not straight_ok(seg, tol_deg):
                continue
            out.append({
                'id': '%s@%d' % (link['idx'], round(offset)),
                'link': link['idx'],
                'start_s': round(offset, 1),
                'length': round(rest, 1),
                'start': start,
                'goal': goal,
                # 첫 이동의 실측 간격. 화면이 후보를 볼 때 쓴다
                'gap_median': round(found[0][0]['gap'][0], 2),
                # 실제로 달릴 구간이 얼마나 굽었는가
                'bend_max_deg': round(straight_bend_deg(seg), 1),
            })
    out.sort(key=lambda c: -c['length'])
    return out


def _lane_width(link):
    widths = [w for w in (link.get('width_start'), link.get('width_end')) if w and w > 0]
    return min(widths) if widths else 3.5


def trim_route(points, want_m):
    """경로 앞에서 `want_m` 만큼만 남긴 좌표 두 개. 주행 거리를 흔들 때 쓴다.

    경로를 다시 탐색하는 대신 도착점만 당긴다. 같은 후보에서 200 m 와 350 m
    주행을 뽑을 수 있어야 100회가 같은 그림이 되지 않는다.
    """
    if len(points) < 2:
        raise MGeoError('경로에 점이 부족하다')
    cum = cumulative_length(points)
    if want_m is None or want_m >= cum[-1]:
        return list(points[0]), list(points[-1])
    return list(points[0]), _point_at(points, cum, max(20.0, float(want_m)))


# ── 주행 거리를 채우는 연장 ────────────────────────
#
# `trim_route` 는 **줄이기만** 한다. 후보가 요청한 주행 거리보다 짧으면 그대로
# 후보 길이만 달렸다 — 관리 페이지에서 1000 m 를 고정해도 132 m 만 달리는
# 일이 그것이다 (실측 2026-09-18 — KIAPI 옆 차선 후보 31개의 최장이 900 m).
#
# 후보가 짧은 것은 `lane_pair_candidates` 가 **링크 하나 안에서** 후보를 만들기
# 때문이지 길이 없어서가 아니다. 사람이 지도를 두 번 눌러 만든 경로는 링크
# 네 개를 이어 1179 m 가 나온다. 그래서 목적지를 앞으로 밀어 같은 길을 만든다 —
# **경로 자체는 여전히 `route_between` 이 만든다** (`runtime/kinds.py` 머리말의
# "경로는 한 곳에서만 만든다").
#
# 늘리다 보면 유형의 정체성이 깨지는 지점이 온다 — 옆 차선이 끝나거나 길이
# 휜다. 그것을 `accept` 가 판정하고, 거절당하면 `EXTEND_STEP_M` 만큼 물러선다.
# 실측(KIAPI, 1000 m 요청) — 후퇴 1~17회(평균 3.2회), 옆 차선 후보 31개 중 16개가
# 1000 m 를 채우고 최장 1884 m 까지 나왔다.
EXTEND_STEP_M = 50.0
# 이보다 적게 버는 연장은 하지 않는다. **후보보다 짧아지는 것을 막는 바닥이기도
# 하다** — 물러서다 보면 후보 끝보다 앞으로 가는데, 그러면 늘리려다 줄인다
# (실측 — A219AR140244 는 211 m 후보가 200 m 로, A219AR140012 는 496 m 가 492 m 로).
EXTEND_MIN_GAIN_M = 20.0

# ── 이어 붙일 길을 어떻게 찾는가 ──────────────────
#
# 예전에는 `_chain` 이 이었다 — 갈림길마다 **가장 곧은 링크 하나만** 골라
# 앞으로 걷고, 막혀도 되돌아오지 않는다. 회전 후보의 진입 직선을 잡으려고 만든
# 함수라 그것이 맞다. 주행 거리를 채우는 데 그대로 쓰면 **길이 있는데도 막힌다.**
#
# 실측 2026-09-19(R_KR_PR_Sangam_NoBuildings · 차선 주행 후보 235곳 · 400 m 요청)
# — `A219AS318870` 은 4칸을 걸어 `A219AS318882` 에 들어가는데 그 앞 노드의 유일한
# 진출로가 92도 우회전 전용 연결로다. 배제되니 corridor 가 158 m 에서 끝나고
# run 은 240 m 만 달렸다. 직진 길이 없어서가 아니라 **직진 차량이 타야 할 옆
# 차로를 놓치고 회전 전용 차로로 걸어 들어갔기 때문**이다 — Sangam 은 차로 단위로
# 회전 전용 차선이 갈린다. 사람이 지도를 두 번 눌러 만든 1860 m 경로가 이어지는
# 것은 그쪽이 `route_between`(제대로 된 그래프 탐색)을 쓰기 때문이다.
#
# 링크 수 한계(`CHAIN_GUARD`)는 범인이 아니다 — 200 으로 풀어도 못 채우는 80곳 중
# **0곳**이 나아졌다. 순전히 "갈림길을 하나만 본다" 는 것이 원인이다.
#
# 그래서 주행 거리를 채우는 길은 **갈림길을 되짚는 탐색**으로 찾는다. 곧은
# 가지부터 깊이 들어가고, 막히면 다음 가지로 돌아온다. 요청한 만큼을 처음
# 확보한 가지에서 멈춘다 — 가장 먼 길을 찾는 것이 목적이 아니다.
#
# 실측(같은 조건 · 400 m 를 **이어 붙일 수 있는** 후보 수) —
#     greedy · 회전 금지 (예전)     155곳
#     갈림길 탐색 (회전 금지)       200곳
#     갈림길 탐색 + 회전 허용       227곳
#
# 그 길로 **실제로 400 m 를 달리는** 후보 수는 `accept` 까지 거친 값이라 따로다
# (`extend_route` 가 길 여럿을 견주는 까닭도 거기 있다) —
#                       Sangam                  KIAPI
#     차선 SAME     160 -> 226 / 235곳      65 -> 69 / 98곳
#     차선 1칸 우측  81 ->  82 / 235곳      57 -> 57 / 98곳
#     직선          307 -> 319 / 724곳      67 -> 67 / 191곳
# KIAPI 가 그대로인 것은 링크가 길고 갈림길이 성글어 예전 방식으로도 대개
# 이어졌기 때문이다 — 이 결함은 Sangam 처럼 잘게 쪼개진 맵에서 드러난다.
CORRIDOR_GUARD = 80       # 이어 붙이는 링크 수 한계. Sangam 은 링크 중앙값이 40 m 다
CORRIDOR_VISITS = 4000    # 갈림길을 되짚는 횟수 한계. 큰 맵에서 탐색이 눌러앉는 것을 막는다

# 연장이 막힌 이유. 의도 기록과 관리 페이지가 같은 문자열을 쓴다.
SHORT_NO_ROAD = 'no_road'         # 이어 붙일 길이 없다
SHORT_KIND_BREAKS = 'kind_breaks'  # 길은 있는데 유형 조건이 끝난다
SHORT_NO_ROUTE = 'no_route'       # 그 목적지까지 경로가 안 나온다
# 이만큼까지는 채운 것으로 본다. 탐색이 50 m 눈금이라 딱 맞출 수는 없고,
# 1000 m 요청에 995 m 를 "미달" 로 적으면 경고가 쉬지 않고 울려 진짜 미달을 가린다.
SHORT_TOL_M = 20.0


def _corridor_ahead(graph, link, want_m, allow_turn=False,
                    guard=CORRIDOR_GUARD, budget=CORRIDOR_VISITS):
    """`link` 앞으로 이어 붙인 점열과 그 길이 — 막히면 갈림길로 되돌아온다.

    `want_m` 을 처음 확보한 가지에서 멈춘다. 못 채우면 **가장 멀리 간 가지**를
    돌려준다 — 짧게라도 이어 붙이는 것이 아무것도 못 잇는 것보다 낫다.

    갈림길마다 곧은 것부터 본다. 그래서 `_chain` 이 되던 자리에서는 같은 길이
    나오고, `_chain` 이 막히던 자리에서만 다른 길이 나온다.
    """
    best, best_m = (), 0.0
    # 링크마다 "여기까지 이만큼 와 봤다" 를 적어 둔다. 고리를 막고, 같은 링크에
    # 더 짧게 도착한 가지를 다시 파고들지 않게 한다.
    seen = {link['idx']: 0.0}
    stack = [(link, (), 0.0, 0)]
    steps = 0
    while stack:
        cur, path, got, depth = stack.pop()
        if got > best_m:
            best, best_m = path, got
        if got >= want_m:
            break
        if depth >= guard or steps >= budget:
            continue
        steps += 1
        # LIFO 라 **거꾸로 쌓아야** 곧은 것부터 꺼내진다
        for other in reversed(_successors(graph, cur, True, TURN_MIN_DEG,
                                          allow_turn)):
            gain = got + other['length']
            if seen.get(other['idx'], -1.0) >= gain:
                continue
            seen[other['idx']] = gain
            stack.append((other, path + (other,), gain, depth + 1))

    pts = []
    for other in best:
        # 이음매의 첫 점은 앞 링크의 끝점과 같다. 넣으면 길이 0 인 마디가 생긴다.
        pts += [list(p) for p in other['points'][1:]]
    return pts, best_m


# NPC 코리도가 이어 붙일 링크 수 한계. 짧은 링크가 이어진 구간에서도 충분하고
# (Sangam 링크 중앙값 40 m → 2 km), 고리에 빠져도 여기서 끊긴다.
TRAFFIC_GUARD = 60
# 코리도 끝에 도착점을 딱 붙이지 않는다 — 노드에서 스냅이 다음 링크로 넘어간다
# (`TURN_GOAL_MARGIN_M` 과 같은 이유).
TRAFFIC_GOAL_MARGIN_M = 5.0


def step_back(graph, link_idx, start_s, want_m, guard=TRAFFIC_GUARD):
    """`link_idx` 의 `start_s` 에서 **뒤로** `want_m` 간 자리. `_walk` 참고.

    PATROL 뒤에 따라오는 트래픽을 놓을 때 쓴다. 경로는 PATROL 자리에서
    시작하므로 그 뒤는 **경로 밖**이고, 길을 거슬러 올라가야 좌표가 나온다.
    """
    return _walk(graph, link_idx, start_s, want_m, False, guard)


def step_ahead(graph, link_idx, start_s, want_m, guard=TRAFFIC_GUARD):
    """`link_idx` 의 `start_s` 에서 **앞으로** `want_m` 간 자리. `_walk` 참고.

    SUSPECT 앞에 가는 트래픽을 놓을 때 쓴다. **경로 끝을 넘어가도 된다** —
    경로 끝은 SUSPECT 가 서는 곳이지 도로가 끝나는 곳이 아니고, 앞차는 원래
    그보다 앞에 있다. 경로 안으로 가두면 짧은 run 에서 앞차 자리가 통째로
    사라진다 (실측 2026-09-19 · KIAPI 70 m run 에서 앞 자리 4개가 전부 빠졌다).
    """
    return _walk(graph, link_idx, start_s, want_m, True, guard)


def _walk(graph, link_idx, start_s, want_m, forward, guard=TRAFFIC_GUARD):
    """링크를 따라 `want_m` 간 자리 — dict.

        link · s     그 자리의 링크와 링크 위 호길이
        point        좌표 [x, y]
        heading      그 자리의 진행 방향 [deg]
        distance     실제로 간 거리 [m]. 길이 끊기면 요청보다 짧다

    갈림길에서는 가장 곧게 이어지는 쪽만 본다 (`corridor_links` 와 같은 논지).
    """
    link = graph.links.get(link_idx)
    if link is None:
        raise MGeoError('모르는 링크다: %r' % (link_idx,))
    want = max(0.0, float(want_m))
    cur = link
    s = max(0.0, min(float(start_s), cur['length']))
    gone = 0.0
    seen = {cur['idx']}
    for _ in range(guard):
        # 이 링크 안에서 갈 수 있는 거리. 앞이면 남은 길이, 뒤면 지나온 길이다.
        room = (cur['length'] - s) if forward else s
        if room >= want - gone:
            s += (want - gone) if forward else -(want - gone)
            gone = want
            break
        gone += room
        nxt = next((o for o in _successors(graph, cur, forward, TURN_MIN_DEG,
                                           allow_turn=True)
                    if o['idx'] not in seen), None)
        if nxt is None:
            s = cur['length'] if forward else 0.0
            break
        cur = nxt
        seen.add(cur['idx'])
        s = 0.0 if forward else cur['length']
    cum = cumulative_length(cur['points'])
    s = max(0.0, min(s, cum[-1]))
    point = _point_at(cur['points'], cum, s)
    return {'link': cur['idx'], 's': s,
            'point': [float(point[0]), float(point[1])],
            'heading': heading_at(cur['points'], _index_at(cum, s)),
            'distance': round(gone, 1)}


def corridor_links(graph, link_idx, want_m, start_s=0.0, guard=TRAFFIC_GUARD):
    """`link_idx` 의 `start_s` 지점부터 앞으로 `want_m` 를 덮는 길 — dict.

        links     밟을 링크 id 목록. `SetVehicleRoute` 로 그대로 나간다
        goal      도착 좌표 [x, y]. 경로 지정이 안 먹을 때의 목적지다
        length    실제로 확보한 길이 [m]. want_m 에 못 미칠 수 있다

    **`_corridor_ahead` 와 다른 것은 돌려주는 것이다.** 저쪽은 점열을 주고
    `extend_route` 가 거기서 경로를 다시 뽑는다(`route_between` 226 ms). 주변
    트래픽은 run 하나에 최대 12대라 그 값을 12번 치를 수 없고, 애초에 필요한
    것이 **링크 목록**이다 — NPC 는 `SetVehicleRoute` 로 몬다 (`sim/world.py`).

    갈림길에서는 **가장 곧은 쪽**만 본다. 되짚지 않는다 — 주변 트래픽은 "어디로
    가느냐" 가 데이터의 성격이 아니라 "run 이 끝날 때까지 달리느냐" 만 중요하다.
    교차로를 도는 것도 막지 않는다 (`allow_turn=True`).
    """
    link = graph.links.get(link_idx)
    if link is None:
        raise MGeoError('모르는 링크다: %r' % (link_idx,))
    want = max(0.0, float(want_m))
    # 이 링크에서 앞으로 남은 길이. 출발점이 링크 중간이면 그만큼 적다.
    head = max(0.0, link['length'] - max(0.0, float(start_s)))

    # **막히면 갈림길로 되돌아온다.** 가장 곧은 쪽만 따라가다 끊기면 거기서
    # 멈추는데, 그러면 요청의 절반도 못 채우는 코리도가 나오고 그 NPC 는 run
    # 도중에 도착해 사라진다 (실측 2026-09-19 · KIAPI 30 run — NPC 212대 중
    # 29대가 경로보다 짧았고 3대는 사실상 0 m 였다). `_corridor_ahead` 와 같은
    # 되짚기를 쓰되, 점열이 아니라 **링크 목록**을 들고 다닌다.
    best, best_m = (), 0.0
    reach = {link['idx']: 0.0}      # 링크마다 "여기까지 이만큼 와 봤다"
    stack = [((), 0.0, link, 0)]
    steps = 0
    while stack:
        path, got, cur, depth = stack.pop()
        if got > best_m:
            best, best_m = path, got
        if got >= want - head or depth >= guard or steps >= CORRIDOR_VISITS:
            if got >= want - head:
                break
            continue
        steps += 1
        # LIFO 라 **거꾸로 쌓아야** 곧은 것부터 꺼내진다
        for other in reversed(_successors(graph, cur, True, TURN_MIN_DEG,
                                          allow_turn=True)):
            gain = got + other['length']
            if reach.get(other['idx'], -1.0) >= gain:
                continue
            reach[other['idx']] = gain
            stack.append((path + (other['idx'],), gain, other, depth + 1))

    links = [link['idx']] + list(best)
    got = head + best_m

    # 도착점은 **마지막 링크 위**다. 남는 만큼 끝에서 물러선다 — 코리도가 요청
    # 보다 길면 그 초과분을 잘라야 "want_m 를 달리고 선다" 가 된다.
    tail = graph.links[links[-1]]
    cum = cumulative_length(tail['points'])
    over = got - want if got > want else 0.0
    s = max(0.0, min(cum[-1] - TRAFFIC_GOAL_MARGIN_M, cum[-1] - over))
    goal = _point_at(tail['points'], cum, s)
    return {'links': links, 'goal': [float(goal[0]), float(goal[1])],
            'length': round(min(got, want) if over else got, 1)}


def extend_route(graph, link, base, want_m, accept=None, allow_turn=False):
    """후보 경로 `base` 를 앞으로 이어 `want_m` 까지 늘린다 — (경로, 못 채운 이유).

    다 채웠으면 이유는 None 이다. 한 번도 못 늘렸으면 `base` 를 그대로
    돌려준다 — **짧게라도 달리는 것이 아무것도 안 하는 것보다 낫다.**

    `accept(route)` 는 유형이 준다. 참을 돌려주면 그 경로로 확정한다.

    `allow_turn` 은 **교차로를 돌아서라도 거리를 채울 것인가**다. 직선 주행은
    거짓이다 (`accept` 가 어차피 다시 거르지만, 곧은 길을 놔두고 도는 가지를
    파고들 까닭이 없다). 차선 주행은 참이다 — "한 칸 옆 차선에서 앞서 달린다"
    는 꺾이는 길에서도 그대로 성립하고, 성립하지 않는 곳은 `accept` 가 막는다.

    **길을 하나 골라 걸지 않는다.** 더 멀리 가는 길이 더 나은 run 을 주지
    않는다 — `accept` 가 끊으면 거기서 물러서는데, 갈림길이 갈린 지점이 앞쪽이면
    **덜 가는 길로 갔을 때보다 짧아진다.** 실측 2026-09-19(Sangam · 1칸 우측 ·
    400 m): 더 긴 길로 갈아타기만 했더니 34곳이 짧아졌다 (`A219AS318019` 는
    corridor 가 85 m 에서 444 m 로 늘었는데 run 은 196 m 에서 150 m 로 줄었다).
    달성도 81곳에서 77곳으로 떨어졌다.

    그래서 `_corridor_options` 가 내놓는 길을 차례로 다 맞춰 보고 가장 긴 run 을
    쓴다. **오늘 쓰던 길이 맨 앞이라** 어느 자리도 오늘보다 나빠지지 않는다.
    """
    if want_m is None or base['length'] >= want_m - EXTEND_MIN_GAIN_M:
        return base, None

    best, reason = None, SHORT_NO_ROAD
    tried = []
    for tail in _corridor_options(graph, link, want_m, allow_turn):
        if any(tail == prev for prev in tried):
            continue            # 같은 길을 두 번 맞춰 볼 까닭이 없다
        tried.append(tail)
        route, why = _fit_on_corridor(graph, link, tail, base, want_m, accept)
        if why is None:
            return route, None          # 요청을 채웠다. 더 볼 것이 없다
        if best is None or route['length'] > best['length']:
            best, reason = route, why
    return (base if best is None else best), reason


def _corridor_options(graph, link, want_m, allow_turn):
    """이어 붙일 길 후보들 — **덜 가는 길부터, 오늘 쓰던 길이 맨 앞이다.**

    순서가 곧 약속이다. 맨 앞이 `_chain` 의 결과이므로, 뒤엣것이 다 거절당해도
    결과는 오늘과 같다. 뒤로 갈수록 멀리 가지만 유형 조건이 끊길 위험도 크다 —
    갈림길을 되짚은 길, 그 다음이 교차로를 도는 길이다.
    """
    yield _chain(graph, link, want_m, TURN_MIN_DEG, True)
    straight, reach = _corridor_ahead(graph, link, want_m, False)
    yield straight
    if allow_turn:
        turned, turned_m = _corridor_ahead(graph, link, want_m, True)
        if turned_m > reach:
            yield turned


def _fit_on_corridor(graph, link, tail, base, want_m, accept):
    """이어 붙인 길 하나에서 `want_m` 에 가장 가까운 경로를 찾는다.

    끝에서부터 `EXTEND_STEP_M` 만큼씩 물러서며 `accept` 가 받는 곳을 찾는다.
    """
    corridor = [list(p) for p in link['points']] + tail
    if len(corridor) < 2:
        return base, SHORT_NO_ROAD
    cum = cumulative_length(corridor)
    start_xy = base['start']['position']
    s0 = project_on_path(corridor, start_xy, cum)['s']

    # 끝에 딱 붙이지 않는다 — 노드에서 스냅이 다음 링크로 넘어간다
    # (`TURN_GOAL_MARGIN_M` 과 같은 이유).
    wanted_s = s0 + float(want_m)
    top = min(wanted_s, cum[-1] - TURN_GOAL_MARGIN_M)
    floor = s0 + base['length'] + EXTEND_MIN_GAIN_M
    if top < floor:
        return base, SHORT_NO_ROAD

    # 못 채우면 왜 못 채웠는지를 말해야 한다. 출발점은 "길이 거기서 끝난다" 이고,
    # accept 가 한 번이라도 거절하면 그쪽이 진짜 이유다.
    reason = SHORT_NO_ROAD if top < wanted_s else SHORT_NO_ROUTE
    s = top
    while s >= floor:
        goal = _point_at(corridor, cum, s)
        try:
            route = graph.route_between(start_xy, goal)
        except MGeoError:
            s -= EXTEND_STEP_M
            continue
        # route_between 은 스냅 거리 합이 가장 작은 조합을 고르므로 목적지를
        # 앞으로 밀었는데도 더 짧은 경로가 나올 수 있다. 그런 것은 버린다.
        if route['length'] < base['length'] + EXTEND_MIN_GAIN_M:
            s -= EXTEND_STEP_M
            continue
        if accept is not None and not accept(route):
            reason = SHORT_KIND_BREAKS
            s -= EXTEND_STEP_M
            continue
        short = route['length'] < float(want_m) - SHORT_TOL_M
        return route, (reason if short else None)
    return base, reason


def summarize(graph):
    """카탈로그 규모를 한 줄로. 관리 페이지와 테스트가 같이 쓴다."""
    return {
        'straight': len(straight_candidates(graph)),
        'turn_left': sum(1 for c in turn_candidates(graph) if c['side'] == 'LEFT'),
        'turn_right': sum(1 for c in turn_candidates(graph) if c['side'] == 'RIGHT'),
        'lane_right': len(lane_pair_candidates(graph, 'right')),
        'lane_left': len(lane_pair_candidates(graph, 'left')),
    }


def _main(argv=None):
    """카탈로그를 눈으로 확인한다. 시뮬레이터도 ROS 도 필요 없다."""
    import argparse
    import sys

    from .graph import DEFAULT_MAP, LinkGraph

    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')

    ap = argparse.ArgumentParser(description='대량 수집 위치 후보 카탈로그')
    ap.add_argument('--map', default=DEFAULT_MAP)
    ap.add_argument('--mgeo-dir', default=None)
    ap.add_argument('--show', type=int, default=8)
    args = ap.parse_args(argv)

    graph = LinkGraph(args.map, args.mgeo_dir)
    print('%s — 링크 %d' % (graph.map_name, len(graph.links)))

    st = straight_candidates(graph)
    print('\n직선 %d개 (총 %.0f m)' % (len(st), sum(c['length'] for c in st)))
    for c in st[:args.show]:
        print('  %-15s %5.0f m  방향변화 %+.1f도' % (c['link'], c['length'], c['turn_deg']))

    tn = turn_candidates(graph)
    left = [c for c in tn if c['side'] == 'LEFT']
    right = [c for c in tn if c['side'] == 'RIGHT']
    print('\n회전 %d개 (좌 %d · 우 %d)' % (len(tn), len(left), len(right)))
    for c in tn[:args.show]:
        print('  %-15s %-5s %+7.1f도  경로 %5.0f m (진입 %.0f · 진출 %.0f)'
              % (c['link'], c['side'], c['turn_deg'], c['length'],
                 c['approach_m'], c['exit_m']))

    for side in ('right', 'left'):
        lp = lane_pair_candidates(graph, side)
        print('\n옆 차선 (%s) %d개' % (side, len(lp)))
        for c in lp[:args.show]:
            print('  %-15s -> %-15s %5.0f m  횡간격 중앙 %.2f (최소 %.2f)'
                  % (c['link'], c['lane_link'], c['length'],
                     c['gap_median'], c['gap_min']))
    return 0


if __name__ == '__main__':
    raise SystemExit(_main())
