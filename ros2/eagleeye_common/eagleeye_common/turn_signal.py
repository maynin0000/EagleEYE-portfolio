# -*- coding: utf-8 -*-
"""순찰 경로의 방향지시등 구간 — 경로 위 어디서 좌 · 우 지시등을 켤지. ROS 없이 돈다(S15P21A205-94).

경로를 만들 때 한 번 계산해 둔다(route.build_circuit → info['signal_spans']). 제어 노드는 매 틱
자기 위치(경로 위 거리)로 구간을 찾아 ControlCmd.turn_signal 에 싣는다.

  교차로 좌·우회전  MGeo 링크 related_signal 이 left · right(unprotected 포함)인 링크.
                    K-City 순찰 코스에 8곳 — 반경 11~27 m 이고 속성 방향과 실제 꺾임 방향이 모두 같다.
                    straight · 없음 은 켜지 않는다. 경로 꺾임만 보면 반경 39~160 m 굽은 도로에서도 켜진다.
  차선 변경        경로 모양으로 본다. 순환 경로는 후속 링크만 따라가서 MGeo 차선 변경 링크를 쓰지 않는다.
                    창 50 m 의 두 끝이 곧은 길이고, 두 끝 진행 방향 변화가 10° 미만, 창 안에서 평균 방향을
                    12° 넘게 벗어나지 않으면서, 두 끝을 잇는 선이 평균 방향에서 옆으로 3~8 m 벗어난 곳.
                    원호는 옆 벗어남이 0 이라 굽은 길에서 켜지지 않는다. K-City 순찰 코스에 2곳.
  켜는 시점        행위 지점 30 m 전(도로교통법 시행령) — 교차로는 그 링크가 시작하는 곳, 차선 변경은 옆으로
                    옮기는 창의 앞끝이 행위 지점이다. 링크나 창을 지나면 끈다.

두 끝만 보는 판정(방향 변화 10° 미만 · 옆 3~8 m)은 K-City 코스에서 창 길이에 따라 19~42곳을 잡았다 —
굽은 도로의 시작 · 끝과 교차로 두 번 꺾임이 섞인다. 곧은 끝 · 최대 벗어남 조건을 더해 2곳으로 줄었다.
"""

import collections
import math

# ControlCmd.turn_signal (eagleeye_msgs). 메시지를 import 하지 않아 eagleeye_msgs 없이 테스트가
# 돈다. 값이 메시지 상수와 같은지는 test_turn_signal 이 본다.
OFF = 0
LEFT = 1
RIGHT = 2
HAZARD = 3
NAMES = {OFF: '소등', LEFT: '좌', RIGHT: '우', HAZARD: '비상'}

# 행위 지점 몇 m 앞에서 켤지.
LEAD_M = 30.0

# MGeo related_signal → 방향. 여기 없는 값(straight · 없음)은 켜지 않는다.
JUNCTION_SIGNAL = {
    'left': LEFT, 'left_unprotected': LEFT,
    'right': RIGHT, 'right_unprotected': RIGHT,
}

# 차선 변경 판정(모듈 주석). 창 길이는 도심 속도에서 차선 하나를 옮기는 거리 — 30 m 창은 코스에서
# 한 곳도 못 잡았고, 80 m 창은 옆으로 나갔다 돌아오는 굽이를 좌 · 우 한 쌍으로 잡았다.
LANE_WINDOW_M = 50.0
LANE_SHIFT_MIN_M = 3.0
LANE_SHIFT_MAX_M = 8.0
LANE_END_HEADING_DEG = 10.0
LANE_MAX_DEVIATION_DEG = 12.0
HEADING_HALF_M = 2.0            # 진행 방향은 앞뒤 2 m 로 잰다
STRAIGHT_HALF_M = 5.0           # 곧은 끝 — 앞뒤 5 m 사이 방향 변화가
STRAIGHT_TOL_DEG = 3.0          # 이보다 작다

# 켠 구간을 붙들어 두는 여유(m). 위치는 가장 가까운 웨이포인트(0.5 m 간격)라 경계에서 한 칸씩 앞뒤로 흔들린다 —
# 여유가 없으면 구간 시작에서 켜짐 → 꺼짐 → 켜짐이 0.1 s 안에 났다(K-City 1바퀴 교차로 2곳, 2026-09-14).
HOLD_MARGIN_M = 2.0

# start · end — 경로 위 거리(m, 첫 웨이포인트가 0). 순환 경로면 start 가 음수일 수 있다.
SignalSpan = collections.namedtuple('SignalSpan', 'start end signal reason')


def _wrap(rad):
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def junction_spans(links, chain, lead_m=LEAD_M):
    """링크 체인 → 교차로 좌 · 우회전 구간. links 는 route.LinkMap(L · length 를 쓴다)."""
    spans = []
    s = 0.0
    for lid in chain:
        length = links.length(lid)
        signal = JUNCTION_SIGNAL.get(links.L[lid].get('related_signal'))
        if signal is not None:
            spans.append(SignalSpan(s - lead_m, s + length, signal,
                                    f'교차로 {NAMES[signal]}회전 {lid}'))
        s += length
    return spans


def lane_change_spans(points, spacing, closed, lead_m=LEAD_M):
    """등간격 웨이포인트 → 차선 변경 구간(모듈 주석의 판정)."""
    n = len(points)
    w = int(round(LANE_WINDOW_M / spacing))
    if n <= w or spacing <= 0.0:
        return []
    half = max(1, int(round(HEADING_HALF_M / spacing)))
    straight_half = max(1, int(round(STRAIGHT_HALF_M / spacing)))
    step = max(1, int(round(1.0 / spacing)))        # 창을 1 m 씩 민다

    def idx(k):
        return k % n if closed else min(max(k, 0), n - 1)

    headings = []
    for k in range(n):
        a, b = points[idx(k - half)], points[idx(k + half)]
        headings.append(math.atan2(b[1] - a[1], b[0] - a[0]))

    def heading(k):
        return headings[idx(k)]

    def straight(k):
        turn = _wrap(heading(k + straight_half) - heading(k - straight_half))
        return abs(math.degrees(turn)) < STRAIGHT_TOL_DEG

    groups = []                                     # [첫 창 시작, 마지막 창 시작, 옆 벗어남]
    for k in range(0, n if closed else n - w, step):
        e = k + w
        turn = _wrap(heading(e) - heading(k))
        if abs(math.degrees(turn)) >= LANE_END_HEADING_DEG or not (straight(k) and straight(e)):
            continue
        mean = heading(k) + turn / 2.0
        if any(abs(math.degrees(_wrap(heading(k + j) - mean))) > LANE_MAX_DEVIATION_DEG
               for j in range(0, w + 1, step)):
            continue
        p0, p1 = points[idx(k)], points[idx(e)]
        lateral = -(p1[0] - p0[0]) * math.sin(mean) + (p1[1] - p0[1]) * math.cos(mean)
        if not LANE_SHIFT_MIN_M <= abs(lateral) <= LANE_SHIFT_MAX_M:
            continue
        if groups and k - groups[-1][1] <= 2 * step and (lateral > 0) == (groups[-1][2] > 0):
            first, _, best = groups[-1]
            groups[-1] = [first, k, lateral if abs(lateral) > abs(best) else best]
        else:
            groups.append([k, k, lateral])

    spans = []
    for first, last, lateral in groups:
        signal = LEFT if lateral > 0 else RIGHT
        spans.append(SignalSpan(first * spacing - lead_m, (last + w) * spacing, signal,
                                f'차선 변경 {NAMES[signal]} {abs(lateral):.1f} m'))
    return spans


def plan_signal_spans(links, chain, points, spacing, closed, lead_m=LEAD_M):
    """순찰 경로 → 방향지시 구간. 교차로가 앞에 온다 — 겹치면 교차로 방향을 켠다(TurnSignalPlan.at)."""
    return junction_spans(links, chain, lead_m) + lane_change_spans(points, spacing, closed, lead_m)


class TurnSignalPlan:
    """경로 위 거리 → 방향지시 번호. 순환 경로면 한 바퀴 길이로 감아 본다."""

    def __init__(self, spans, length_m, closed):
        self.spans = list(spans)
        self.length = float(length_m)
        self.closed = bool(closed)

    def at(self, s, active=None):
        """(번호, 구간). 어느 구간에도 없으면 (OFF, None). 겹치면 앞에 있는 구간을 쓴다.

        active 는 지금 켜 둔 구간이다. 그 구간 앞뒤 HOLD_MARGIN_M 안이면 그대로 둔다 — 경계에서 위치가
        흔들려도 깜빡이지 않는다. 단 앞 순위 구간이 그 자리를 덮으면 그쪽으로 바꾼다.
        """
        top = next((span for span in self.spans if self._inside(s, span)), None)
        if active is not None and active not in self.spans:
            # 다른 계획(갈아끼우기 전 경로)의 구간이다 — 경로 위 거리가 달라 붙들 근거가 없다. 버리고 새로 고른다.
            # 넘기는 쪽이 비워야 맞지만(control_node._install_route), 여기서 던지면 제어 노드가 통째로 죽는다.
            active = None
        if (active is not None and self._inside(s, active, HOLD_MARGIN_M)
                and (top is None or self.spans.index(top) >= self.spans.index(active))):
            return active.signal, active
        return (top.signal, top) if top is not None else (OFF, None)

    def _inside(self, s, span, margin=0.0):
        lo, hi = span.start - margin, span.end + margin
        if lo <= s <= hi:
            return True
        if not self.closed or self.length <= 0.0:
            return False
        return lo <= s - self.length <= hi or lo <= s + self.length <= hi

    def counts(self):
        """(교차로 구간 수, 차선 변경 구간 수) — 경로를 만들 때 로그에 찍는다."""
        junction = sum(span.reason.startswith('교차로') for span in self.spans)
        return junction, len(self.spans) - junction
