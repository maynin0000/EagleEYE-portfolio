# -*- coding: utf-8 -*-
"""MGeo 링크 그래프에서 순회 코스를 만든다.

차가 서 있는 링크에서 출발해 자기 자신으로 돌아오는 순환을 찾는다.
현재 링크에서 시작하므로 위치·방향이 자동으로 맞는다.

**순찰 경로를 정하는 곳은 plan_route 하나다.** 제어 노드 · 판단 노드 · 주행 기록기가
모두 그 함수로 경로를 만든다. 경로 규칙을 바꿀 때(웨이포인트 CSV 등)는 거기만 고친다.
"""
import collections
import io
import json
import math
import os

from .crosswalk import crosswalks
from .lane_spans import lane_spans
from .traffic_light import car_lights_by_link, stop_lines
from .turn_signal import plan_signal_spans

# MGeo 맵 데이터는 리포의 morai/MGeoData(7개 맵 · git 추적)에 있다. 경로는 파라미터로 받고,
# 기본값은 이 파일에서 위로 올라가며 찾는다 — ros2/data/MgeoData(로컬 · .gitignore)가 있으면
# 그쪽이 먼저 잡힌다.
_HERE = os.path.dirname(os.path.abspath(__file__))

# 고정 상대경로를 쓰지 않는다. 이 파일은 소스트리(<ws>/eagleeye_common/eagleeye_common)와
# 설치트리(<ws>/install/.../site-packages/eagleeye_common)에서 import 되는데 위로 몇 단계
# 올라가야 하는지가 서로 다르다. 한쪽에 맞추면 다른 쪽에서 없는 디렉터리를 가리키고,
# 그때 LinkMap 이 FileNotFoundError 를 내면 control_node 는 "경로 생성 실패" 한 줄만
# 남기고 가만히 서 있게 된다. 그래서 조상 디렉터리를 훑어 실제로 있는 것을 쓴다.
_MGEO_CANDIDATES = (("data", "MgeoData"), ("morai", "MGeoData"))


def _default_mgeo_dir():
    d = _HERE
    while True:
        for rel in _MGEO_CANDIDATES:
            cand = os.path.join(d, *rel)
            if os.path.isdir(cand):
                return cand
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    # 못 찾아도 여기서 죽이지 않는다. 이 경로로 열어 보다 실패하면 어느 경로를
    # 봤는지가 예외 메시지에 남아 EAGLEEYE_MGEO_DIR 로 고칠 수 있다.
    return os.path.normpath(os.path.join(_HERE, "..", "..", "..", "data", "MgeoData"))


# 환경변수가 비어 있는 채로 설정된 경우(EAGLEEYE_MGEO_DIR="")도 기본값으로
# 물러서야 한다. os.environ.get(key, default) 는 그 경우 '' 를 돌려준다.
MGEO = os.environ.get("EAGLEEYE_MGEO_DIR") or _default_mgeo_dir()

# 웨이포인트 간격(m). 파라미터로 열지 않고 상수로 둔다.
#
# driver.DEFAULTS 의 local_path_size(50) · window_size(25) 는 **개수**로 세는
# 값인데, MORAI 원본이 0.5 m/점 경로(K-City path.csv)로 검증한 것이다. 간격을
# 바꾸면 같은 숫자가 다른 물리 거리를 뜻하게 된다.
#     0.5 m → lookahead 25.0 m · 곡률창 25.0 m  (검증값)
#     1.0 m → lookahead 50.0 m · 곡률창 50.0 m  (2배)
# 즉 이 값은 혼자 조절할 수 있는 값이 아니라 저 둘과 묶여 있다. 셋을 같이
# 노출하지 않는 한 파라미터로 여는 것은 튜닝을 깨뜨리는 손잡이만 만드는 셈이다.
#
# MGeo 원본 밀도는 맵마다 다르므로(실측: KIAPI 2.323 m/점 · K-City 0.493 m/점)
# 어느 맵을 쓰든 여기서 다시 샘플링해 0.5 m 로 맞춘다.
DEFAULT_SPACING = 0.5

# 링크 이음매에서 허용하는 진행 방향 변화(도). 이보다 크게 꺾이는 후속 링크는
# 같은 도로의 반대 차선으로 본다 — MGeo 는 양방향 링크를 같은 노드에 물려 둔다.
# 90° 로 두면 직각 교차로 진입이 막히고, 180° 로 두면 반전을 그대로 허용한다.
# 실측 이음매 각도: K-City 순환 최대 27.7° · KIAPI 정상 이음매 2.4° ·
# KIAPI 반대 차선 175.9°. 그 사이에 여유 있게 둔다.
MAX_SEAM_TURN_DEG = 120.0

# find_loop DFS 확장 횟수 상한. 2026-09-26 실측(링크마다 find_loop 를 상한 없이 · 300만에서 끊어 잼):
#   KIAPI    기동 링크 최대 1,564 번 · 0.01 s
#   K-City   순환을 찾은 링크 1.5만~18.5만 번(2~4 s), 드물게 106만 번(12 s) · 순환이 없는 링크는 300만에서도 안 끝남
#   상암     기동 링크 8.8만 · 48만 번(5 · 8.5 s), 드물게 149만 번(22 s) · 순환이 없는 링크는 300만에서 30~67 s
# **300만이다 — 100만으로 두면 K-City 링크 18개의 코스가 바뀐다**(검증 코스 위 링크 3개 포함: 3163 m 순환이
# 415 m 단방향 등. 100만~300만 번 만에 끝나던 탐색이다 — 2026-09-26 검토, 전 링크 비교). 300만이면 지금까지
# 되던 탐색은 그대로 되고, 끝나지 않던 탐색(상암 순환 없는 링크)은 30~70 s 안에서 끊긴다. 상한에 닿으면
# 찾은 것 중 가장 긴 순환을 쓰고, 하나도 없으면 build_circuit 이 단방향 코스로 물러선다 — 경로 한 줄
# 요약(describe_route)에 드러난다. 상암처럼 큰 맵은 판단의 코스 표(route_code)로 기동하면 이 탐색을 건너뛴다.
FIND_LOOP_MAX_STEPS = 3_000_000


class LinkMap:
    def __init__(self, map_name="R_KR_PG_K-City", mgeo_dir=None):
        # 이 맵의 폴더. 링크 말고도 신호(traffic_light_set.json)를 같은 곳에서 읽는다.
        self.folder = os.path.join(mgeo_dir or MGEO, map_name)
        f = os.path.join(self.folder, "link_set.json")
        links = json.load(io.open(f, encoding="utf-8"))
        self.L = {l["idx"]: l for l in links if l.get("points")}
        self.out = collections.defaultdict(list)
        for l in self.L.values():
            self.out[l["from_node_idx"]].append(l["idx"])

    def length(self, lid):
        p = self.L[lid]["points"]
        return sum(math.dist(p[i][:2], p[i - 1][:2]) for i in range(1, len(p)))

    # ── 이음매 진행 방향 ────────────────────────────────────
    #
    # MGeo 는 같은 도로의 반대 차선 링크도 같은 노드에 물려 둔다. 그래서
    # to_node 만 보고 후속을 고르면 **진행 방향이 뒤집힌 링크**를 이어붙인다.
    # 실측(KIAPI): A219AR140093 의 후속이 둘인데 A219AR140014 는 2.4°,
    # A219AR140063 은 175.9° 다. 후자를 물면 (605.9, -1008.9) 에서 경로가
    # 사실상 180° 접히고, 곡률 반경이 0 이라 어떤 조향으로도 따라갈 수 없다.
    def _seg_heading(self, pts, i, j):
        dx, dy = pts[j][0] - pts[i][0], pts[j][1] - pts[i][1]
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return None
        return math.degrees(math.atan2(dy, dx))

    def start_heading(self, lid):
        """링크가 시작되는 방향. 첫 구간으로 잰다(heading_at 은 양 끝점이라
        곡선 링크에서 이음매 각도를 잘못 낸다)."""
        p = self.L[lid]["points"]
        for k in range(1, len(p)):
            h = self._seg_heading(p, 0, k)
            if h is not None:
                return h
        return None

    def end_heading(self, lid):
        """링크가 끝나는 방향. 마지막 구간으로 잰다."""
        p = self.L[lid]["points"]
        for k in range(len(p) - 1, 0, -1):
            h = self._seg_heading(p, k - 1, k)
            if h is not None:
                return h
        return None

    def turn_deg(self, lid, nxt):
        """이음매에서 진행 방향이 몇 도 꺾이는지. 잴 수 없으면 0 으로 본다."""
        a, b = self.end_heading(lid), self.start_heading(nxt)
        if a is None or b is None:
            return 0.0
        return abs((b - a + 180.0) % 360.0 - 180.0)

    def worst_turn(self, chain, closed):
        """체인에서 가장 크게 꺾이는 이음매 → (각도, 앞 링크, 뒤 링크)."""
        worst, where = 0.0, (None, None)
        last = len(chain) if closed else len(chain) - 1
        for i in range(max(0, last)):
            a, b = chain[i], chain[(i + 1) % len(chain)]
            d = self.turn_deg(a, b)
            if d > worst:
                worst, where = d, (a, b)
        return worst, where[0], where[1]

    def successors(self, lid, max_turn=None):
        """다음 링크들. max_turn 을 주면 그만큼 이상 꺾이는 것은 버린다."""
        nxts = self.out.get(self.L[lid]["to_node_idx"], [])
        if max_turn is None:
            return nxts
        return [x for x in nxts if self.turn_deg(lid, x) <= max_turn]

    def find_loop(self, start, min_links=4, max_links=80, max_found=400,
                  max_turn=MAX_SEAM_TURN_DEG, max_steps=None):
        """start 로 돌아오는 순환 중 가장 긴 것.

        먼저 **진행 방향이 이어지는** 후속만 따라가며 찾는다. 그런 순환이 하나도
        없으면 예전처럼 방향을 안 보고 다시 찾는다 — 여기서 None 을 돌려주면
        코스가 통째로 단방향으로 바뀌어 지금까지 돌던 맵의 동작이 달라진다.
        대신 꺾임이 얼마나 큰지는 build_circuit 이 meta 로 올려 보내 경고한다.

        **탐색 횟수에 상한이 있다**(`max_steps`, 기본 FIND_LOOP_MAX_STEPS). 깊이(max_links)와
        찾은 수(max_found)만 막으면 큰 맵에서 끝나지 않는다 — 상암에서 링크에 따라 5 분을 넘겼다
        (2026-09-26, A2218C100120). 이 탐색은 판단 · 제어 노드가 기동할 때 틱 안에서 돌아서 그동안
        노드가 멈춘다. 상한에 닿으면 **그때까지 찾은 것 중 가장 긴 순환**을 돌려준다. 몇 번 돌았는지는
        `last_steps` · `last_capped` 에 남는다.
        """
        if start not in self.L:
            return None
        limit_steps = FIND_LOOP_MAX_STEPS if max_steps is None else max_steps
        self.last_steps, self.last_capped = 0, False

        def search(limit):
            found = []

            def dfs(cur, path, seen):
                if len(path) > max_links or len(found) >= max_found or self.last_capped:
                    return
                if limit_steps and self.last_steps >= limit_steps:
                    self.last_capped = True     # 남은 형제 · 조상도 위 조건에서 바로 빠진다
                    return
                self.last_steps += 1
                for nxt in self.successors(cur, limit):
                    if nxt == start and len(path) >= min_links:
                        found.append(list(path))
                        continue
                    if nxt in seen:
                        continue
                    seen.add(nxt); path.append(nxt)
                    dfs(nxt, path, seen)
                    path.pop(); seen.discard(nxt)

            dfs(start, [start], {start})
            return found

        found = search(max_turn)
        if not found:
            found = search(None)
        if not found:
            return None
        return max(found, key=lambda lp: sum(self.length(x) for x in lp))

    def path_to(self, start, goal, max_links=40, max_turn=MAX_SEAM_TURN_DEG):
        """start 에서 goal 까지 링크 수가 가장 적은 chain (양 끝 포함). 못 가면 None.

        추적 대상이 순찰 코스를 벗어났을 때 대상이 있는 링크까지 길을 낸다
        (S15P21A205-163). 여기서도 방향이 뒤집히는 후속은 버린다 — 반대 차선
        링크를 물면 곡률 반경이 0 인 이음매가 생겨 따라갈 수 없다.

        **가장 짧은 길**이지 가장 빠른 길이 아니다. 링크 하나가 10 m 일 수도
        300 m 일 수도 있어서 길이로 재는 게 맞지만, 대상이 눈앞에서 몇 링크
        앞서 가는 상황이라 후보가 몇 개 안 된다. 길이 가중은 필요해지면 그때
        넣는다.
        """
        if start not in self.L or goal not in self.L:
            return None
        if start == goal:
            return [start]
        prev, queue, seen = {}, collections.deque([start]), {start}
        while queue:
            cur = queue.popleft()
            for nxt in self.successors(cur, max_turn):
                if nxt in seen:
                    continue
                prev[nxt] = cur
                if nxt == goal:
                    chain = [goal]
                    while chain[-1] != start:
                        chain.append(prev[chain[-1]])
                    chain.reverse()
                    return chain if len(chain) <= max_links else None
                seen.add(nxt)
                queue.append(nxt)
        return None

    def path_to_any(self, start, goals, max_links=40, max_turn=MAX_SEAM_TURN_DEG):
        """start 에서 `goals` 중 **가장 먼저 닿는** 링크까지의 chain (양 끝 포함). 못 가면 None.

        순찰 코스로 돌아갈 때 쓴다. 코스는 링크 여러 개짜리 순환이라 **어느 링크에 닿아도**
        코스에 올라탄 것인데, 목표를 코스 첫 링크 하나로 잡으면 그 링크가 뒤에 있을 때
        길이 없다고 나온다 — 2026-09-24 KIAPI 실측에서 추적을 마친 자차가 A219AR140076 에
        갇혀 `순찰 코스로 가는 길이 없다` 를 5 초마다 되풀이했다(추적 경로는 끝이 있는 길이라
        그 끝에서 경로가 사라진다).

        목표마다 BFS 를 따로 도는 것보다 싸다 — 한 번 돌며 목표 집합에 닿는지만 본다.
        """
        goals = set(goals)
        if start not in self.L or not goals:
            return None
        if start in goals:
            return [start]
        prev, queue, seen = {}, collections.deque([start]), {start}
        while queue:
            cur = queue.popleft()
            for nxt in self.successors(cur, max_turn):
                if nxt in seen:
                    continue
                prev[nxt] = cur
                if nxt in goals:
                    chain = [nxt]
                    while chain[-1] != start:
                        chain.append(prev[chain[-1]])
                    chain.reverse()
                    return chain if len(chain) <= max_links else None
                seen.add(nxt)
                queue.append(nxt)
        return None

    def chain_forward(self, start, max_links=80, max_turn=MAX_SEAM_TURN_DEG):
        """순환이 없을 때: 앞으로 가장 긴 링크를 따라 이어붙인다.

        여기서도 방향이 뒤집히는 후속은 버린다. 단방향 코스가 중간에서 접히면
        그 지점에서 경로 이탈로 ABORT 되므로, 거기서 체인을 끊는 것이 맞다.
        """
        cur, chain, used = start, [start], {start}
        for _ in range(max_links - 1):
            cands = [x for x in self.successors(cur, max_turn) if x not in used]
            if not cands:
                break
            cur = max(cands, key=lambda x: len(self.L[x]["points"]))
            used.add(cur); chain.append(cur)
        return chain

    def to_points(self, chain, spacing=DEFAULT_SPACING, closed=False):
        """링크 체인 → 등간격 (x, y) 웨이포인트

        closed 는 체인의 마지막 점이 첫 점으로 돌아오는지다. 꼬리 처리가 그에
        따라 갈린다(아래).
        """
        raw = []
        for lid in chain:
            raw.extend([(p[0], p[1]) for p in self.L[lid]["points"]])
        if spacing <= 0 or len(raw) < 2:
            return raw
        out = [raw[0]]
        acc = 0.0
        for i in range(1, len(raw)):
            seg = math.dist(raw[i - 1], raw[i])
            if seg < 1e-9:
                continue
            acc += seg
            while acc >= spacing:
                t = 1.0 - (acc - spacing) / seg
                out.append((raw[i - 1][0] + (raw[i][0] - raw[i - 1][0]) * t,
                            raw[i - 1][1] + (raw[i][1] - raw[i - 1][1]) * t))
                acc -= spacing

        # 꼬리 — 마지막 샘플과 raw 끝점 사이에 남는 잔여분(= 총 길이 mod spacing).
        #
        # 순환 코스에서는 버린다. 마지막 raw 점이 곧 첫 raw 점이라(실측 폐합오차
        # KIAPI·K-City 모두 0.0000 m) 잔여분은 끝~시작 틈이 되는데, 정의상 늘
        # spacing 미만이다(실측 0.5 m 간격에서 KIAPI 0.3125 m · K-City 0.3791 m).
        # 틈이 간격보다 좁으므로 Pure Pursuit 이 이음매에서 건너뛸 일은 없다.
        # 반대로 그 점을 살리면 첫 점과 겹치는 0 m 구간이 생긴다.
        #
        # 단방향 코스는 반대다. 마지막 점이 코스의 끝이고 vendor 속도 프로파일이
        # 그 끝 10점을 0 으로 만들어 차를 세우므로, 끝을 잘라내면 세울 자리가
        # 그만큼 앞당겨진다. 참조 구현(morai_standard calc_mgeo_path._resample)과
        # 같은 규칙으로 남긴다 — 잔여분이 간격 절반을 넘을 때만.
        if not closed and math.dist(out[-1], raw[-1]) > spacing * 0.5:
            out.append(raw[-1])
        return out

    def heading_at(self, lid):
        p = self.L[lid]["points"]
        return math.degrees(math.atan2(p[-1][1] - p[0][1], p[-1][0] - p[0][0]))


def build_circuit(link_id, map_name="R_KR_PG_K-City", spacing=DEFAULT_SPACING,
                  mgeo_dir=None):
    """현재 링크에서 순회 코스를 만든다 → (points, info)"""
    lm = LinkMap(map_name, mgeo_dir)
    if link_id not in lm.L:
        raise RuntimeError(f"링크 '{link_id}' 를 {map_name} 에서 못 찾음")
    # 순환을 먼저 찾되, **방향이 뒤집히는 순환은 쓰지 않는다.**
    #
    # find_loop 은 방향 제한으로 못 찾으면 제한 없이 다시 찾아 돌려준다. 그렇게
    # 나온 코스에는 180° 가까이 꺾이는 이음매가 섞인다(KIAPI 실측 175.9°,
    # A219AR140093 → A219AR140063). 반대 차선 링크를 후속으로 문 것이라 곡률
    # 반경이 0 이고 차가 그 지점을 돌 수 없다. 완주도 횡오차도 거기서 깨진다.
    #
    # 그럴 때는 단방향 코스로 물러선다. 짧아지지만 실제로 갈 수 있는 길이다.
    # KIAPI 274개 링크 중 116개는 방향이 이어지는 순환(36링크·5036 m)을 만든다 —
    # 차를 그런 링크 위에 두면 순환 코스가 그대로 나온다.
    chain = lm.find_loop(link_id)
    steps, capped = lm.last_steps, lm.last_capped
    closed = chain is not None
    if closed and lm.worst_turn(chain, True)[0] > MAX_SEAM_TURN_DEG:
        chain, closed = None, False
    if not closed:
        chain = lm.chain_forward(link_id)
    points, info = build_chain(chain, closed=closed, lm=lm, spacing=spacing)
    # 탐색이 상한에서 끊겼으면 코스가 가장 긴 순환이 아닐 수 있다 — describe_route 가 알린다.
    info["search_steps"], info["search_capped"] = steps, capped
    return points, info


def build_chain(chain, map_name="R_KR_PG_K-City", closed=False, spacing=DEFAULT_SPACING,
                mgeo_dir=None, lm=None):
    """링크 번호 목록 → (points, info). 순찰 코스도 추적 경로도 여기를 지난다.

    **경로를 주고받을 때는 좌표가 아니라 이 chain 을 넘긴다**(S15P21A205-163).
    판단 노드가 추적 경로를 만들어 제어 노드에 알릴 때, 좌표 배열만 넘기면 받는
    쪽이 정지선 · 방향지시등 · 차선 변경 구간을 다시 만들 수 없다. 같은 chain 을
    이 함수에 넣으면 두 노드가 글자 그대로 같은 경로를 본다.
    """
    lm = lm or LinkMap(map_name, mgeo_dir)
    chain = list(chain)
    if not chain:
        raise RuntimeError("빈 chain")
    missing = [x for x in chain if x not in lm.L]
    if missing:
        raise RuntimeError(f"링크 {missing[:3]} 를 {map_name} 에서 못 찾음")
    pts = lm.to_points(chain, spacing, closed=closed)
    dist = sum(lm.length(x) for x in chain)
    # 가장 크게 꺾이는 이음매를 같이 올려 보낸다. MAX_SEAM_TURN_DEG 를 넘는 값이
    # 남았다는 것은 방향이 이어지는 코스를 못 찾아 물러섰다는 뜻이고, 그 지점은
    # 곡률 반경이 0 에 가까워 따라갈 수 없다. 부르는 쪽이 경고를 띄우게 한다.
    turn, turn_from, turn_to = lm.worst_turn(chain, closed)
    return pts, {"closed": closed, "links": len(chain), "meters": dist,
                 "start_link": chain[0], "heading": lm.heading_at(chain[0]),
                 "max_speed": lm.L[chain[0]].get("max_speed"),
                 "max_turn_deg": turn, "max_turn_at": (turn_from, turn_to),
                 # 받는 쪽이 같은 경로를 다시 만들 수 있게 chain 을 그대로 남긴다.
                 "chain": chain,
                 # 방향지시등 구간(turn_signal.py). 링크 속성과 웨이포인트가 둘 다 있는 곳이 여기다.
                 "signal_spans": plan_signal_spans(lm, chain, pts, spacing, closed),
                 # 신호 정지선(traffic_light.py) — 신호가 물린 링크의 시작점. 제어 노드가 신호 정지에 쓴다.
                 "stop_lines": stop_lines(lm, chain, car_lights_by_link(lm.folder)),
                 # 횡단보도 구간(crosswalk.py) — 경로가 폴리곤을 지나는 곳. 제어 노드가 감속 · 보행자 정지에 쓴다.
                 "crosswalks": crosswalks(pts, spacing, closed, lm.folder),
                 # 차선 변경 가능 구간(lane_spans.py) — 옆 차로 · 흰색 점선 · 웨이포인트별 옆 거리. 제어 노드 차선 변경 기동이 쓴다.
                 "lane_spans": lane_spans(lm, chain, pts, spacing, closed, lm.folder)}


def pick_start_link(x, y, yaw_deg, map_name="R_KR_PG_K-City",
                    radius=25.0, max_heading_diff=90.0, mgeo_dir=None):
    """차량 위치·방향에 맞는 시작 링크를 고른다.

    차가 서 있는 링크를 그냥 쓰면 방향이 반대이거나 직각인 경우가 있다. 실측에서
    차량 heading -89.5° 인데 링크 진행방향이 6.4° 여서 96° 어긋났고, 그대로
    주행하면 경로 이탈로 즉시 ABORT 된다.

    그래서 반경 안의 링크 중 **진행 방향이 차량 heading 과 맞는** 것을 고르고,
    그 안에서 가장 가까운 것을 쓴다. 맞는 게 없으면 None 을 돌려준다.
    """
    lm = LinkMap(map_name, mgeo_dir)
    best, best_score = None, None

    for lid, link in lm.L.items():
        pts = link["points"]
        if len(pts) < 2:
            continue

        # 링크에서 차량과 가장 가까운 점, 그리고 그 지점의 진행 방향
        bi, bd = 0, float("inf")
        for i, p in enumerate(pts):
            d = (p[0] - x) ** 2 + (p[1] - y) ** 2
            if d < bd:
                bd, bi = d, i
        dist = math.sqrt(bd)
        if dist > radius:
            continue

        j = min(bi + 1, len(pts) - 1)
        k = bi if j > bi else max(0, bi - 1)
        head = math.degrees(math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0]))
        diff = abs((head - yaw_deg + 180) % 360 - 180)
        if diff > max_heading_diff:
            continue

        # 거리를 우선하되 방향 오차에 벌점을 준다 (1도 = 0.1 m 상당)
        score = dist + diff * 0.1
        if best_score is None or score < best_score:
            best, best_score = lid, score

    return best


# hint 점에서 이만큼 넘게 떨어진 위치는 "튄" 것으로 보고 경로 전체에서 다시 찾는다 (m). 주행 중에는
# 틱마다 1 m 도 안 움직이고 차로를 바꿔도 4 m 안쪽이라 이 값에 닿지 않는다.
JUMP_M = 20.0


def nearest_offset(points, x, y, hint=0, window=400, closed=False):
    """경로에서 가장 가까운 인덱스와 그 점까지의 거리 (m) → (index, distance).

    hint 주변만 보다가 20 m 넘게 벗어나면 전역 재탐색한다. hint 점에서 JUMP_M 넘게 떨어진 위치(순간이동)도
    처음부터 전역으로 찾는다.

    **closed 를 넘기지 않으면 순환 코스에서 한 바퀴째에 거짓 이탈이 난다.**
    창을 `[0, n)` 으로 자르면 hint 가 n-1 에 닿는 순간 인덱스 0 쪽으로 넘어갈
    수 없고, best_i 가 마지막 점에 박힌 채 거리가 "시작점에서 진행한 거리"
    가 된다. 전역 재탐색은 20 m 를 넘어야 돌지만 이탈 ABORT(6 m)가 먼저
    터진다. 경로 위를 정확히 따라가는 가상 주행으로 재현했다 — 최대 허위 이탈
    19.57 m, 두 바퀴째 6.5 m 지점에서 ABORT. closed 면 인덱스를 모듈로로 감아
    이음매를 그냥 지나간다.
    """
    n = len(points)
    if n == 0:
        return 0, float("inf")
    hx, hy = points[hint % n][0], points[hint % n][1]
    if (hx - x) ** 2 + (hy - y) ** 2 > JUMP_M ** 2:
        # **위치가 튀었다**(시뮬 재배치 · 순간이동). 창 안에서 찾으면 코스가 다시 지나가는 옆 구간에 붙는다 —
        # 2026-09-25 K-City 에서 이탈 16.7 m ABORT 뒤 반대 방향 구간 3.5 m 에 붙어 50 초를 3 m/s 로 기었다.
        hint, window = 0, n
        if not closed:
            return _nearest_all(points, x, y)
    lo, hi = hint - 50, hint + window
    if not closed:
        lo, hi = max(0, lo), min(n, hi)
    best_i, best_d = hint % n, float("inf")
    for k in range(lo, hi):
        i = k % n if closed else k
        d = (points[i][0] - x) ** 2 + (points[i][1] - y) ** 2
        if d < best_d:
            best_d, best_i = d, i
    if best_d > 400:
        return _nearest_all(points, x, y)
    return best_i, math.sqrt(best_d)


def _nearest_all(points, x, y):
    """경로 전체에서 가장 가까운 점 → (index, distance)."""
    best_i, best_d = 0, float("inf")
    for i, p in enumerate(points):
        d = (p[0] - x) ** 2 + (p[1] - y) ** 2
        if d < best_d:
            best_d, best_i = d, i
    return best_i, math.sqrt(best_d)


class RouteError(RuntimeError):
    """다시 불러도 같은 결과가 나오는 경로 실패 — 맵 파일을 못 읽었거나 링크가 맵에 없다."""


# plan_route 가 시작 링크를 어디서 얻었는지 → 로그에 찍는 말.
LINK_SOURCE_TEXT = {"start_link": "파라미터", "pose": "현재 위치", "route_code": "코스 표"}


def plan_route(map_name, mgeo_dir=None, start_link="", pose=None):
    """순찰 경로 → (points, info). 시작 링크를 정하지 못하면 None.

    **순찰 경로를 바꾸려면 여기만 고친다.** 제어 노드(따라갈 경로) · 판단 노드(이탈
    판정 기준) · 주행 기록기(횡오차 기준)가 모두 이 함수로 경로를 만든다. 셋이 서로
    다른 경로를 보면 제어는 멀쩡히 따라가는데 판단이 이탈로 ABORT 하거나, 기록기가
    엉뚱한 선에 대 본 횡오차를 낸다.

    시작 링크는 이 순서로 정한다. 어느 것을 썼는지는 info["link_source"] 에 남는다.
      1. start_link         파라미터로 준 링크            'start_link'
      2. pose               (x, y, yaw_deg) 에서 방향이 맞는 링크(pick_start_link)  'pose'
    둘 다 없으면 None 이다. 측위가 수렴하거나 차가 도로 위로 오면 다시 부른다.

    코스는 그 링크로 돌아오는 가장 긴 순환이다(build_circuit). 점 간격은
    DEFAULT_SPACING 고정이라 같은 링크면 누가 불러도 같은 점이 나온다.

    RouteError — 맵 파일을 못 읽었거나 링크가 맵에 없다. 다시 불러도 같다.
    """
    try:
        link, source = start_link, "start_link"
        if not link and pose is not None:
            link, source = pick_start_link(
                *pose, map_name=map_name, mgeo_dir=mgeo_dir), "pose"
        if not link:
            return None
        points, info = build_circuit(link, map_name=map_name, mgeo_dir=mgeo_dir)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        raise RouteError(f"{map_name}: {exc}") from exc
    info["link_source"] = source
    return points, info


def describe_route(points, info):
    """경로 한 줄 요약. 노드마다 같은 형식으로 찍어야 로그끼리 대 볼 수 있다."""
    source = LINK_SOURCE_TEXT.get(info.get("link_source"), "직접 지정")
    capped = (f" · 순환 탐색이 상한({info.get('search_steps', 0):,}번)에서 끊겼다 — 가장 긴 순환이 아닐 수 있다"
              if info.get("search_capped") else "")
    return (f"{'순환' if info['closed'] else '단방향'} · 시작 링크 {info['start_link']}"
            f"({source}) · 링크 {info['links']}개 · {info['meters']:.0f} m · "
            f"웨이포인트 {len(points)}개{capped}")


def seam_problem(info):
    """따라갈 수 없는 이음매가 남았으면 그 설명, 없으면 None.

    MAX_SEAM_TURN_DEG 를 넘는 값이 남았다는 것은 방향이 이어지는 코스를 못 찾아
    물러섰다는 뜻이고, 그 지점은 곡률 반경이 0 에 가까워 어떤 조향으로도 따라갈 수 없다.
    """
    if info["max_turn_deg"] <= MAX_SEAM_TURN_DEG:
        return None
    a, b = info["max_turn_at"]
    return (f"경로에 {info['max_turn_deg']:.0f}° 꺾이는 이음매가 있다 ({a} → {b}) — "
            "반대 차선 링크를 물었다는 뜻이고 그 지점은 따라갈 수 없다")


if __name__ == "__main__":
    # 손으로 확인할 때 쓴다.  python -m eagleeye_common.route <링크ID>
    # (모듈 맨 끝에 둔다 — 위쪽에 두면 아직 정의되지 않은 이름을 부르게 된다.)
    import sys

    lid = sys.argv[1] if len(sys.argv) > 1 else "A219BS010380"
    pts, info = build_circuit(lid)
    print(f"MGeo {MGEO}")
    print(f"시작 링크 {info['start_link']}  진행 {info['heading']:.1f}°  제한 {info['max_speed']}km/h")
    print(f"{'순환' if info['closed'] else '단방향'} · 링크 {info['links']}개 · {info['meters']:.0f} m")
    print(f"웨이포인트 {len(pts)}개  첫점 ({pts[0][0]:.1f}, {pts[0][1]:.1f})  끝점 ({pts[-1][0]:.1f}, {pts[-1][1]:.1f})")
    # 간격은 튜닝값(local_path_size · window_size)이 기대하는 물리 거리라
    # 눈으로 확인할 수 있어야 한다. 순환이면 끝~시작 틈도 같이 본다.
    if len(pts) > 1:
        gaps = [math.dist(pts[i - 1], pts[i]) for i in range(1, len(pts))]
        seam = math.dist(pts[-1], pts[0])
        print(f"점 간격 평균 {sum(gaps) / len(gaps):.3f} m (min {min(gaps):.3f} "
              f"max {max(gaps):.3f})  끝~시작 {seam:.3f} m")
    # 이음매가 크게 꺾이면 그 지점은 곡률 반경이 0 에 가까워 따라갈 수 없다.
    print(f"최대 이음매 꺾임 {info['max_turn_deg']:.1f}° "
          f"({info['max_turn_at'][0]} → {info['max_turn_at'][1]})"
          f"{'  ← 허용치 %.0f° 초과' % MAX_SEAM_TURN_DEG if info['max_turn_deg'] > MAX_SEAM_TURN_DEG else ''}")
