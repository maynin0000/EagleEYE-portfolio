#!/usr/bin/env python3
"""MGeo 링크 기하로 주행 기준선을 만든다.

`follow_drunk.py` 는 스폰 지점의 heading 으로 **직선** 기준선을 깔았다. 곡선
구간에서 기준선이 도로를 벗어나는 것이 그 방식의 한계였고, 좌회전이 들어가는
시나리오에서는 쓸 수 없다. 이 모듈은 `morai/MGeoData/<맵>/link_set.json` 의
링크 좌표를 이어 붙여 **실제 차로 중심선**을 만든다.

    python scenarios/mgeo_path.py --preview          # ASCII 로 경로 확인
    python scenarios/mgeo_path.py --dump             # routes/*.json 갱신

MGeo 원본은 `morai/MGeoData/` 로 리포지토리에 커밋되어 있다. 그래도 해석이 끝난
폴리라인을 `scenarios/routes/*.json` 으로 굳혀 커밋하고 시나리오 스크립트는 그
파일만으로 돌아간다 — 매 실행마다 33 MB 짜리 `link_set.json` 을 파싱할 이유가 없다.
맵이 갱신되면 `--dump` 를 다시 돌린다.

좌표 규약 — MGeo 로컬 좌표는 시뮬레이터 좌표와 **같다**. yaw 는 둘 다
`atan2(dy, dx)` 의 도(°) 값이고 좌회전이 증가 방향이다. R_KR_PG_KIAPI 에서
스폰 지점 지정 yaw 131.932° 와 그 지점 링크의 heading 131.351° 가 일치하는 것으로
확인했다(0.58° 차).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
REPO = BASE.parent.parent
ROUTES = BASE / "scenarios" / "routes"
DEFAULT_MGEO = REPO / "morai" / "MGeoData"

for _stream in (sys.stdout, sys.stderr):          # 윈도우 콘솔에서 한글이 깨지지 않게
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8", errors="replace")


class MGeoError(RuntimeError):
    pass


# ────────────────────────────────────────────────────────── 기하 유틸
def smoothstep(u: float) -> float:
    """0→1 을 부드럽게 잇는 3차 램프. u=0,1 에서 기울기가 0 이다.

    차선변경 램프에 쓴다. 끝에서 기울기가 0 이므로 램프가 끝나는 순간의 횡속도가
    0 이고, 그래서 목표 차로 중심선의 접선과 각도가 맞는다. 선형 램프를 쓰면
    램프 종료 지점에서 heading 이 꺾여 조향이 한 번 튄다.
    """
    u = 0.0 if u < 0.0 else 1.0 if u > 1.0 else u
    return u * u * (3.0 - 2.0 * u)


def hermite(p0, t0_deg: float, p1, t1_deg: float, n: int, scale: float = 1.0):
    """양 끝의 위치와 접선 방향을 지키는 3차 Hermite 곡선 위의 점 n개.

    MGeo 에 끊긴 구간(교차로 안쪽 등)을 이을 때 쓴다. 직선으로 이으면 양쪽
    링크의 접선과 각도가 맞지 않아 그 지점에서 조향이 튄다.
    """
    d = math.dist(p0, p1) * scale
    m0 = (math.cos(math.radians(t0_deg)) * d, math.sin(math.radians(t0_deg)) * d)
    m1 = (math.cos(math.radians(t1_deg)) * d, math.sin(math.radians(t1_deg)) * d)
    pts = []
    for i in range(n):
        t = (i + 1) / (n + 1)                      # 양 끝점은 원본 링크가 이미 갖고 있다
        h00 = 2 * t**3 - 3 * t**2 + 1
        h10 = t**3 - 2 * t**2 + t
        h01 = -2 * t**3 + 3 * t**2
        h11 = t**3 - t**2
        pts.append((h00 * p0[0] + h10 * m0[0] + h01 * p1[0] + h11 * m1[0],
                    h00 * p0[1] + h10 * m0[1] + h01 * p1[1] + h11 * m1[1]))
    return pts


class Polyline:
    """호길이(s) 로 인덱싱되는 2차원 폴리라인.

    등간격으로 재샘플해 두고 쓴다. 그러면 s → 인덱스가 나눗셈 한 번이고, 곡률과
    heading 을 미리 계산해 둘 수 있다.
    """

    def __init__(self, pts, spacing: float | None = None):
        if len(pts) < 2:
            raise MGeoError("폴리라인에 점이 2개 미만이다")
        self.pts = [(float(p[0]), float(p[1])) for p in pts]
        self.spacing = spacing
        self.s = [0.0]
        for i in range(1, len(self.pts)):
            self.s.append(self.s[-1] + math.dist(self.pts[i - 1], self.pts[i]))
        self.length = self.s[-1]
        self.heading = self._headings()
        self.curvature = self._curvatures()

    # ── 생성
    @classmethod
    def resampled(cls, pts, spacing: float) -> "Polyline":
        """등간격 재샘플. 중복점은 버린다."""
        clean = [tuple(map(float, p[:2])) for p in pts]
        clean = [p for i, p in enumerate(clean) if i == 0 or math.dist(p, clean[i - 1]) > 1e-6]
        raw = cls(clean)
        out, s = [], 0.0
        while s < raw.length:
            out.append(raw.point_at(s))
            s += spacing
        out.append(raw.pts[-1])
        return cls(out, spacing)

    def _headings(self):
        h = []
        for i in range(len(self.pts) - 1):
            a, b = self.pts[i], self.pts[i + 1]
            h.append(math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])))
        h.append(h[-1])
        return h

    def _curvatures(self, window: float = 3.0):
        """heading 변화율(rad/m). 창을 두고 평균해 MGeo 점 간격의 잡음을 없앤다.

        곡률로 코너 진입 속도를 정한다(v ≤ sqrt(a_lat / κ)). 창을 좁게 잡으면
        점 간격이 불규칙한 구간에서 곡률이 튀어 속도 지령이 덜컹거린다.
        """
        k = []
        for i in range(len(self.pts)):
            j0 = self._index_at(max(0.0, self.s[i] - window))
            j1 = self._index_at(min(self.length, self.s[i] + window))
            ds = self.s[j1] - self.s[j0]
            if ds < 1e-6:
                k.append(0.0)
                continue
            dh = (self.heading[j1] - self.heading[j0] + 180.0) % 360.0 - 180.0
            k.append(abs(math.radians(dh) / ds))
        return k

    # ── 조회
    def index_at(self, s: float) -> int:
        """s 에 해당하는 점 인덱스. 미리 계산해 둔 속도 프로파일을 읽을 때 쓴다."""
        return self._index_at(s)

    def _index_at(self, s: float) -> int:
        if self.spacing:
            return max(0, min(len(self.pts) - 1, int(round(s / self.spacing))))
        lo, hi = 0, len(self.s) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if self.s[mid] < s:
                lo = mid + 1
            else:
                hi = mid
        return lo

    def point_at(self, s: float):
        s = max(0.0, min(self.length, s))
        i = self._index_at(s)
        if self.s[i] > s and i > 0:
            i -= 1
        if i >= len(self.pts) - 1:
            return self.pts[-1]
        seg = self.s[i + 1] - self.s[i]
        u = 0.0 if seg < 1e-9 else (s - self.s[i]) / seg
        a, b = self.pts[i], self.pts[i + 1]
        return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)

    def heading_at(self, s: float) -> float:
        return self.heading[self._index_at(max(0.0, min(self.length, s)))]

    def curvature_at(self, s: float) -> float:
        return self.curvature[self._index_at(max(0.0, min(self.length, s)))]

    def offset_point(self, s: float, lat: float):
        """s 지점에서 좌측으로 lat m 떨어진 점. lat 이 음수면 우측이다."""
        x, y = self.point_at(s)
        r = math.radians(self.heading_at(s))
        return (x - lat * math.sin(r), y + lat * math.cos(r))

    def project(self, x: float, y: float, hint_s: float | None = None, window: float = 30.0):
        """(x, y) 를 폴리라인에 투영해 (s, 횡편차) 를 준다. 좌측이 양수.

        hint_s 를 주면 그 앞뒤 window m 만 본다. 경로가 스스로 근접하는 구간
        (교차로에서 되돌아오는 형태) 에서 전역 최근접점을 잡으면 s 가 뒤로
        점프해 스테이지 판정이 무너지기 때문이다.
        """
        if hint_s is None:
            lo, hi = 0, len(self.pts) - 1
        else:
            lo = self._index_at(max(0.0, hint_s - window))
            hi = self._index_at(min(self.length, hint_s + window))
        best = (float("inf"), 0.0, 0.0)
        for i in range(lo, max(lo + 1, hi + 1)):
            d = math.dist((x, y), self.pts[i])
            if d < best[0]:
                best = (d, self.s[i], i)
        s = best[1]
        r = math.radians(self.heading_at(s))
        px, py = self.point_at(s)
        lat = -(x - px) * math.sin(r) + (y - py) * math.cos(r)
        return s, lat

    def s_of(self, x: float, y: float) -> float:
        return self.project(x, y)[0]

    def as_list(self):
        return [[round(p[0], 3), round(p[1], 3)] for p in self.pts]


# ────────────────────────────────────────────────────────── MGeo 로딩
def load_links(mgeo_dir: Path) -> dict:
    f = mgeo_dir / "link_set.json"
    if not f.exists():
        raise MGeoError(
            f"{f} 가 없다. 리포지토리의 morai/MGeoData/<맵>/ 을 확인하거나 "
            f"--mgeo-dir 로 지정할 것.\n"
            f"    (없으면 MORAI 설치본의 MGeoData 에서 복사해 커밋한다)")
    return {l["idx"]: l for l in json.load(f.open(encoding="utf-8"))}


def chain(links: dict, idxs, tol: float = 0.5):
    """링크를 순서대로 이어 붙인 점 목록. 이격이 tol 을 넘으면 알려 준다."""
    pts = []
    for k, spec in enumerate(idxs):
        idx, rev = (spec, False) if isinstance(spec, str) else spec
        if idx not in links:
            raise MGeoError(f"링크 {idx} 가 link_set.json 에 없다")
        p = [tuple(q[:2]) for q in links[idx]["points"]]
        if rev:
            p = p[::-1]
        if pts:
            gap = math.dist(pts[-1], p[0])
            if gap > tol:
                raise MGeoError(f"{idxs[k - 1]} → {idx} 이격 {gap:.2f} m — 체인이 끊겼다")
            p = p[1:]
        pts += p
    return pts


def truncate_at(pts, target, keep: str) -> list:
    """target 최근접점에서 앞/뒤를 자른다. keep='head' 면 앞쪽, 'tail' 이면 뒤쪽."""
    i = min(range(len(pts)), key=lambda j: math.dist(pts[j], target))
    return pts[: i + 1] if keep == "head" else pts[i:]


# ────────────────────────────────────────────── R_KR_PG_KIAPI 시나리오 경로
KIAPI_LC_LEFT = {
    "name": "kiapi_lc_left",
    "map": "R_KR_PG_KIAPI",
    # 순찰차 스폰 — Jira S15P21A205-47 에서 지정된 값
    "spawn": {"pos": [666.38, -1021.31, 0.5], "rot": [0.869, 0.192, 131.932]},
    "waypoints": {
        "spawn":       [666.38, -1021.31],
        "lane_change": [566.39, -910.75],
        "turn":        [422.47, -756.86],
        "stop":        [413.97, -814.47],
    },
    # 우측(2)차선 — 스폰부터. 차선변경 램프가 얹힐 여유를 위해 A219AR140214 까지 넣는다
    "right_links": ["A219AR140196", "A219AR140062", "A219AR140204",
                    "A219AR140086", "A219AR140214"],
    # 좌측(1)차선 — 차선변경 목표. 그대로 좌회전까지 이어진다
    "left_links": ["A219AR140085", "A219AR140212", "A219AR140088", "A219AR140226"],
    # 좌회전 이후 — A219AR140226 끝(216.19°)에서 17.1 m 끊겨 있고, 그 다음은
    # A219AR140014 를 역방향으로 타야 한다. 아래 '경로 주석' 참고
    "final_link": ["A219AR140014", True],
    "bridge_scale": 0.9,
}

# ── 경로 주석 (왜 이렇게 이어 붙였는가)
#
# 1. 정차점 (413.97, -814.47) 은 A219AR140014 중심선에서 0.87 m 다. 그런데 이 링크는
#    **진행 방향이 반대**다(교차로로 올라오는 진입 링크). 링크 그래프상 스폰 링크에서
#    A219AR140014 로 가는 경로는 존재하지 않는다. 그래서 역방향으로 순회한다.
#    시뮬레이터 라우터가 아니라 우리가 기준선을 만들기 때문에 가능하다.
#
# 2. A219AR140226(좌회전) 끝 (393.39, -752.06) 과 A219AR140014 역방향 시작
#    (386.66, -767.77) 사이 17.09 m 가 MGeo 에 없다. 출구 216.19° · 진입 255.49° 로
#    접선이 이어지는 좌곡선이므로 Hermite 로 잇는다.
#
# 3. A219AR140017 은 A219AR140226 에서 이어지는 유일한 후속 링크지만(출구 255.34°),
#    A219AR140014 와 3.17 m 떨어진 **평행 차선**이고 18.5 m 뒤 dead-end 다. 즉 진출
#    차선의 앞부분만 모델링되어 있다. 이걸 넣으면 A219AR140014 로 옮겨 탈 때 3.17 m
#    횡점프가 생기므로 쓰지 않는다.
#
# 4. 따라서 마지막 구간의 기준선은 대향 차선 중심선이다. 지정된 정차점이 그 선에서
#    0.87 m 라 실제 주행한 궤적과 일치하지만, '올바른 차선'으로 달리려면
#    --final-offset -3.17 을 준다. 그 도로에 대향 차량은 없다.


def build_route(mgeo_dir: Path, spec: dict = KIAPI_LC_LEFT, spacing: float = 0.5) -> dict:
    """MGeo 에서 좌/우 차선 기준선 두 개와 스테이지 기준점을 만든다.

    차선변경을 기하에 굳혀 넣지 않고 **두 차선 중심선을 따로** 낸다. 차량마다
    램프 시작 위치가 다르기 때문이다(순찰차는 늦게 변경한다). 실제 주행 경로는
    실행 시점에 `splice_lane_change` 로 합친다.
    """
    links = load_links(mgeo_dir / spec["map"])
    wp = spec["waypoints"]

    right = chain(links, spec["right_links"])
    right = truncate_at(right, wp["spawn"], "tail")

    left = chain(links, spec["left_links"])

    fin_idx, fin_rev = spec["final_link"]
    fin = [tuple(q[:2]) for q in links[fin_idx]["points"]]
    if fin_rev:
        fin = fin[::-1]
    fin = truncate_at(fin, wp["stop"], "head")

    # 좌회전 링크 끝 → 마지막 구간 시작을 접선을 지켜 잇는다
    h_out = math.degrees(math.atan2(left[-1][1] - left[-2][1], left[-1][0] - left[-2][0]))
    h_in = math.degrees(math.atan2(fin[1][1] - fin[0][1], fin[1][0] - fin[0][0]))
    gap = math.dist(left[-1], fin[0])
    n = max(2, int(gap / spacing))
    bridge = hermite(left[-1], h_out, fin[0], h_in, n, spec.get("bridge_scale", 0.9))
    left = left + bridge + fin

    pr = Polyline.resampled(right, spacing)
    pl = Polyline.resampled(left, spacing)

    s_lc = pr.s_of(*wp["lane_change"])
    s_turn = pl.s_of(*wp["turn"])
    s_stop = pl.length
    # 좌/우 차선 간격 — 차선변경 램프의 목표 횡변위이자 --final-offset 의 근거
    _, lane_w = pl.project(*pr.point_at(s_lc), hint_s=None)

    return {
        "spec": spec,
        "right": pr,
        "left": pl,
        "s_lc": s_lc,
        "s_turn": s_turn,
        "s_stop": s_stop,
        "lane_width": abs(lane_w),
        "bridge_gap": gap,
    }


def splice_lane_change(route: dict, lc_shift: float, lc_length: float,
                       final_offset: float = 0.0, spacing: float = 0.5) -> dict:
    """우측 차선 → (차선변경 램프) → 좌측 차선 을 하나의 주행 경로로 합친다.

    램프 구간은 우측 차선의 Frenet 좌표에서 좌측 차선까지의 실측 횡거리를
    smoothstep 으로 채운다. 두 차선이 평행하지 않아도 램프 끝이 정확히 좌측
    차선 중심선에 닿는다(KIAPI 해당 구간은 3.37~3.46 m 로 거의 평행하다).

    lc_shift  : 차선변경 지정점 이후 램프를 시작하기까지의 거리(m).
                순찰차는 이 값을 크게 줘서 뒤늦게 따라 변경한다.
    lc_length : 램프 길이(m). 55 km/h 에서 40 m 면 약 2.6 초다.
    """
    pr, pl = route["right"], route["left"]
    s0 = route["s_lc"] + lc_shift
    s1 = s0 + lc_length
    if s1 > pr.length:
        raise MGeoError(
            f"차선변경 램프가 우측 차선 끝을 넘는다 (필요 {s1:.0f} m / 보유 {pr.length:.0f} m). "
            f"--lc-shift 또는 --lc-length 를 줄일 것")

    pts = [pr.point_at(s) for s in _steps(0.0, s0, spacing)]

    ramp = []
    for s in _steps(s0, s1, spacing):
        # project 는 '질의점이 그 폴리라인의 어느 쪽인가' 를 준다. 우측 차선 점은
        # 좌측 차선 기준으로 -3.38 m (우측) 이므로, 우측 차선에서 좌측 차선까지
        # 가려면 부호를 뒤집어야 한다. 여기서 부호를 틀리면 램프가 반대로 벌어지고
        # 인계점에서 반경 3.5 m 꺾임이 생긴다.
        _, lat = pl.project(*pr.point_at(s), hint_s=None)
        ramp.append(pr.offset_point(s, -lat * smoothstep((s - s0) / lc_length)))
    pts += ramp

    s_handoff, _ = pl.project(*ramp[-1], hint_s=None)
    # 마지막 구간의 횡오프셋(대향 차선 중심선 → 진출 차선)도 계단으로 넣으면
    # 그 지점에서 조향이 튄다. 좌회전 지점 이후 15 m 에 걸쳐 램프로 넣는다.
    s_fin, fin_ramp = route["s_turn"], 15.0
    tail = [pl.offset_point(s, final_offset * smoothstep((s - s_fin) / fin_ramp))
            if final_offset else pl.point_at(s)
            for s in _steps(s_handoff, pl.length, spacing)]
    pts += tail

    path = Polyline.resampled(pts, spacing)
    return {
        "path": path,
        "s_lc_start": path.s_of(*pr.point_at(s0)),
        "s_lc_end": path.s_of(*ramp[-1]),
        "s_turn": path.s_of(*pl.point_at(route["s_turn"])),
        "s_stop": path.length,
    }


def _steps(a: float, b: float, step: float):
    s = a
    while s < b:
        yield s
        s += step
    yield b


def speed_profile(pl: Polyline, vmax_kph: float, a_lat: float = 3.0,
                  a_acc: float = 2.5, a_dec: float = 3.5, v_min_kph: float = 15.0,
                  launch: bool = False):
    """경로 전체의 목표 속도(m/s)를 s 인덱스로 미리 계산한다.

    통과 순서
      1) 곡률 한계   v ≤ sqrt(a_lat / κ)  — 코너에서 미끄러지지 않을 속도
      2) 역방향 통과  뒤 지점의 속도를 감속도로 만족시킬 수 있게 앞을 낮춘다
    끝점 속도는 0 이다. 즉 정차까지 포함된 프로파일이다.

    ``launch=True`` 면 출발 지점 속도를 0 으로 놓고 정방향 가속 한계까지 적용한다.
    **소요 시간을 추정할 때만 쓴다.** 제어 목표로 쓰면 s=0 에서 목표가 0 이 되어
    차가 출발하지 못한다 — 실측에서 순찰차가 그대로 서 있었고, 내리막을 굴러
    s 가 움직인 뒤에야 출발해 선행차와 100 m 가 벌어졌다. 출발 가속은 차량
    동역학과 SpeedLoop 이 알아서 하므로 목표에는 넣지 않는 것이 맞다.

    KIAPI 좌회전 링크는 최소 반경 10 m 라 a_lat 3.0 에서 통과 속도가 18 km/h 다.
    직진 60 km/h 로 달려도 이 코너 때문에 전체 소요가 39초대로 나온다.
    """
    ds = pl.spacing or 0.5
    n = len(pl.pts)
    vmax, vmin = vmax_kph / 3.6, v_min_kph / 3.6
    v = [min(vmax, max(vmin, math.sqrt(a_lat / k) if k > 1e-6 else vmax))
         for k in pl.curvature]
    v[-1] = 0.0
    for i in range(n - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * a_dec * ds))
    if launch:
        v[0] = 0.0
        for i in range(1, n):
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * a_acc * ds))
    return v


def profile_duration(pl: Polyline, v) -> float:
    """speed_profile 을 그대로 따라갈 때의 예상 소요 시간(초)."""
    ds = pl.spacing or 0.5
    return sum(ds / max((v[i] + v[i + 1]) / 2, 0.3) for i in range(len(v) - 1))


# ────────────────────────────────────────────────────────── 저장 · 로드
def dump_route(route: dict, out: Path, mgeo_dir: Path) -> None:
    spec = route["spec"]
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({
        "name": spec["name"],
        "map": spec["map"],
        "generated": datetime.now().isoformat(timespec="seconds"),
        "source": str(mgeo_dir / spec["map"]),
        "spacing": route["right"].spacing,
        "spawn": spec["spawn"],
        "waypoints": spec["waypoints"],
        "links": {"right": spec["right_links"], "left": spec["left_links"],
                  "final": spec["final_link"]},
        "lane_width": round(route["lane_width"], 3),
        "bridge_gap": round(route["bridge_gap"], 3),
        "s_lane_change": round(route["s_lc"], 3),
        "s_turn": round(route["s_turn"], 3),
        "length_right": round(route["right"].length, 3),
        "length_left": round(route["left"].length, 3),
        "paths": {"right": route["right"].as_list(), "left": route["left"].as_list()},
    }, ensure_ascii=False, indent=1), encoding="utf-8")


def load_route(path: Path) -> dict:
    if not path.exists():
        raise MGeoError(f"{path} 가 없다. python scenarios/mgeo_path.py --dump 으로 만들 것")
    d = json.loads(path.read_text(encoding="utf-8"))
    sp = d.get("spacing") or 0.5
    right = Polyline(d["paths"]["right"], sp)
    left = Polyline(d["paths"]["left"], sp)
    return {
        "spec": {"name": d["name"], "map": d["map"], "spawn": d["spawn"],
                 "waypoints": d["waypoints"],
                 "right_links": d["links"]["right"], "left_links": d["links"]["left"],
                 "final_link": d["links"]["final"]},
        "right": right,
        "left": left,
        "s_lc": d["s_lane_change"],
        "s_turn": d["s_turn"],
        "s_stop": left.length,
        "lane_width": d["lane_width"],
        "bridge_gap": d.get("bridge_gap", 0.0),
        "file": str(path),
    }


def dump_mgeo_subset(mgeo_dir: Path, spec: dict, out: Path) -> None:
    """이 경로가 쓴 링크·노드만 뽑아 둔다. AI 팀이 받는 'MGeo(map)' 항목이다."""
    src = mgeo_dir / spec["map"]
    links = json.load((src / "link_set.json").open(encoding="utf-8"))
    used = set(spec["right_links"]) | set(spec["left_links"]) | {spec["final_link"][0]}
    keep = [l for l in links if l["idx"] in used]
    nodes = json.load((src / "node_set.json").open(encoding="utf-8"))
    nids = {l["from_node_idx"] for l in keep} | {l["to_node_idx"] for l in keep}
    out.mkdir(parents=True, exist_ok=True)
    (out / "link_set.json").write_text(
        json.dumps(keep, ensure_ascii=False, indent=1), encoding="utf-8")
    (out / "node_set.json").write_text(
        json.dumps([n for n in nodes if n["idx"] in nids], ensure_ascii=False, indent=1),
        encoding="utf-8")
    for name in ("global_info.json",):
        if (src / name).exists():
            (out / name).write_text((src / name).read_text(encoding="utf-8"), encoding="utf-8")


# ────────────────────────────────────────────────────────── 미리보기
def preview(route: dict, drive: dict | None = None, w: int = 96, h: int = 40) -> str:
    """ASCII 로 경로를 그린다. 시뮬레이터를 켜기 전에 눈으로 검증하는 용도다."""
    layers = [("·", route["right"]), (":", route["left"])]
    if drive:
        layers.append(("#", drive["path"]))
    xs = [p[0] for _, pl in layers for p in pl.pts]
    ys = [p[1] for _, pl in layers for p in pl.pts]
    x0, x1, y0, y1 = min(xs) - 8, max(xs) + 8, min(ys) - 8, max(ys) + 8
    grid = [[" "] * w for _ in range(h)]

    def cell(x, y):
        c = int((x - x0) / (x1 - x0) * (w - 1))
        r = int((y1 - y) / (y1 - y0) * (h - 1))
        return r, c

    for ch, pl in layers:
        for p in pl.pts:
            r, c = cell(*p)
            grid[r][c] = ch
    marks = {"spawn": "1", "lane_change": "2", "turn": "3", "stop": "4"}
    for name, p in route["spec"]["waypoints"].items():
        r, c = cell(*p)
        grid[r][c] = marks.get(name, "*")

    body = "\n".join("".join(row) for row in grid)
    return (f"x {x0:.0f}..{x1:.0f} (→ +x)   y {y0:.0f}..{y1:.0f} (↑ +y)\n"
            f"· 우측차선  : 좌측차선  # 주행경로   "
            f"① 스폰 ② 차선변경 ③ 좌회전 ④ 정차\n{body}")


# ────────────────────────────────────────────────────────── 진입점
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="MGeo 링크 기하 → 주행 기준선 생성 · 미리보기",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--mgeo-dir", type=Path, default=DEFAULT_MGEO,
                   help="MGeoData 디렉터리 (맵 이름 상위)")
    p.add_argument("--spacing", type=float, default=0.5, help="폴리라인 재샘플 간격(m)")
    p.add_argument("--dump", action="store_true", help="routes/<이름>.json 갱신")
    p.add_argument("--out", type=Path, default=None, help="저장 경로 (기본 routes/<이름>.json)")
    p.add_argument("--preview", action="store_true", help="ASCII 로 경로 출력")
    p.add_argument("--from-file", action="store_true",
                   help="MGeo 대신 이미 저장된 routes/*.json 을 읽어 미리보기")
    p.add_argument("--lc-shift", type=float, default=0.0, help="미리보기용 차선변경 지연(m)")
    p.add_argument("--lc-length", type=float, default=40.0, help="미리보기용 램프 길이(m)")
    p.add_argument("--final-offset", type=float, default=0.0,
                   help="좌회전 이후 구간 횡오프셋(m). -3.17 이면 진출 차선")
    return p


def main() -> int:
    args = build_parser().parse_args()
    out = args.out or (ROUTES / f"{KIAPI_LC_LEFT['name']}.json")

    if args.from_file:
        route = load_route(out)
        print(f"{out} 로드 — 우측 {route['right'].length:.1f} m · 좌측 {route['left'].length:.1f} m")
    else:
        route = build_route(args.mgeo_dir, KIAPI_LC_LEFT, args.spacing)
        print(f"MGeo {args.mgeo_dir / KIAPI_LC_LEFT['map']} 에서 생성")
        print(f"  우측 차선 {route['right'].length:7.1f} m   차선변경 지정점 s={route['s_lc']:.1f} m")
        print(f"  좌측 차선 {route['left'].length:7.1f} m   좌회전 지정점  s={route['s_turn']:.1f} m")
        print(f"  차로 간격 {route['lane_width']:.2f} m · 좌회전 이후 보간 구간 {route['bridge_gap']:.2f} m")

    drive = splice_lane_change(route, args.lc_shift, args.lc_length,
                               args.final_offset, route["right"].spacing or 0.5)
    d = drive["path"]
    print(f"  주행 경로 {d.length:7.1f} m  "
          f"(차선변경 {drive['s_lc_start']:.1f}→{drive['s_lc_end']:.1f} m · "
          f"좌회전 {drive['s_turn']:.1f} m · 정차 {drive['s_stop']:.1f} m)")
    kmax = max(d.curvature)
    print(f"  최대 곡률 {kmax:.4f} /m (반경 {1 / kmax if kmax else float('inf'):.1f} m) → "
          f"횡가속 3.0 m/s² 기준 통과 속도 {math.sqrt(3.0 / kmax) * 3.6 if kmax else 0:.0f} km/h")
    for vmax in (45.0, 50.0, 55.0, 60.0):
        v = speed_profile(d, vmax, launch=True)
        print(f"    정속 {vmax:.0f} km/h → 예상 {profile_duration(d, v):5.1f} s "
              f"(코너 최저 {min(v[10:-10]) * 3.6:.0f} km/h)")

    if args.preview:
        print()
        print(preview(route, drive))

    if args.dump:
        dump_route(route, out, args.mgeo_dir)
        print(f"\n저장 : {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
