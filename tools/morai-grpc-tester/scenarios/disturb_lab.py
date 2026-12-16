#!/usr/bin/env python3
"""이상주행 주입 실험실 — Ego 1대를 차선 유지 주행시키고, 웹 UI 에서
``SetVehicleDisturbance`` · ``SetVehicleFaultInjection`` 을 쏴서 그 반응을 본다.

    python scenarios/disturb_lab.py --target 127.0.0.1:7789
    python scenarios/disturb_lab.py --dry-run          # 시뮬레이터 없이 UI·경로만 확인

브라우저가 열리면 왼쪽에 텔레메트리와 주행 경로, 오른쪽에 두 메시지의 입력
폼이 있다. 폼의 값은 그대로 gRPC 메시지 필드이고, 각 필드·열거값의 뜻을
화면에서 읽을 수 있다.

구성
  · 주행 스레드 : ``ControlVehicle`` 을 --rate Hz 로 계속 보낸다. 종방향은
    ``THROTTLE`` 폐루프(이 빌드는 SPEED/ACCELERATION 을 무시한다), 횡방향은
    MGeo 차로 중심선에 대한 pure-pursuit 다.
  · HTTP 스레드 : UI 와 JSON API. 사용자가 보낸 교란 메시지는 주행 스레드와
    같은 gRPC 채널로 나간다(락으로 직렬화).

세 메시지의 관계 — ``SetVehicleDisturbance`` / ``SetVehicleFaultInjection`` 은
우리가 보내는 ``ControlVehicle`` 페이로드를 고쳐 쓰지 않는다. 시뮬레이터 내부
상태를 세팅할 뿐이고, 교란을 실제로 더하는 주체는 시뮬레이터다. 그래서 주행
스레드는 교란이 걸려 있든 말든 '정상 주행'만 계속 지령하고, 화면에 보이는
흔들림은 전부 시뮬레이터가 만든 것이다.

스폰 지점 주의 (R_KR_PG_KIAPI) — 지정된 자세 yaw 132.767° 는 그 지점 MGeo
링크의 진행방향(-47.8°) 과 정확히 반대다. 즉 차는 일방통행 차로를 **역방향으로**
바라보고 선다. 그래서 기준선도 링크를 역순으로 이어 만든다. 이렇게 만든 체인은
21개 링크 · 3691 m 의 완전한 폐루프이고 이격이 0.000 m 라 그대로 계속 돌 수 있다.
자세한 근거는 ``scenarios/README.md`` 의 disturb_lab 절에 적었다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlparse

BASE = Path(__file__).resolve().parent.parent
for _p in (str(BASE), str(BASE / "scenarios")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import client as client_mod  # noqa: E402
import mgeo_path  # noqa: E402
import simlib as S  # noqa: E402

ACTOR = S.ACTOR
SIM = S.SIM
SIMULATOR = S.SIMULATOR


# ════════════════════════════════════════════════════════ 1. MGeo 차로 루프
class LoopPath:
    """닫힌 차로 중심선. 호길이 s 를 전체 길이로 나눈 나머지로 다룬다.

    ``mgeo_path.Polyline`` 은 s 를 [0, length] 로 자른다. 루프를 계속 도는
    주행에서는 s 가 끝에 닿는 순간 목표점이 제자리에 멈춰 조향이 풀리므로,
    나머지 연산으로 감싼다.
    """

    def __init__(self, poly: "mgeo_path.Polyline", closed: bool):
        self.p = poly
        self.closed = closed
        self.length = poly.length
        self.n = len(poly.pts)

    # ── s 정규화
    def wrap(self, s: float) -> float:
        if not self.closed:
            return max(0.0, min(self.length, s))
        return s % self.length

    def point_at(self, s: float):
        return self.p.point_at(self.wrap(s))

    def heading_at(self, s: float) -> float:
        return self.p.heading_at(self.wrap(s))

    def curvature_at(self, s: float) -> float:
        return self.p.curvature_at(self.wrap(s))

    # ── 투영
    def _lateral(self, x: float, y: float, s: float) -> float:
        r = math.radians(self.heading_at(s))
        px, py = self.point_at(s)
        return -(x - px) * math.sin(r) + (y - py) * math.cos(r)

    def project_global(self, x: float, y: float):
        """전 구간 최근접점. 첫 틱에서 한 번만 쓴다(7천 점 스캔, 수 ms)."""
        i = min(range(self.n), key=lambda k: math.dist((x, y), self.p.pts[k]))
        s = self.p.s[i]
        return s, self._lateral(x, y, s)

    def project(self, x: float, y: float, hint_s: float, window: float = 25.0):
        """hint_s 앞뒤 window m 안에서만 찾는다.

        루프는 스스로 근접하는 구간이 있어서(교차로·되돌아오는 직선) 전역
        최근접점을 매 틱 잡으면 s 가 갑자기 점프한다. 그러면 랩 카운트와
        곡률 예측이 같이 무너진다.
        """
        i0 = self.p.index_at(self.wrap(hint_s))
        k = max(1, int(window / (self.p.spacing or 0.5)))
        best_d, best_i = float("inf"), i0
        for d in range(-k, k + 1):
            i = (i0 + d) % self.n if self.closed else max(0, min(self.n - 1, i0 + d))
            dd = math.dist((x, y), self.p.pts[i])
            if dd < best_d:
                best_d, best_i = dd, i
        s = self.p.s[best_i]
        return s, self._lateral(x, y, s)

    def max_curvature(self, s: float, preview: float, step: float = 2.0) -> float:
        d, worst = 0.0, 0.0
        while d <= preview:
            worst = max(worst, self.curvature_at(s + d))
            d += step
        return worst

    def as_list(self, max_points: int = 700):
        stride = max(1, self.n // max_points)
        return [[round(p[0], 1), round(p[1], 1)] for p in self.p.pts[::stride]]


def _link_length(link: dict) -> float:
    pts = [tuple(q[:2]) for q in link["points"]]
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def _link_heading_near(link: dict, xy) -> tuple[float, float]:
    """(스폰점까지 거리, 그 지점 링크 heading°)."""
    pts = [tuple(q[:2]) for q in link["points"]]
    i = min(range(len(pts)), key=lambda k: math.dist(pts[k], xy))
    d = math.dist(pts[i], xy)
    j = min(i, len(pts) - 2)
    return d, math.degrees(math.atan2(pts[j + 1][1] - pts[j][1], pts[j + 1][0] - pts[j][0]))


def build_lane_loop(mgeo_dir: Path, map_name: str, xy, yaw_deg: float,
                    spacing: float = 0.5, max_length: float = 12000.0,
                    tol: float = 1.0) -> dict:
    """스폰 지점의 차로를 차가 바라보는 방향으로 이어 붙여 기준선을 만든다.

    1. 스폰점에 가장 가까운 링크를 고른다.
    2. 그 링크의 heading 과 스폰 yaw 를 비교해 **진행 방향**을 정한다. 90° 를
       넘게 어긋나면 링크를 역방향으로 탄다(= 후속이 아니라 선행 링크로 간다).
    3. 같은 ego_lane 을 우선하고, 없으면 heading 이 가장 매끄럽게 이어지는
       링크를 골라 계속 따라간다. 처음 링크로 되돌아오면 폐루프다.
    """
    links = mgeo_path.load_links(mgeo_dir / map_name)
    if not links:
        raise mgeo_path.MGeoError(f"{map_name} 의 link_set.json 이 비어 있다")

    scored = sorted(((_link_heading_near(l, xy)[0], idx) for idx, l in links.items()))
    start_d, start = scored[0]
    _, start_h = _link_heading_near(links[start], xy)
    dyaw = (start_h - yaw_deg + 180.0) % 360.0 - 180.0
    reverse = abs(dyaw) > 90.0

    by_to: dict[str, list] = {}
    by_from: dict[str, list] = {}
    for l in links.values():
        by_to.setdefault(l["to_node_idx"], []).append(l)
        by_from.setdefault(l["from_node_idx"], []).append(l)

    def out_heading(link: dict) -> float:
        p = [tuple(q[:2]) for q in link["points"]]
        a, b = (p[1], p[0]) if reverse else (p[-2], p[-1])
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

    def in_heading(link: dict) -> float:
        p = [tuple(q[:2]) for q in link["points"]]
        a, b = (p[-1], p[-2]) if reverse else (p[0], p[1])
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

    seq: list[str] = []
    seen: set[str] = set()
    cur, total = start, 0.0
    while cur and cur not in seen and total < max_length:
        seen.add(cur)
        seq.append(cur)
        link = links[cur]
        total += _link_length(link)
        cands = (by_to.get(link["from_node_idx"]) if reverse
                 else by_from.get(link["to_node_idx"])) or []
        if not cands:
            cur = None
            break
        same = [c for c in cands if c["ego_lane"] == link["ego_lane"]] or cands
        h = out_heading(link)
        cur = min(same, key=lambda c: abs((in_heading(c) - h + 180.0) % 360.0 - 180.0))["idx"]

    closed = cur == start

    pts: list[tuple[float, float]] = []
    worst_gap = 0.0
    for k, idx in enumerate(seq):
        p = [tuple(q[:2]) for q in links[idx]["points"]]
        if reverse:
            p = p[::-1]
        if pts:
            gap = math.dist(pts[-1], p[0])
            worst_gap = max(worst_gap, gap)
            if gap > tol:
                raise mgeo_path.MGeoError(
                    f"{seq[k - 1]} → {idx} 이격 {gap:.2f} m — 링크 체인이 끊겼다")
            p = p[1:]
        pts += p
    if closed and math.dist(pts[0], pts[-1]) > 1e-6:
        pts.append(pts[0])          # 마지막 한 칸을 닫는다

    poly = mgeo_path.Polyline.resampled(pts, spacing)
    path = LoopPath(poly, closed)
    return {
        "path": path,
        "links": seq,
        "reverse": reverse,
        "closed": closed,
        "start_link": start,
        "start_dist": start_d,
        "start_dyaw": dyaw,
        "worst_gap": worst_gap,
        "max_speed": min((links[i].get("max_speed") or 0) or 999 for i in seq),
        "lanes": sorted({links[i]["ego_lane"] for i in seq}),
    }


# ════════════════════════════════════════════════════ 2. 메시지 스키마 + 설명
#
# UI 의 폼과 서버의 검증이 같은 정의를 본다. 값은 전부 proto 의 열거자 이름
# 그대로이고, 그대로 gRPC 메시지 필드에 들어간다.

DISTURBANCE_LOCATION = [
    ("DISTURBANCE_LOCATION_ACCEL", "가속 페달",
     "액셀 입력에 외란을 더한다. 의도치 않은 급가속 · 울컥거림."),
    ("DISTURBANCE_LOCATION_BRAKE", "제동 페달",
     "브레이크 입력에 외란을 더한다. 이유 없는 급제동 — 음주·졸음 거동의 대표 신호."),
    ("DISTURBANCE_LOCATION_STEER", "조향",
     "조향 입력에 외란을 더한다. 한쪽으로 훅 꺾이는 급조향."),
    ("DISTURBANCE_LOCATION_HAND_BRAKE", "사이드 브레이크",
     "주차 브레이크를 당긴다. 뒷바퀴가 잠기며 자세가 흐트러진다."),
]

DISTURBANCE_TYPE = [
    ("DISTURBANCE_TYPE_PULSE", "펄스 (1회)",
     "duration 초 동안 magnitude 만큼 밀어 넣고 스스로 끝난다. 한 번 보내면 한 발이다."),
    ("DISTURBANCE_TYPE_NONE", "없음 / 취소",
     "외란을 걸지 않는다. 걸려 있는 펄스를 취소할 때 쓴다."),
]

FAULT_TYPE = [
    ("VEHICLE_FAULT_TYPE_CONTROL", "제어 (control)",
     "가속·제동·조향 신호 자체를 망가뜨린다. ControlVehicle 로 보낸 값이 차량에 "
     "제대로 전달되지 않는 상황."),
    ("VEHICLE_FAULT_TYPE_TIRE", "타이어 (tire)",
     "바퀴를 망가뜨린다. 펑크·정렬 틀어짐."),
    ("VEHICLE_FAULT_TYPE_SENSOR", "센서 (sensor)",
     "센서 출력을 망가뜨린다. 이 실험실은 센서를 붙이지 않으므로 여기서는 효과가 없다."),
]

FAULT_CLASS = [
    ("VEHICLE_FAULT_CLASS_TIMING", "타이밍", "신호가 늦거나 끊긴다."),
    ("VEHICLE_FAULT_CLASS_DATA", "데이터", "신호는 오는데 값이 틀린다."),
    ("VEHICLE_FAULT_CLASS_HARDWARE", "하드웨어", "부품 자체가 망가진다."),
    ("VEHICLE_FAULT_CLASS_UNSPECIFIED", "지정 안 함 (해제 시도)",
     "고장 없음. 걸어 둔 고장을 되돌릴 때 이 값으로 다시 보낸다."),
]

# subclass 번호대가 class 를 그대로 따른다 (1xx=TIMING, 2xx=DATA, 3xx=HARDWARE)
FAULT_SUBCLASS = {
    "VEHICLE_FAULT_CLASS_TIMING": [
        ("VEHICLE_FAULT_SUBCLASS_LOSS_AND_TIMEOUT", "신호 소실 · 타임아웃",
         "지령이 아예 도달하지 않는다. 조향에 걸면 핸들이 먹통이 된다."),
        ("VEHICLE_FAULT_SUBCLASS_DELAYED", "지연",
         "지령이 늦게 도달한다. 늦게 반응해 과보정하는 사행 거동이 나온다."),
    ],
    "VEHICLE_FAULT_CLASS_DATA": [
        ("VEHICLE_FAULT_SUBCLASS_OPEN", "단선 (open)", "회로가 끊긴 값 — 보통 0 으로 고정된다."),
        ("VEHICLE_FAULT_SUBCLASS_SHORT", "단락 (short)", "회로가 붙은 값 — 보통 최대치로 고정된다."),
        ("VEHICLE_FAULT_SUBCLASS_OFFSET", "오프셋", "값에 일정한 편차가 더해진다. 한쪽으로 쏠린다."),
        ("VEHICLE_FAULT_SUBCLASS_STUCK_IN_RANGE", "값 고착",
         "고장 난 순간의 값에 얼어붙는다. 조향에 걸면 그 타각으로 계속 돈다."),
        ("VEHICLE_FAULT_SUBCLASS_OUT_OF_DATA", "범위 이탈", "유효 범위를 벗어난 값이 나온다."),
        ("VEHICLE_FAULT_SUBCLASS_DRIFT_AND_OSCILLATION", "드리프트 · 진동",
         "값이 서서히 흐르거나 떨린다. 미세한 사행에 가장 가깝다."),
    ],
    "VEHICLE_FAULT_CLASS_HARDWARE": [
        ("VEHICLE_FAULT_SUBCLASS_PUNCTURE", "펑크", "타이어 공기압이 빠진다. 그쪽으로 끌린다."),
        ("VEHICLE_FAULT_SUBCLASS_TRANSFORM", "장착 위치 변형", "부품의 위치·자세가 틀어진다."),
    ],
    "VEHICLE_FAULT_CLASS_UNSPECIFIED": [
        ("VEHICLE_FAULT_SUBCLASS_UNSPECIFIED", "지정 안 함", "고장 항목을 비운다."),
    ],
}

FAULT_LOCATION = [
    ("VEHICLE_FAULT_LOCATION_ACCEL", "가속", "가속 신호."),
    ("VEHICLE_FAULT_LOCATION_BRAKE", "제동", "제동 신호."),
    ("VEHICLE_FAULT_LOCATION_STEERING", "조향", "조향 신호. 이상주행 재현에 가장 효과가 크다."),
    ("VEHICLE_FAULT_LOCATION_UNSPECIFIED", "지정 안 함", "위치를 비운다(해제용)."),
]

PRESETS = [
    {"name": "급제동 한 발", "kind": "disturbance", "hint": "0.8초 동안 브레이크를 세게 밟는다",
     "value": {"situation": "DISTURBANCE_LOCATION_BRAKE", "behavior": "DISTURBANCE_TYPE_PULSE",
               "duration": 0.8, "magnitude": 0.7}},
    {"name": "급조향 한 발", "kind": "disturbance", "hint": "0.5초 동안 핸들을 훅 꺾는다",
     "value": {"situation": "DISTURBANCE_LOCATION_STEER", "behavior": "DISTURBANCE_TYPE_PULSE",
               "duration": 0.5, "magnitude": 0.35}},
    {"name": "급가속 한 발", "kind": "disturbance", "hint": "1.2초 동안 액셀을 밟는다",
     "value": {"situation": "DISTURBANCE_LOCATION_ACCEL", "behavior": "DISTURBANCE_TYPE_PULSE",
               "duration": 1.2, "magnitude": 0.8}},
    {"name": "사이드 브레이크", "kind": "disturbance", "hint": "1.0초 동안 주차 브레이크",
     "value": {"situation": "DISTURBANCE_LOCATION_HAND_BRAKE", "behavior": "DISTURBANCE_TYPE_PULSE",
               "duration": 1.0, "magnitude": 1.0}},
    {"name": "조향 먹통", "kind": "fault", "hint": "조향 신호 소실 — 핸들이 안 듣는다",
     "value": {"type": "VEHICLE_FAULT_TYPE_CONTROL",
               "entries": [{"fault_location": "VEHICLE_FAULT_LOCATION_STEERING",
                            "fault_class": "VEHICLE_FAULT_CLASS_TIMING",
                            "fault_subclass": "VEHICLE_FAULT_SUBCLASS_LOSS_AND_TIMEOUT"}]}},
    {"name": "조향 값 고착", "kind": "fault", "hint": "그 순간 타각으로 얼어붙는다",
     "value": {"type": "VEHICLE_FAULT_TYPE_CONTROL",
               "entries": [{"fault_location": "VEHICLE_FAULT_LOCATION_STEERING",
                            "fault_class": "VEHICLE_FAULT_CLASS_DATA",
                            "fault_subclass": "VEHICLE_FAULT_SUBCLASS_STUCK_IN_RANGE"}]}},
    {"name": "조향 지연", "kind": "fault", "hint": "늦게 반응 → 과보정 사행",
     "value": {"type": "VEHICLE_FAULT_TYPE_CONTROL",
               "entries": [{"fault_location": "VEHICLE_FAULT_LOCATION_STEERING",
                            "fault_class": "VEHICLE_FAULT_CLASS_TIMING",
                            "fault_subclass": "VEHICLE_FAULT_SUBCLASS_DELAYED"}]}},
    {"name": "제동 소실", "kind": "fault", "hint": "브레이크가 안 듣는다",
     "value": {"type": "VEHICLE_FAULT_TYPE_CONTROL",
               "entries": [{"fault_location": "VEHICLE_FAULT_LOCATION_BRAKE",
                            "fault_class": "VEHICLE_FAULT_CLASS_TIMING",
                            "fault_subclass": "VEHICLE_FAULT_SUBCLASS_LOSS_AND_TIMEOUT"}]}},
    {"name": "앞좌 타이어 펑크", "kind": "fault", "hint": "그쪽으로 끌린다",
     "value": {"type": "VEHICLE_FAULT_TYPE_TIRE",
               "entries": [{"tire_index": 0,
                            "fault_class": "VEHICLE_FAULT_CLASS_HARDWARE",
                            "fault_subclass": "VEHICLE_FAULT_SUBCLASS_PUNCTURE"}]}},
]


def spec_payload() -> dict:
    def opts(rows):
        return [{"value": v, "label": l, "doc": d} for v, l, d in rows]

    return {
        "disturbance": {
            "rpc": "morai_sim_api.actor.Actor/SetVehicleDisturbance",
            "doc": "가속·제동·조향·사이드브레이크에 외란(펄스)을 한 발 주입한다. "
                   "ControlVehicle 지령 위에 시뮬레이터가 더해 준다. "
                   "주기적으로 보내는 메시지가 아니라 이벤트다 — 한 번 누르면 한 발.",
            "fields": {
                "situation": {"label": "주입 위치 (situation)", "options": opts(DISTURBANCE_LOCATION),
                              "doc": "어느 입력에 외란을 더할지."},
                "behavior": {"label": "외란 형태 (behavior)", "options": opts(DISTURBANCE_TYPE),
                             "doc": "펄스 한 발인지, 취소인지."},
                "duration": {"label": "지속 시간 duration (초)", "min": 0.0, "max": 10.0,
                             "step": 0.1, "default": 0.8,
                             "doc": "이 시간이 지나면 시뮬레이터가 알아서 끝낸다."},
                "magnitude": {"label": "크기 magnitude", "min": -2.0, "max": 2.0,
                              "step": 0.05, "default": 0.7,
                              "doc": "페달은 0~1 스케일, 조향은 rad 로 보인다(양수=좌). "
                                     "정확한 단위는 빌드에 따라 다르니 작은 값부터 올려 볼 것."},
            },
        },
        "fault": {
            "rpc": "morai_sim_api.actor.Actor/SetVehicleFaultInjection",
            "doc": "제어 신호 · 타이어 · 센서에 고장을 건다. 펄스와 달리 한 번 걸면 "
                   "유지되는 상태다. 되돌리려면 class/subclass 를 UNSPECIFIED 로 "
                   "다시 보내거나, 항목을 비워 보낸다(빌드에 따라 동작이 다를 수 있다).",
            "types": opts(FAULT_TYPE),
            "classes": opts(FAULT_CLASS),
            "subclasses": {k: opts(v) for k, v in FAULT_SUBCLASS.items()},
            "locations": opts(FAULT_LOCATION),
            "tire_doc": "0~3. 보통 0=앞좌 · 1=앞우 · 2=뒤좌 · 3=뒤우 이지만 빌드마다 "
                        "다를 수 있으니 화면에서 확인할 것.",
            "sensor_doc": "센서 id 문자열. 이 실험실은 센서를 붙이지 않으므로 "
                          "여기에 무엇을 넣어도 효과가 없다.",
        },
        "presets": PRESETS,
    }


ALL_SUBCLASS = [row for rows in FAULT_SUBCLASS.values() for row in rows]


def _enum(value, rows, field: str, default: str) -> str:
    """열거자 이름을 확인한다. UI 는 드롭다운이라 틀릴 일이 없지만, API 를 직접
    두드리거나 dry-run 으로 돌 때 오타가 조용히 통과하는 것을 막는다."""
    value = value or default
    allowed = {v for v, _, _ in rows}
    if value not in allowed:
        raise ValueError(f"{field}: '{value}' 는 없는 값이다. "
                         f"가능한 값 — {', '.join(sorted(allowed))}")
    return value


def build_disturbance(body: dict, actor: dict) -> dict:
    return {
        "actor_info": actor,
        "situation": _enum(body.get("situation"), DISTURBANCE_LOCATION,
                           "situation", "DISTURBANCE_LOCATION_BRAKE"),
        "behavior": _enum(body.get("behavior"), DISTURBANCE_TYPE,
                          "behavior", "DISTURBANCE_TYPE_PULSE"),
        "duration": float(body.get("duration") or 0.0),
        "magnitude": float(body.get("magnitude") or 0.0),
    }


def build_fault(body: dict, actor: dict) -> dict:
    kind = _enum(body.get("type"), FAULT_TYPE, "type", "VEHICLE_FAULT_TYPE_CONTROL")
    entries = body.get("entries") or []

    def cls(e):
        return _enum(e.get("fault_class"), FAULT_CLASS,
                     "fault_class", "VEHICLE_FAULT_CLASS_UNSPECIFIED")

    def sub(e):
        return _enum(e.get("fault_subclass"), ALL_SUBCLASS,
                     "fault_subclass", "VEHICLE_FAULT_SUBCLASS_UNSPECIFIED")

    out: dict = {"actor_info": actor, "type": kind}
    if kind == "VEHICLE_FAULT_TYPE_CONTROL":
        out["control"] = [{
            "fault_location": _enum(e.get("fault_location"), FAULT_LOCATION,
                                    "fault_location", "VEHICLE_FAULT_LOCATION_UNSPECIFIED"),
            "fault_class": cls(e),
            "fault_subclass": sub(e),
        } for e in entries]
    elif kind == "VEHICLE_FAULT_TYPE_TIRE":
        out["tire"] = [{
            "tire_index": int(e.get("tire_index") or 0),
            "fault_class": cls(e),
            "fault_subclass": sub(e),
        } for e in entries]
    else:
        out["sensor"] = [{
            "sensor_id": str(e.get("sensor_id") or ""),
            "fault_class": cls(e),
            "fault_subclass": sub(e),
            "local_position_offset": S.vec3(e.get("position_offset") or (0, 0, 0)),
            "local_rotation_offset": S.vec3(e.get("rotation_offset") or (0, 0, 0)),
        } for e in entries]
    return out


# ════════════════════════════════════════════════════════════ 3. 백엔드
class GrpcBackend:
    """실제 시뮬레이터. 주행 스레드와 UI 스레드가 같은 채널을 쓰므로 락으로 묶는다."""

    dry = False

    def __init__(self, sim: S.Sim, ego: str, timeout: float):
        self.sim = sim
        self.ego = ego
        self.timeout = timeout
        self.lock = threading.Lock()

    def _call(self, method: str, payload: dict, timeout: float | None = None) -> dict:
        with self.lock:
            try:
                self.sim.call(method, payload, timeout or self.timeout)
                return {"ok": True}
            except (S.SimError, client_mod.CallError) as exc:
                return {"ok": False, "error": str(exc)}

    def state(self, timeout: float | None = None) -> dict | None:
        with self.lock:
            try:
                return self.sim.states(timeout or self.timeout).get(self.ego)
            except (S.SimError, client_mod.CallError):
                return None

    def control(self, cmd: dict, timeout: float | None = None) -> dict:
        return self._call(ACTOR + "ControlVehicle",
                          {"actor_info": self.sim.actor(self.ego), **cmd}, timeout)

    def disturbance(self, body: dict) -> dict:
        payload = build_disturbance(body, self.sim.actor(self.ego))
        return {"payload": payload, **self._call(ACTOR + "SetVehicleDisturbance", payload)}

    def fault(self, body: dict) -> dict:
        payload = build_fault(body, self.sim.actor(self.ego))
        return {"payload": payload, **self._call(ACTOR + "SetVehicleFaultInjection", payload)}

    def respawn(self, pos, rot) -> dict:
        return self._call(ACTOR + "SetTransform", {
            "actor_info": self.sim.actor(self.ego),
            "transform": {"location": S.vec3(pos), "rotation": S.vec3(rot)},
        })


class DryBackend:
    """시뮬레이터 없이 도는 자전거 모델 — 경로와 UI 를 확인하기 위한 것이다.

    **MORAI 가 교란을 어떻게 처리하는지를 흉내 낸 것이 아니다.** 버튼을 눌렀을
    때 화면이 어떻게 움직이는지 보려고 그럴듯하게 반응만 시킨다. 실제 거동은
    시뮬레이터에 붙여서 확인할 것.
    """

    dry = True

    def __init__(self, ego: str, pos, rot, wheel_base: float = 2.875):
        self.ego = ego
        self.x, self.y = float(pos[0]), float(pos[1])
        self.z = float(pos[2])
        self.yaw = math.radians(float(rot[2]))
        self.spawn = (list(pos), list(rot))
        self.v = 0.0                       # m/s
        self.L = wheel_base
        self.cmd = {"throttle": 0.0, "brake": 0.0, "steer": 0.0}
        self.pulses: list[dict] = []       # 살아 있는 disturbance
        self.faults: list[dict] = []       # 걸려 있는 fault
        self.stuck_steer: float | None = None
        self.delay = deque([0.0] * 1, maxlen=1)
        self.lock = threading.Lock()
        self.t = time.perf_counter()

    # ── 백엔드 인터페이스
    def state(self, timeout: float | None = None) -> dict:
        with self.lock:
            self._step()
            return {
                "actor_info": {"id": {"value": self.ego}},
                "transform": {"location": {"x": self.x, "y": self.y, "z": self.z},
                              "rotation": {"x": 0.0, "y": 0.0,
                                           "z": math.degrees(self.yaw)}},
                "global_velocity": {"x": self.v * 3.6 * math.cos(self.yaw),
                                    "y": self.v * 3.6 * math.sin(self.yaw), "z": 0.0},
            }

    def control(self, cmd: dict, timeout: float | None = None) -> dict:
        with self.lock:
            self.cmd = dict(cmd)
        return {"ok": True}

    def disturbance(self, body: dict) -> dict:
        payload = build_disturbance(body, {"id": {"value": self.ego}})
        with self.lock:
            if payload["behavior"] == "DISTURBANCE_TYPE_NONE":
                self.pulses.clear()
            else:
                self.pulses.append({"loc": payload["situation"],
                                    "mag": payload["magnitude"],
                                    "until": time.perf_counter() + payload["duration"]})
        return {"ok": True, "payload": payload}

    def fault(self, body: dict) -> dict:
        payload = build_fault(body, {"id": {"value": self.ego}})
        rows = payload.get("control") or payload.get("tire") or payload.get("sensor") or []
        with self.lock:
            live = [r for r in rows
                    if r.get("fault_subclass") != "VEHICLE_FAULT_SUBCLASS_UNSPECIFIED"]
            if not live:
                self.faults.clear()
                self.stuck_steer = None
            else:
                self.faults = [{"type": payload["type"], **r} for r in live]
                self.stuck_steer = None
        return {"ok": True, "payload": payload}

    def respawn(self, pos, rot) -> dict:
        with self.lock:
            self.x, self.y, self.z = float(pos[0]), float(pos[1]), float(pos[2])
            self.yaw = math.radians(float(rot[2]))
            self.v = 0.0
            self.pulses.clear()
            self.faults.clear()
            self.stuck_steer = None
        return {"ok": True}

    # ── 물리
    def _step(self) -> None:
        now = time.perf_counter()
        dt = min(0.2, max(1e-3, now - self.t))
        self.t = now
        thr = float(self.cmd.get("throttle") or 0.0)
        brk = float(self.cmd.get("brake") or 0.0)
        steer = float(self.cmd.get("steer") or 0.0)
        hand = 0.0

        self.pulses = [p for p in self.pulses if p["until"] > now]
        for p in self.pulses:
            if p["loc"] == "DISTURBANCE_LOCATION_ACCEL":
                thr += p["mag"]
            elif p["loc"] == "DISTURBANCE_LOCATION_BRAKE":
                brk += p["mag"]
            elif p["loc"] == "DISTURBANCE_LOCATION_STEER":
                steer += p["mag"]
            else:
                hand += p["mag"]

        pull = 0.0
        for f in self.faults:
            sub = f.get("fault_subclass")
            if f["type"] == "VEHICLE_FAULT_TYPE_TIRE":
                idx = int(f.get("tire_index") or 0)
                pull += (0.05 if idx in (0, 2) else -0.05)
                continue
            if f["type"] != "VEHICLE_FAULT_TYPE_CONTROL":
                continue
            loc = f.get("fault_location")
            if loc == "VEHICLE_FAULT_LOCATION_STEERING":
                if sub == "VEHICLE_FAULT_SUBCLASS_LOSS_AND_TIMEOUT":
                    steer = 0.0
                elif sub == "VEHICLE_FAULT_SUBCLASS_STUCK_IN_RANGE":
                    if self.stuck_steer is None:
                        self.stuck_steer = steer
                    steer = self.stuck_steer
                elif sub == "VEHICLE_FAULT_SUBCLASS_OFFSET":
                    steer += 0.06
                elif sub == "VEHICLE_FAULT_SUBCLASS_DELAYED":
                    self.delay.append(steer)
                    if self.delay.maxlen != 12:
                        self.delay = deque([steer] * 12, maxlen=12)
                    steer = self.delay[0]
                elif sub == "VEHICLE_FAULT_SUBCLASS_DRIFT_AND_OSCILLATION":
                    steer += 0.05 * math.sin(now * 2.2)
            elif loc == "VEHICLE_FAULT_LOCATION_BRAKE":
                if sub in ("VEHICLE_FAULT_SUBCLASS_LOSS_AND_TIMEOUT",
                           "VEHICLE_FAULT_SUBCLASS_OPEN"):
                    brk = 0.0
                elif sub == "VEHICLE_FAULT_SUBCLASS_SHORT":
                    brk = 1.0
            elif loc == "VEHICLE_FAULT_LOCATION_ACCEL":
                if sub in ("VEHICLE_FAULT_SUBCLASS_LOSS_AND_TIMEOUT",
                           "VEHICLE_FAULT_SUBCLASS_OPEN"):
                    thr = 0.0
                elif sub == "VEHICLE_FAULT_SUBCLASS_SHORT":
                    thr = 1.0

        thr = S.clamp(thr, 0.0, 1.5)
        brk = S.clamp(brk + hand * 0.8, 0.0, 1.5)
        steer = S.clamp(steer + pull, -0.7, 0.7)

        a = thr * 3.0 - brk * 6.0 - 0.012 * self.v * self.v - (0.3 if self.v > 0.1 else 0.0)
        self.v = max(0.0, self.v + a * dt)
        if abs(steer) > 1e-4 and self.v > 0.05:
            self.yaw += self.v / self.L * math.tan(steer) * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt


# ════════════════════════════════════════════════════════════ 4. 주행 스레드
class Driver(threading.Thread):
    """MGeo 차로 중심선을 pure-pursuit 로 따라간다.

    교란이 걸려 있어도 이 루프는 아무것도 바꾸지 않는다. '정상 주행 지령'을
    계속 보내는 것이 실험의 기준선이기 때문이다 — 화면에서 보이는 이탈은
    전부 시뮬레이터가 만든 것이다.
    """

    def __init__(self, backend, route: dict, args, spec: dict, log):
        super().__init__(name="driver", daemon=True)
        self.backend = backend
        self.path: LoopPath = route["path"]
        self.args = args
        self.spec = spec
        self.log = log
        self.loop = S.SpeedLoop(args.rate, args.kp_speed, args.ki_speed)
        self.period = 1.0 / args.rate
        self.cruise = float(args.speed)
        self.running = True
        self.stop_flag = threading.Event()
        self.s = None
        self.lap = 0
        self.snap: dict = {"ready": False}
        self.snap_lock = threading.Lock()
        self.misses = 0
        self.max_lat = 0.0
        self.t0 = time.perf_counter()

    # ── 외부 조작
    def set_cruise(self, kph: float) -> None:
        self.cruise = S.clamp(float(kph), 0.0, 120.0)

    def set_running(self, on: bool) -> None:
        self.running = bool(on)
        self.loop.integral = 0.0

    def reset_track(self) -> None:
        self.s = None
        self.lap = 0
        self.max_lat = 0.0

    def snapshot(self) -> dict:
        with self.snap_lock:
            return dict(self.snap)

    # ── 루프
    def run(self) -> None:
        while not self.stop_flag.is_set():
            t0 = time.perf_counter()
            try:
                self._tick()
            except Exception as exc:                      # 주행 스레드는 죽으면 안 된다
                self.log("error", f"주행 루프 예외: {type(exc).__name__}: {exc}")
                time.sleep(0.5)
            time.sleep(max(0.0, self.period - (time.perf_counter() - t0)))

    def _tick(self) -> None:
        st = self.backend.state(timeout=self.period * 3)
        if not st:
            self.misses += 1
            if self.misses in (int(self.args.rate * 3), int(self.args.rate * 15)):
                self.log("warn", f"상태 조회 실패가 {self.misses}회 연속이다")
            return
        self.misses = 0

        x, y = S.xy_of(st)
        yaw = S.yaw_of(st)
        v = S.speed_kph(st)

        if self.s is None:
            s, lat = self.path.project_global(x, y)
        else:
            s, lat = self.path.project(x, y, self.s)
            if self.path.closed and self.s - s > self.path.length * 0.5:
                self.lap += 1                              # s 가 되감겼다 = 한 바퀴
        self.s = s
        self.max_lat = max(self.max_lat, abs(lat))

        # 조향 — 속도에 비례해 늘어나는 전방주시거리
        ld = S.clamp(self.args.lookahead + self.args.lookahead_k * (v / 3.6),
                     self.args.lookahead, 30.0)
        steer = S.pure_pursuit(x, y, yaw, self.path.point_at(s + ld),
                               self.spec["wheel_base"], self.spec["max_steer"])

        # 속도 — 앞쪽 곡률로 제한한다 (v <= sqrt(a_lat / k))
        k = self.path.max_curvature(s, self.args.curve_preview)
        v_curve = math.sqrt(self.args.a_lat / k) * 3.6 if k > 1e-4 else 999.0
        target = 0.0 if not self.running else min(self.cruise, v_curve)

        cmd = {"steer": round(steer, 4), **S.throttle_cmd(self.loop, target, v)}
        res = self.backend.control(cmd, timeout=self.period * 3)

        with self.snap_lock:
            self.snap = {
                "ready": True,
                "t": round(time.perf_counter() - self.t0, 1),
                "x": round(x, 2), "y": round(y, 2), "yaw": round(yaw, 2),
                "speed": round(v, 2), "target": round(target, 2),
                "cruise": round(self.cruise, 1),
                "curve_limit": round(min(v_curve, 999.0), 1),
                "curvature": round(k, 5),
                "s": round(s, 1), "lat": round(lat, 3), "max_lat": round(self.max_lat, 3),
                "lap": self.lap, "length": round(self.path.length, 1),
                "steer": round(steer, 4), "steer_deg": round(math.degrees(steer), 2),
                "throttle": cmd.get("throttle", 0.0), "brake": cmd.get("brake", 0.0),
                "running": self.running,
                "rpc_ok": bool(res.get("ok")),
                "rpc_error": res.get("error", ""),
            }


# ════════════════════════════════════════════════════════════════ 5. 웹 UI
PAGE = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MORAI 이상주행 주입 실험실</title>
<style>
:root{
  --bg:#0f1115; --panel:#171a21; --panel2:#1e222b; --line:#2b313d;
  --fg:#e6e9ef; --dim:#98a2b3; --accent:#4da3ff; --warn:#ffb454; --bad:#ff6b6b; --ok:#4ade80;
}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);
  font:14px/1.55 "Malgun Gothic","Segoe UI",system-ui,sans-serif}
header{display:flex;flex-wrap:wrap;gap:8px 18px;align-items:baseline;
  padding:12px 18px;background:var(--panel);border-bottom:1px solid var(--line)}
header h1{font-size:16px;margin:0;font-weight:650}
header .meta{color:var(--dim);font-size:12px}
header .meta b{color:var(--fg);font-weight:600}
.badge{padding:2px 9px;border-radius:99px;font-size:11px;font-weight:700}
.badge.on{background:#14532d;color:#86efac}.badge.off{background:#4c1d1d;color:#fca5a5}
.badge.dry{background:#3b2f0b;color:#fcd34d}
main{display:grid;grid-template-columns:minmax(320px,420px) 1fr;gap:14px;padding:14px;
  align-items:start}
@media(max-width:1000px){main{grid-template-columns:1fr}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;
  padding:14px 16px;margin-bottom:14px}
.card h2{margin:0 0 4px;font-size:14px;font-weight:650}
.card h2 .rpc{font:11px ui-monospace,Consolas,monospace;color:var(--accent);
  font-weight:400;margin-left:6px}
.card .doc{color:var(--dim);font-size:12px;margin:0 0 12px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px}
.tile{background:var(--panel2);border-radius:8px;padding:8px 10px}
.tile .k{color:var(--dim);font-size:11px}
.tile .v{font:600 17px/1.3 ui-monospace,Consolas,monospace}
.tile .u{color:var(--dim);font-size:11px;font-weight:400}
label{display:block;margin:10px 0 0}
label .name{font-size:12px;font-weight:600}
label .help{display:block;color:var(--dim);font-size:11px;margin:1px 0 4px}
select,input[type=number],input[type=text]{width:100%;background:var(--panel2);
  color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:7px 9px;font:inherit}
select:focus,input:focus{outline:1px solid var(--accent);border-color:var(--accent)}
.optdoc{color:var(--warn);font-size:11px;margin-top:3px;min-height:15px}
.row{display:flex;gap:8px}.row>*{flex:1}
button{background:var(--panel2);color:var(--fg);border:1px solid var(--line);
  border-radius:6px;padding:8px 12px;font:inherit;cursor:pointer}
button:hover{border-color:var(--accent)}
button.primary{background:var(--accent);border-color:var(--accent);color:#04101f;font-weight:700}
button.ghost{font-size:12px;padding:5px 9px}
button.danger{border-color:#7f1d1d;color:#fca5a5}
.entries{margin-top:10px}
.entry{border:1px solid var(--line);border-radius:8px;padding:10px 12px;margin-top:8px;
  background:#141821;position:relative}
.entry .rm{position:absolute;right:8px;top:8px;padding:2px 8px;font-size:11px}
.presets{display:flex;flex-wrap:wrap;gap:6px;margin-top:6px}
.log{max-height:260px;overflow:auto;font:12px/1.5 ui-monospace,Consolas,monospace}
.log div{padding:3px 0;border-bottom:1px solid #20242e;white-space:pre-wrap;word-break:break-all}
.log .send{color:var(--accent)}.log .ok{color:var(--ok)}
.log .warn{color:var(--warn)}.log .error{color:var(--bad)}
.log .info{color:var(--dim)}
canvas{width:100%;height:auto;display:block;background:#0b0d12;border-radius:8px}
.note{color:var(--warn);font-size:12px;background:#241d0c;border:1px solid #4a3c14;
  border-radius:8px;padding:9px 11px;margin:10px 0 0}
.sent{font:11px/1.5 ui-monospace,Consolas,monospace;color:var(--dim);
  background:#11141b;border-radius:6px;padding:8px;margin-top:8px;white-space:pre;
  overflow-x:auto;max-height:170px}
</style></head><body>
<header>
  <h1>MORAI 이상주행 주입 실험실</h1>
  <span id="badge" class="badge off">연결 대기</span>
  <span class="meta">대상 <b id="m-target">-</b></span>
  <span class="meta">맵 <b id="m-map">-</b></span>
  <span class="meta">Ego <b id="m-ego">-</b></span>
  <span class="meta">기준선 <b id="m-route">-</b></span>
</header>
<main>
  <div>
    <div class="card">
      <h2>주행 상태</h2>
      <p class="doc">아래 값은 <code>ControlVehicle</code> 로 나가는 지령과
        MGeo 차로 중심선 대비 실제 위치다.</p>
      <div class="grid">
        <div class="tile"><div class="k">속도</div><div class="v"><span id="t-speed">-</span><span class="u"> km/h</span></div></div>
        <div class="tile"><div class="k">목표</div><div class="v"><span id="t-target">-</span><span class="u"> km/h</span></div></div>
        <div class="tile"><div class="k">횡편차</div><div class="v"><span id="t-lat">-</span><span class="u"> m</span></div></div>
        <div class="tile"><div class="k">최대 횡편차</div><div class="v"><span id="t-maxlat">-</span><span class="u"> m</span></div></div>
        <div class="tile"><div class="k">조향</div><div class="v"><span id="t-steer">-</span><span class="u"> °</span></div></div>
        <div class="tile"><div class="k">throttle</div><div class="v" id="t-thr">-</div></div>
        <div class="tile"><div class="k">brake</div><div class="v" id="t-brk">-</div></div>
        <div class="tile"><div class="k">주행거리</div><div class="v"><span id="t-s">-</span><span class="u"> m</span></div></div>
        <div class="tile"><div class="k">랩</div><div class="v" id="t-lap">-</div></div>
      </div>
      <canvas id="map" width="760" height="500" style="margin-top:12px"></canvas>
      <label><span class="name">목표 속도 (km/h)</span>
        <span class="help">코너에서는 곡률 한계까지 자동으로 낮아진다.
          현재 곡률 한계 <b id="t-curve">-</b> km/h</span>
        <div class="row">
          <input id="cruise" type="number" min="0" max="100" step="1">
          <button id="b-cruise" class="primary" style="flex:0 0 80px">적용</button>
        </div>
      </label>
      <div class="row" style="margin-top:10px">
        <button id="b-run">일시정지</button>
        <button id="b-respawn">스폰 위치로</button>
      </div>
    </div>
  </div>

  <div>
    <!-- ─────────────────────────── Disturbance ─────────────────────────── -->
    <div class="card">
      <h2>외란 주입<span class="rpc" id="d-rpc"></span></h2>
      <p class="doc" id="d-doc"></p>
      <div id="d-fields"></div>
      <div class="row" style="margin-top:12px">
        <button id="d-send" class="primary">SetVehicleDisturbance 전송</button>
      </div>
      <div class="presets" id="d-presets"></div>
      <div class="sent" id="d-sent" hidden></div>
    </div>

    <!-- ────────────────────────── FaultInjection ───────────────────────── -->
    <div class="card">
      <h2>고장 주입<span class="rpc" id="f-rpc"></span></h2>
      <p class="doc" id="f-doc"></p>
      <label><span class="name">고장 종류 (type)</span>
        <span class="help">고른 종류에 해당하는 항목 목록만 메시지에 담긴다.</span>
        <select id="f-type"></select>
        <div class="optdoc" id="f-type-doc"></div>
      </label>
      <div class="note" id="f-note" hidden></div>
      <div class="entries" id="f-entries"></div>
      <div class="row" style="margin-top:10px">
        <button id="f-add" class="ghost" style="flex:0 0 auto">+ 항목 추가</button>
      </div>
      <div class="row" style="margin-top:12px">
        <button id="f-send" class="primary">SetVehicleFaultInjection 전송</button>
        <button id="f-clear" class="danger" style="flex:0 0 130px">해제 시도</button>
      </div>
      <div class="presets" id="f-presets"></div>
      <div class="sent" id="f-sent" hidden></div>
    </div>

    <div class="card">
      <h2>이벤트 로그</h2>
      <p class="doc">보낸 메시지와 시뮬레이터 응답. 실패하면 gRPC 상태코드가 그대로 찍힌다.</p>
      <div class="log" id="log"></div>
    </div>
  </div>
</main>
<script>
const $ = s => document.querySelector(s);
let SPEC = null, ROUTE = null, cruiseTouched = false;

const opt = (o) => { const e = document.createElement('option');
  e.value = o.value; e.textContent = o.label; e.dataset.doc = o.doc || ''; return e; };
const fill = (sel, opts) => { sel.innerHTML=''; opts.forEach(o => sel.appendChild(opt(o))); };
const docOf = sel => sel.selectedOptions[0]?.dataset.doc || '';

// ───────────────────────────────────────────── Disturbance 폼
function buildDisturbance(){
  const d = SPEC.disturbance;
  $('#d-rpc').textContent = d.rpc; $('#d-doc').textContent = d.doc;
  const host = $('#d-fields'); host.innerHTML = '';
  for (const [key, f] of Object.entries(d.fields)){
    const lab = document.createElement('label');
    lab.innerHTML = `<span class="name">${f.label}</span><span class="help">${f.doc}</span>`;
    let input;
    if (f.options){
      input = document.createElement('select'); fill(input, f.options);
      const dd = document.createElement('div'); dd.className='optdoc';
      input.onchange = () => dd.textContent = docOf(input);
      lab.append(input, dd); input.onchange();
    } else {
      input = document.createElement('input'); input.type='number';
      input.min=f.min; input.max=f.max; input.step=f.step; input.value=f.default;
      lab.append(input);
    }
    input.id = 'd-' + key;
    host.append(lab);
  }
}
const readDisturbance = () => ({
  situation: $('#d-situation').value, behavior: $('#d-behavior').value,
  duration: parseFloat($('#d-duration').value), magnitude: parseFloat($('#d-magnitude').value),
});

// ───────────────────────────────────────────── Fault 폼
function faultEntry(preset){
  const kind = $('#f-type').value, f = SPEC.fault;
  const box = document.createElement('div'); box.className = 'entry';
  const rm = document.createElement('button');
  rm.className='ghost rm'; rm.textContent='삭제'; rm.onclick = () => box.remove();
  box.append(rm);

  const add = (name, help, node, docNode) => {
    const lab = document.createElement('label');
    lab.innerHTML = `<span class="name">${name}</span><span class="help">${help}</span>`;
    lab.append(node); if (docNode) lab.append(docNode); box.append(lab);
  };

  if (kind === 'VEHICLE_FAULT_TYPE_CONTROL'){
    const loc = document.createElement('select'); fill(loc, f.locations);
    loc.className='f-loc';
    const ld = document.createElement('div'); ld.className='optdoc';
    loc.onchange = () => ld.textContent = docOf(loc);
    add('고장 위치 (fault_location)', '어느 제어 신호를 망가뜨릴지.', loc, ld); loc.onchange();
  } else if (kind === 'VEHICLE_FAULT_TYPE_TIRE'){
    const ti = document.createElement('input');
    ti.type='number'; ti.min=0; ti.max=3; ti.step=1; ti.value=0; ti.className='f-tire';
    add('바퀴 번호 (tire_index)', f.tire_doc, ti);
  } else {
    const sid = document.createElement('input');
    sid.type='text'; sid.placeholder='sensor_id'; sid.className='f-sensor';
    add('센서 id (sensor_id)', f.sensor_doc, sid);
  }

  const cls = document.createElement('select'); fill(cls, f.classes); cls.className='f-class';
  const cd = document.createElement('div'); cd.className='optdoc';
  const sub = document.createElement('select'); sub.className='f-sub';
  const sd = document.createElement('div'); sd.className='optdoc';
  cls.onchange = () => { cd.textContent = docOf(cls);
    fill(sub, f.subclasses[cls.value] || []); sub.onchange(); };
  sub.onchange = () => sd.textContent = docOf(sub);
  add('고장 분류 (fault_class)', '타이밍 / 데이터 / 하드웨어. 아래 세부 항목이 여기에 따라 바뀐다.', cls, cd);
  add('세부 항목 (fault_subclass)', '분류에 속한 값만 유효하다.', sub, sd);
  cls.onchange();

  if (preset){
    if (preset.fault_location) { const e=box.querySelector('.f-loc'); if(e){e.value=preset.fault_location; e.onchange();} }
    if (preset.tire_index !== undefined) { const e=box.querySelector('.f-tire'); if(e) e.value=preset.tire_index; }
    if (preset.fault_class) { cls.value = preset.fault_class; cls.onchange(); }
    if (preset.fault_subclass) { sub.value = preset.fault_subclass; sub.onchange(); }
  }
  $('#f-entries').append(box);
}

function buildFault(){
  const f = SPEC.fault;
  $('#f-rpc').textContent = f.rpc; $('#f-doc').textContent = f.doc;
  fill($('#f-type'), f.types);
  $('#f-type').onchange = () => {
    $('#f-type-doc').textContent = docOf($('#f-type'));
    const sensor = $('#f-type').value === 'VEHICLE_FAULT_TYPE_SENSOR';
    $('#f-note').hidden = !sensor;
    $('#f-note').textContent = '이 실험실은 Ego 에 센서를 붙이지 않는다. 센서 고장은 ' +
      '메시지 형태를 확인하는 용도로만 보내진다 — 주행에는 영향이 없다.';
    $('#f-entries').innerHTML = ''; faultEntry();
  };
  $('#f-type').onchange();
  $('#f-add').onclick = () => faultEntry();
}

function readFault(){
  const kind = $('#f-type').value;
  const entries = [...document.querySelectorAll('#f-entries .entry')].map(box => {
    const e = { fault_class: box.querySelector('.f-class').value,
                fault_subclass: box.querySelector('.f-sub').value };
    const loc = box.querySelector('.f-loc'), ti = box.querySelector('.f-tire'),
          sid = box.querySelector('.f-sensor');
    if (loc) e.fault_location = loc.value;
    if (ti) e.tire_index = parseInt(ti.value || '0', 10);
    if (sid) e.sensor_id = sid.value;
    return e;
  });
  return { type: kind, entries };
}

// ───────────────────────────────────────────── 프리셋
function buildPresets(){
  const mk = (host, kind) => {
    host.innerHTML = '';
    SPEC.presets.filter(p => p.kind === kind).forEach(p => {
      const b = document.createElement('button');
      b.className='ghost'; b.textContent = p.name; b.title = p.hint;
      b.onclick = () => {
        if (kind === 'disturbance'){
          for (const [k,v] of Object.entries(p.value)){
            const el = $('#d-'+k); if(!el) continue; el.value = v; if (el.onchange) el.onchange();
          }
        } else {
          $('#f-type').value = p.value.type; $('#f-type').onchange();
          $('#f-entries').innerHTML = '';
          p.value.entries.forEach(e => faultEntry(e));
        }
      };
      host.append(b);
    });
  };
  mk($('#d-presets'), 'disturbance');
  mk($('#f-presets'), 'fault');
}

// ───────────────────────────────────────────── 전송
async function post(url, body){
  const r = await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'},
                             body: JSON.stringify(body||{})});
  return r.json();
}
async function send(url, body, where){
  const out = await post(url, body);
  if (out.payload){
    const el = $(where); el.hidden = false;
    el.textContent = '보낸 메시지\n' + JSON.stringify(out.payload, null, 2);
  }
  refresh();
  return out;
}

// ───────────────────────────────────────────── 지도
function drawMap(st){
  const c = $('#map'), g = c.getContext('2d');
  if (!ROUTE || !ROUTE.points.length) return;
  const P = ROUTE.points;
  const xs = P.map(p=>p[0]), ys = P.map(p=>p[1]);
  const pad = 26;
  const minX=Math.min(...xs), maxX=Math.max(...xs), minY=Math.min(...ys), maxY=Math.max(...ys);
  const k = Math.min((c.width-2*pad)/Math.max(1,maxX-minX), (c.height-2*pad)/Math.max(1,maxY-minY));
  const T = p => [pad + (p[0]-minX)*k, c.height - pad - (p[1]-minY)*k];   // y 위로
  g.clearRect(0,0,c.width,c.height);
  g.strokeStyle='#39414f'; g.lineWidth=2; g.beginPath();
  P.forEach((p,i)=>{ const [X,Y]=T(p); i?g.lineTo(X,Y):g.moveTo(X,Y); });
  if (ROUTE.closed) g.closePath();
  g.stroke();
  const [sx,sy] = T(ROUTE.spawn); g.fillStyle='#4ade80';
  g.beginPath(); g.arc(sx,sy,4,0,7); g.fill();
  if (st && st.ready){
    const [vx,vy] = T([st.x, st.y]);
    g.save(); g.translate(vx,vy); g.rotate(-st.yaw*Math.PI/180);
    g.fillStyle = Math.abs(st.lat) > 1.5 ? '#ff6b6b' : '#4da3ff';
    g.beginPath(); g.moveTo(9,0); g.lineTo(-6,5); g.lineTo(-6,-5); g.closePath(); g.fill();
    g.restore();
  }
}

// ───────────────────────────────────────────── 폴링
let lastLog = 0;
async function refresh(){
  let d; try { d = await (await fetch('/api/state')).json(); } catch(e){ return; }
  const st = d.drive || {};
  const set = (id,v)=>{ const e=$(id); if(e) e.textContent = v; };
  set('#t-speed', st.speed ?? '-');  set('#t-target', st.target ?? '-');
  set('#t-lat', st.lat ?? '-');      set('#t-maxlat', st.max_lat ?? '-');
  set('#t-steer', st.steer_deg ?? '-'); set('#t-thr', st.throttle ?? '-');
  set('#t-brk', st.brake ?? '-');    set('#t-s', st.s ?? '-');
  set('#t-lap', st.lap ?? '-');      set('#t-curve', st.curve_limit ?? '-');
  if (!cruiseTouched && st.cruise !== undefined) $('#cruise').value = st.cruise;
  $('#b-run').textContent = st.running ? '일시정지' : '주행 재개';

  const b = $('#badge');
  if (!st.ready){ b.className='badge off'; b.textContent='차량 상태 없음'; }
  else if (!st.rpc_ok){ b.className='badge off'; b.textContent='지령 실패'; }
  else if (d.dry){ b.className='badge dry'; b.textContent='DRY-RUN (모의 차량)'; }
  else { b.className='badge on'; b.textContent='주행 중'; }

  if (d.events && d.events.length && d.events[d.events.length-1].n !== lastLog){
    const host = $('#log'); host.innerHTML='';
    d.events.slice().reverse().forEach(e=>{
      const div = document.createElement('div');
      div.className = e.kind;
      div.textContent = `[${e.at}] ${e.text}`;
      host.append(div);
    });
    lastLog = d.events[d.events.length-1].n;
  }
  drawMap(st);
}

// ───────────────────────────────────────────── 시작
(async function(){
  SPEC = await (await fetch('/api/spec')).json();
  ROUTE = SPEC.route;
  $('#m-target').textContent = SPEC.target;
  $('#m-map').textContent = SPEC.map;
  $('#m-ego').textContent = SPEC.ego;
  $('#m-route').textContent =
    `${ROUTE.length} m · 링크 ${ROUTE.links}개` + (ROUTE.closed ? ' · 폐루프' : ' · 막다른 길');
  buildDisturbance(); buildFault(); buildPresets();

  $('#d-send').onclick = () => send('/api/disturbance', readDisturbance(), '#d-sent');
  $('#f-send').onclick = () => send('/api/fault', readFault(), '#f-sent');
  $('#f-clear').onclick = () => send('/api/fault',
      {type: $('#f-type').value, entries: []}, '#f-sent');
  $('#cruise').oninput = () => cruiseTouched = true;
  $('#b-cruise').onclick = async () => {
    await post('/api/drive', {cruise_kph: parseFloat($('#cruise').value)});
    cruiseTouched = false; refresh();
  };
  $('#b-run').onclick = async () => {
    await post('/api/drive', {toggle: true}); refresh();
  };
  $('#b-respawn').onclick = async () => { await post('/api/respawn', {}); refresh(); };

  refresh(); setInterval(refresh, 250);
})();
</script></body></html>
"""


class Lab:
    """UI 와 주행 스레드가 공유하는 상태."""

    def __init__(self, backend, route: dict, args):
        self.backend = backend
        self.driver: Driver | None = None      # 로그 콜백이 필요해 Lab 이 먼저 만들어진다
        self.route = route
        self.args = args
        self.events: deque = deque(maxlen=120)
        self.n = 0
        self.lock = threading.Lock()

    def log(self, kind: str, text: str) -> None:
        with self.lock:
            self.n += 1
            self.events.append({"n": self.n, "kind": kind,
                                "at": time.strftime("%H:%M:%S"), "text": text})
        print(f"    [{kind}] {text}", flush=True)

    def spec(self) -> dict:
        path: LoopPath = self.route["path"]
        out = spec_payload()
        out.update({
            "target": "dry-run (모의 차량)" if self.backend.dry else self.args.target,
            "map": self.args.map,
            "ego": self.args.ego,
            "route": {
                "length": round(path.length, 1),
                "closed": path.closed,
                "links": len(self.route["links"]),
                "points": path.as_list(),
                "spawn": [round(self.args.pos[0], 1), round(self.args.pos[1], 1)],
            },
        })
        return out

    def state(self) -> dict:
        with self.lock:
            events = list(self.events)
        return {"drive": self.driver.snapshot(), "events": events, "dry": self.backend.dry}


class Handler(BaseHTTPRequestHandler):
    server_version = "MoraiDisturbLab/1.0"
    lab: Lab = None            # main 에서 주입

    def log_message(self, fmt, *args):      # 폴링이 초당 4회라 접근 로그는 끈다
        pass

    def _json(self, obj, status: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _body(self) -> dict:
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(n).decode("utf-8")) if n else {}

    def do_GET(self):  # noqa: N802
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            return self.wfile.write(body)
        if path == "/api/spec":
            return self._json(self.lab.spec())
        if path == "/api/state":
            return self._json(self.lab.state())
        self._json({"error": "not found"}, 404)

    def do_POST(self):  # noqa: N802
        path = urlparse(self.path).path
        lab, drv = self.lab, self.lab.driver
        try:
            body = self._body()
            if path == "/api/disturbance":
                out = lab.backend.disturbance(body)
                p = out.get("payload") or {}
                lab.log("send", f"SetVehicleDisturbance  {p.get('situation')} "
                                f"{p.get('behavior')} duration={p.get('duration')} "
                                f"magnitude={p.get('magnitude')}")
                lab.log("ok" if out.get("ok") else "error",
                        "  → 수락됨" if out.get("ok") else f"  → 실패: {out.get('error')}")
                return self._json(out)

            if path == "/api/fault":
                out = lab.backend.fault(body)
                p = out.get("payload") or {}
                rows = p.get("control") or p.get("tire") or p.get("sensor") or []
                lab.log("send", f"SetVehicleFaultInjection  {p.get('type')} "
                                f"항목 {len(rows)}개"
                                + ("" if rows else " (비움 — 해제 시도)"))
                for r in rows:
                    lab.log("info", "    " + " · ".join(f"{k}={v}" for k, v in r.items()))
                lab.log("ok" if out.get("ok") else "error",
                        "  → 수락됨" if out.get("ok") else f"  → 실패: {out.get('error')}")
                return self._json(out)

            if path == "/api/drive":
                if body.get("toggle"):
                    drv.set_running(not drv.running)
                    lab.log("info", f"주행 {'재개' if drv.running else '일시정지'}")
                if body.get("cruise_kph") is not None:
                    drv.set_cruise(body["cruise_kph"])
                    lab.log("info", f"목표 속도 {drv.cruise:.0f} km/h")
                return self._json({"ok": True, "cruise": drv.cruise, "running": drv.running})

            if path == "/api/respawn":
                out = lab.backend.respawn(lab.args.pos, lab.args.rot)
                drv.reset_track()
                lab.log("ok" if out.get("ok") else "error",
                        "스폰 위치로 되돌림" if out.get("ok")
                        else f"되돌리기 실패: {out.get('error')}")
                return self._json(out)
        except Exception as exc:
            self.lab.log("error", f"{type(exc).__name__}: {exc}")
            return self._json({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, 400)
        self._json({"error": "not found"}, 404)


# ══════════════════════════════════════════════════════════════ 6. 실행
def phase_route(args) -> dict:
    S.step(f"MGeo 차로 기준선 생성  [{args.map}]")
    route = build_lane_loop(Path(args.mgeo_dir), args.map,
                            (args.pos[0], args.pos[1]), args.rot[2],
                            spacing=args.spacing)
    path: LoopPath = route["path"]
    S.info(f"스폰점에서 가장 가까운 링크 {route['start_link']} — 거리 {route['start_dist']:.2f} m")
    if route["reverse"]:
        S.warn(f"스폰 yaw {args.rot[2]:.3f}° 가 그 링크의 진행방향과 "
               f"{abs(route['start_dyaw']):.1f}° 어긋난다 — 링크를 역방향으로 이어 붙인다")
        S.info("  (KIAPI 시험장이라 대향 차량이 없다. 차가 바라보는 쪽이 곧 주행 방향이다)")
    S.info(f"링크 {len(route['links'])}개 · 총 {path.length:.1f} m · "
           f"이격 최대 {route['worst_gap']:.3f} m · "
           f"{'폐루프 (계속 순환)' if path.closed else '막다른 길 (끝에서 정지)'}")
    S.info(f"차로 {route['lanes']} · 링크 제한속도 {route['max_speed']} km/h")
    s0, lat0 = path.project_global(args.pos[0], args.pos[1])
    S.info(f"스폰 지점의 기준선 상 위치 s={s0:.2f} m · 횡편차 {lat0:+.2f} m")
    if abs(lat0) > 2.0:
        S.warn("스폰 지점이 차로 중심선에서 2 m 넘게 떨어져 있다. 좌표를 확인할 것")
    return route


def phase_start(sim: S.Sim, args) -> None:
    S.step(f"시뮬레이션 시작 — Ego 1대 생성  [{args.map}]")
    S.info(f"스폰 위치 ({args.pos[0]:.2f}, {args.pos[1]:.2f}, {args.pos[2]:.2f})  "
           f"자세 roll {args.rot[0]:+.3f}° pitch {args.rot[1]:+.3f}° yaw {args.rot[2]:.3f}°")
    S.info("센서는 붙이지 않는다")
    S.info(f"맵 로딩은 오래 걸린다. 최대 {args.start_timeout:.0f}초까지 기다린다")
    body = {
        "map_and_vehicle": {"map_name": args.map, "ego_vehicle_model": args.model},
        "ego_setting": {"ego_id": args.ego, "label": "EGO", "client_key": sim.key},
        "ego_transform": {"location": S.vec3(args.pos), "rotation": S.vec3(args.rot)},
        "mode": {"type": "SYNC_MODE_TYPE_UNSPECIFIED", "tick_period": 0},
        # 센서 구성 파일을 비워 둔다 — 이 실험실은 센서를 쓰지 않는다
        "simulation_settings": {"morai_scenario_filename": "", "sensor_setting_filename": ""},
        "client_key": sim.key,
    }
    try:
        sim.call(SIM + "Start", body, timeout=args.start_timeout)
    except S.SimError as exc:
        if "DEADLINE_EXCEEDED" not in str(exc):
            raise
        S.warn("Start 응답이 늦다. 로딩 중일 수 있으니 차량 등장 여부로 판정한다")


def phase_connect(sim: S.Sim, args) -> None:
    S.step(f"시뮬레이터 연결 — {args.target}")
    version = S.wait_ready(sim, args.connect_timeout)
    S.clear_line()
    S.info(f"시뮬레이터 버전 : {version}")
    maps = sim.soft(SIMULATOR + "GetAvailableMaps") or {}
    names = maps.get("values") or []
    if names and args.map not in names:
        S.warn(f"'{args.map}' 가 맵 목록에 없다. 그대로 시도한다. "
               f"사용 가능: {', '.join(names[:8])}")
    avail = sim.soft(SIMULATOR + "GetAvailableObject", {"vehicle": True}) or {}
    egos = avail.get("ego_vehicle") or []
    if egos and args.model not in egos:
        S.warn(f"차량 모델 '{args.model}' 가 ego_vehicle 목록에 없다. 그대로 시도한다. "
               f"사용 가능: {', '.join(egos[:8])}")


def phase_cleanup(sim: S.Sim, args) -> None:
    S.step("정리")
    if args.keep:
        S.info("--keep 이므로 차량과 시뮬레이션을 남긴다")
        return
    long = max(args.timeout, 60.0)
    sim.soft(ACTOR + "DestroyAllActors", {"value": sim.key}, timeout=long)
    S.info(f"client_key='{sim.key}' 로 만든 액터 제거")
    if not args.no_start:
        sim.soft(SIM + "Stop", {"value": sim.key}, timeout=long)
        S.info("시뮬레이션 종료")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_argument_group("접속")
    g.add_argument("--target", default="127.0.0.1:7789", help="MORAI SIM gRPC 주소")
    g.add_argument("--client-key", default="disturblab",
                   help="이 스크립트가 만든 액터를 구분하는 키. 팀원과 다르게 잡을 것")
    g.add_argument("--dry-run", action="store_true",
                   help="시뮬레이터에 붙지 않고 자전거 모델로 돈다. 경로와 UI 확인용")

    g = ap.add_argument_group("맵 · 차량")
    g.add_argument("--map", default="R_KR_PG_KIAPI", help="맵 이름")
    g.add_argument("--model", default="2021_Hyundai_GV70", help="Ego 차량 모델")
    g.add_argument("--ego", default="0", help="Ego id")
    g.add_argument("--pos", type=S.triple, default="927.59,-1029.25,0.5",
                   help="스폰 위치 X,Y,Z (m)")
    g.add_argument("--rot", type=S.triple, default="0.278,-0.277,132.767",
                   help="스폰 자세 ROLL,PITCH,YAW (deg)")
    g.add_argument("--mgeo-dir", default=str(mgeo_path.DEFAULT_MGEO),
                   help="MGeoData 루트")

    g = ap.add_argument_group("주행")
    g.add_argument("--speed", type=float, default=40.0, help="목표 속도 (km/h)")
    g.add_argument("--rate", type=float, default=20.0, help="제어 주기 (Hz)")
    g.add_argument("--lookahead", type=float, default=6.0, help="전방주시거리 하한 (m)")
    g.add_argument("--lookahead-k", type=float, default=0.7,
                   help="속도(m/s) 당 전방주시거리 증가분 (m)")
    g.add_argument("--a-lat", type=float, default=2.5,
                   help="코너 허용 횡가속도 (m/s^2). 목표속도를 sqrt(a_lat/곡률) 로 깎는다")
    g.add_argument("--curve-preview", type=float, default=25.0,
                   help="곡률을 미리 보는 거리 (m)")
    g.add_argument("--kp-speed", type=float, default=0.25, help="속도 오차 비례 게인")
    g.add_argument("--ki-speed", type=float, default=0.08, help="속도 오차 적분 게인")
    g.add_argument("--spacing", type=float, default=0.5, help="기준선 재샘플 간격 (m)")

    g = ap.add_argument_group("UI")
    g.add_argument("--host", default="127.0.0.1", help="UI 바인드 주소")
    g.add_argument("--port", type=int, default=8810, help="UI 포트")
    g.add_argument("--no-browser", action="store_true", help="브라우저 자동 실행 안 함")

    g = ap.add_argument_group("타임아웃 · 정리")
    g.add_argument("--timeout", type=float, default=10.0, help="일반 RPC 타임아웃 (s)")
    g.add_argument("--connect-timeout", type=float, default=120.0, help="연결 대기 (s)")
    g.add_argument("--start-timeout", type=float, default=300.0, help="맵 로딩 대기 (s)")
    g.add_argument("--no-start", action="store_true",
                   help="Simulation/Start 를 건너뛰고 이미 실행 중인 시뮬에 붙는다")
    g.add_argument("--keep", action="store_true", help="끝나도 차량·시뮬을 지우지 않는다")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    route = phase_route(args)

    sim = None
    if args.dry_run:
        S.step("DRY-RUN — 시뮬레이터에 붙지 않는다")
        S.warn("자전거 모델이 차량을 대신한다. 교란에 대한 반응은 '그럴듯한 흉내'일 뿐이고 "
               "MORAI 의 실제 처리와 다르다")
        backend = DryBackend(args.ego, args.pos, args.rot)
        spec = {"wheel_base": 2.875, "max_steer": 0.6}
    else:
        sim = S.Sim(args.target, args.client_key, args.timeout)
        phase_connect(sim, args)
        if args.no_start:
            S.step("--no-start — 이미 실행 중인 시뮬레이션에 붙는다")
        else:
            phase_start(sim, args)
        S.wait_for(sim, args.ego, "Ego", limit=args.start_timeout)
        S.step("차량 활성화")
        S.info("제어 모드는 건드리지 않는다 (AUTO_MODE 는 ControlVehicle 을 무시한다)")
        S.activate(sim, args.ego, ai=False)
        S.info("일시정지 해제 · 물리 켬 · 내장 AI 끔 · 기어 D")
        spec = S.vehicle_spec(sim, args.ego)
        S.info(f"축거 {spec['wheel_base']:.3f} m · 최대조향 "
               f"{math.degrees(spec['max_steer']):.1f}°")
        backend = GrpcBackend(sim, args.ego, args.timeout)

    lab = Lab(backend, route, args)
    lab.driver = Driver(backend, route, args, spec, lab.log)
    driver = lab.driver
    Handler.lab = lab

    driver.start()
    lab.log("info", f"주행 시작 — 목표 {args.speed:.0f} km/h · {args.rate:.0f} Hz · "
                    f"기준선 {route['path'].length:.0f} m"
                    + (" (폐루프)" if route["path"].closed else ""))

    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    url = f"http://{args.host}:{args.port}/"
    S.step(f"웹 UI  {url}")
    S.info("브라우저에서 외란·고장을 보내고 왼쪽 텔레메트리로 반응을 본다")
    S.info("종료: Ctrl+C")
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print()
    finally:
        driver.stop_flag.set()
        driver.join(timeout=2.0)
        httpd.server_close()
        if sim is not None:
            try:
                phase_cleanup(sim, args)
            finally:
                sim.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
