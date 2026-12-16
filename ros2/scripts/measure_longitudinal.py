# -*- coding: utf-8 -*-
"""종방향 차량 모델을 실측한다 — 계단 입력 개루프. 시뮬레이터가 떠 있어야 한다.

S15P21A205-242.

    python3 ros2/scripts/measure_longitudinal.py                  # SUSPECT(1)
    python3 ros2/scripts/measure_longitudinal.py --actor 0        # PATROL 도 같은 틀로
    python3 ros2/scripts/measure_longitudinal.py --fit <samples.csv>   # 적합만 다시

## 왜 재는가

참값 AD 의 종방향 제어는 **차량 모델의 역**이다 (`control/pid.py` 의 feedforward).
그 계수는 **2017_Kia_Sorento** 주행 기록으로 맞춘 것인데, SUSPECT 는 **G80**,
PATROL 은 GV70 다 (`sim/world.py` 의 `vehicle_spec` 실측). 모델이 틀리면
feedforward 가 스로틀을 덜 넣고, 그 몫은 p_gain 0.075 의 오차로만 메워진다 —
스로틀이 0.1 모자라면 1.33 m/s(4.8 km/h)에서 힘이 균형을 이루고 **거기서 굳는다.**
적분은 못 메운다: 오차가 integral_band(1.0 m/s) 밖이면 적분이 멈추고, 그 안이어도
i_gain 0.0001 은 30 초 주행에서 스로틀 0.003 을 만든다.

`check_speed_reach.py` 는 정착 속도 두 점에서 **저항만** 되푼다. 스로틀 이득이
틀려 있으면 그 오차가 저항항으로 흡수되어 다른 속도에서 다시 어긋난다
(2026-09-24 실측: 40·50 km/h 두 점 적합이 drag_per_speed 를 0.05 -> 0.0098 로
끌어내렸다 — 상수항이 아니라 **이득** 오차의 서명이다). 그래서 여기서는 제어기를
빼고 계단 입력을 넣어 네 계수를 한 번에 푼다.

    dv/dt = k_t x throttle - k_b x brake - drag_per_speed x v - drag_constant

지령이 속도와 무관해야(계단) 네 항이 갈린다. 폐루프 주행 기록으로는 지령이 속도의
함수라 이득과 저항이 섞여 갈리지 않는다 — 그것이 이 스크립트가 따로 있는 이유다.

## 어떻게 재는가

**가로는 참값 AD 것을 그대로 쓴다** (PathManager + PurePursuit + 조향 변화율 상한).
세로만 개루프다. "제어기가 그렇게 시킨 것"과 "차가 그렇게 반응한 것"을 가르려는
것이므로 가로까지 새로 만들면 안 된다 (`check_steer_response.py` 와 같은 이유).

한 계단마다 출발점으로 되돌려 놓고(SetTransform) 같은 구간을 달린다. 진입 속도까지는
일정 스로틀(`SPIN_THROTTLE`)로 올리고 **그 구간은 표본에 넣지 않는다.** 계단은 속도
상한에 닿거나 남은 거리가 모자라면 끊고, 끝나면 제동으로 세운다.

재고 나면 차를 **원래 있던 자리로 되돌려 놓는다.** 남의 시나리오 배치를 망가뜨린 채
끝나면 다음 사람이 영문을 모른다.
"""
from __future__ import annotations

import argparse
import csv
import io
import json
import math
import os
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(REPO, "ros2", "eagleeye_scenario"))
sys.path.insert(0, HERE)

import numpy as np                                             # noqa: E402

from eagleeye_scenario.ad import (PathManager, Point, PurePursuit,   # noqa: E402
                                 SteeringRateLimiter, VehicleState)
from eagleeye_scenario.ad.driver import ad_config                    # noqa: E402
from eagleeye_scenario.mgeo.graph import (LinkGraph, cumulative_length,  # noqa: E402
                                          heading_at)
from eagleeye_scenario.sim import world as W                         # noqa: E402
from eagleeye_scenario.sim.client import (SimClient, SimError,       # noqa: E402
                                          speed_kmh, xy_of, yaw_of, z_of)

RUNS = os.environ.get("MORAI_RUN_DIR") or os.path.join(REPO, "ros2", "runs")

# 재는 구간. KIAPI 에서 가장 긴 직선 링크다 (`A219AR140089`, 902 m · 방위변화 0.2도).
#   400 m 짜리 수집 구간(`runs/*-batch-straight`)으로는 모자랐다 — 계단을 넣기 전에
#   운용 속도까지 올리는 데만 100 m 넘게 쓰고, 0.5 스로틀이 48.8 km/h 에서 거리
#   부족으로 끊겼다 (2026-09-24 1차 측정).
DEFAULT_MAP = "R_KR_PG_KIAPI"
DEFAULT_START = (137.6, -150.3)
DEFAULT_GOAL = (742.9, -819.3)

# 넣을 계단 — (스로틀, 제동, 진입 속도 km/h).
#
# **운용 구간에서 재야 한다.** 스로틀 -> 가속의 관계가 전 구간에서 선형이 아니다
# (2026-09-24 실측: 0.15~0.50 사이 기울기 1.7, 0.50~0.90 사이 3.9 m/s^2). 정지에서
# 출발만 시키면 표본이 저속·저스로틀에 몰려 **거기서만 맞는 직선**이 나온다.
# feedforward 가 실제로 서 있는 자리는 40~60 km/h 를 유지하는 스로틀 0.35~0.55 다.
#
# 같은 스로틀을 서로 다른 진입 속도에서 넣는 이유는 속도와 스로틀을 떼어 놓기
# 위해서다. 정지 출발만 모으면 큰 스로틀일수록 큰 속도에서만 표본이 생겨 이득과
# 저항이 갈리지 않는다.
STEPS = (
    (0.30, 0.0, 20.0), (0.30, 0.0, 50.0),
    (0.40, 0.0, 20.0), (0.40, 0.0, 50.0),
    (0.50, 0.0, 25.0), (0.50, 0.0, 55.0),
    (0.70, 0.0, 55.0), (1.00, 0.0, 60.0),
    (0.0, 0.10, 55.0), (0.0, 0.20, 55.0), (0.0, 0.30, 55.0),
)

# 재는 동안 걸어 두는 동역학 속도 상한 [km/h]. 끝나면 해제한다.
#
# **`speed_limiter: False` 는 "무제한" 이 아니다** (2026-09-24 실측). 아무것도 걸지
# 않은 SUSPECT 는 스로틀 0.5 · 0.7 · 1.0 셋 다 48.8~49.0 km/h 에서 멎었다 — 가속은
# 스로틀에 따라 붙는데(0 -> 40 km/h 가 29.1 s · 10.8 s · 7.2 s) 천장만 같았다.
# 같은 차에 120 km/h 를 **명시해서 걸면** 75 km/h(이 스크립트의 안전 상한)까지 올라간다.
# 링크 제한속도 때문도 아니다 — 이 구간 링크는 전부 60 으로 적혀 있다.
#
# 천장 밑에서 재면 시뮬레이터가 그 부근에서 가속을 눌러 **저항이 과대추정된다.**
# 1차·2차 측정이 그랬다 (drag_per_speed 0.069~0.095).
MEASURE_LIMIT_KMH = 120.0
BRAKE_STOP_KMH = 15.0           # 이 밑에서는 정지 거동이 섞이므로 끊는다

RATE_HZ = 30.0
SPIN_THROTTLE = 1.0             # 진입 속도까지 올릴 때 넣는 스로틀 (표본에서 뺀다)
SPIN_LIMIT_S = 60.0             # 위 실측(0 -> 50 km/h 에 30 초)의 두 배를 준다
SPEED_CAP_KMH = 75.0            # 이 위로는 안 올린다 (남은 거리와 안전)
END_MARGIN_M = 40.0             # 경로 끝에서 이만큼 남으면 계단을 끊는다
STEP_LIMIT_S = 12.0
SETTLE_S = 0.5                  # 계단 직후 이만큼은 표본에서 뺀다 (지령 반영 지연)
FIT_MIN_KMH = 18.0              # 이 밑은 적합에서 뺀다 (스로틀 지도가 휘는 구간)
# 적합은 30 Hz 표본을 이만큼씩 묶어 그 구간의 기울기로 쓴다.
#   속도를 매 표본 차분하면 잡음이 신호를 덮는다 (1차 측정 rms 0.37 m/s^2 —
#   재는 가속도 자체가 0.2~0.3 이다). 2 초 회귀로 잡으면 rms 가 0.37 -> 0.14 로 준다.
#   계수는 1~3 초 사이에서 움직이지 않는다 — 줄어든 것은 잡음뿐이다.
BLOCK_S = 2.0
PLACE_SETTLE_S = 2.0            # 옮긴 뒤 물리가 가라앉기를 기다린다

# 예측 대조에 쓰는 설정 속도
CHECK_KMH = (40.0, 50.0, 60.0)

SAMPLE_COLUMNS = ("step", "t", "throttle", "brake", "v_mps", "sim_ax", "s_m", "steer_rad")


# ── 주행선 ─────────────────────────────────────────────────
class Straight:
    """계단을 넣을 구간 하나. 경로점 · 누적거리 · 시작 자세."""

    def __init__(self, map_name, start_xy, goal_xy, spacing=0.5):
        graph = LinkGraph(map_name)
        route = graph.route_between(start_xy, goal_xy, point_spacing=spacing)
        points = route["points"] if isinstance(route, dict) else route
        self.points = [(float(p[0]), float(p[1])) for p in points]
        if len(self.points) < 20:
            raise SimError("경로점이 %d 개뿐이다. 더 긴 구간을 줄 것" % len(self.points))
        self.cum = cumulative_length(self.points)
        self.map_name = map_name
        self.heading0 = heading_at(self.points, 0)

    @property
    def length(self):
        return self.cum[-1]


# ── 계단 한 번 ─────────────────────────────────────────────
class Prober:
    """차 한 대에 계단을 넣고 응답을 모은다. 가로는 참값 AD 가 잡는다."""

    def __init__(self, sim, vid, straight, ground_z, log=print):
        self.sim = sim
        self.vid = str(vid)
        self.line = straight
        # 지면 고도. **차가 지금 있는 높이를 쓴다** — 링크 점의 z 를 뒤지는 것보다
        # 믿을 만하고, 실행기도 같은 자리에서 같은 값을 쓴다 (`runtime/runner.py`).
        self.ground_z = ground_z
        self.log = log
        self.samples = []

        config = ad_config()
        common = config["common"]
        self.path_manager = PathManager(
            [Point(x, y) for x, y in straight.points], False,
            int(config["map"]["local_path_size"]))
        # 속도 프로파일은 쓰지 않지만(세로가 개루프다) PathManager 가 들고 있어야
        # get_local_path 가 돈다. 그 값은 여기 결과에 영향을 주지 않는다.
        self.path_manager.set_velocity_profile(
            config["planning"]["velocity_profile"]["max_velocity"],
            config["planning"]["velocity_profile"]["road_friction"],
            min(25, len(straight.points) // 2))
        self.pure_pursuit = PurePursuit(
            wheelbase=common["wheelbase"], **config["control"]["pure_pursuit"])
        steering = config["control"].get("steering") or {}
        self.steering_filter = SteeringRateLimiter(
            steering.get("max_rate"), math.radians(common["max_steering"]),
            1.0 / float(common["sampling_rate"]))

    # ── 시뮬레이터 ────────────────────────────────────────
    def state(self):
        st = self.sim.states(timeout=1.0).get(self.vid)
        if st is None:
            raise SimError("차량 %s 가 상태 목록에 없다" % self.vid)
        return st

    def steer_for(self, st):
        """참값 AD 와 같은 가로 제어. 세로만 우리가 정한다."""
        x, y = xy_of(st)
        vehicle = VehicleState(x, y, math.radians(yaw_of(st)), speed_kmh(st) / 3.6)
        local_path, _ = self.path_manager.get_local_path(vehicle)
        if self.path_manager.reacquired:
            self.steering_filter.reset()
        self.pure_pursuit.path = local_path
        self.pure_pursuit.vehicle_state = vehicle
        return self.steering_filter.update(self.pure_pursuit.calculate_steering_angle())

    def s_of(self):
        wp = self.path_manager.current_waypoint
        return 0.0 if wp is None else self.line.cum[min(wp, len(self.line.cum) - 1)]

    def reset_to_start(self):
        """출발점으로 되돌리고 멈춰 설 때까지 붙잡는다."""
        W.control(self.sim, self.vid, throttle=0.0, brake=1.0, steer_rad=0.0)
        time.sleep(0.5)
        W.place(self.sim, self.vid,
                (self.line.points[0][0], self.line.points[0][1], self.ground_z),
                self.line.heading0)
        W.activate(self.sim, self.vid)
        # 옮긴 직후에는 물리가 한 번 튄다. 붙잡은 채로 가라앉기를 기다린다.
        settle = time.time() + PLACE_SETTLE_S
        deadline = time.time() + 10.0
        while time.time() < deadline:
            W.control(self.sim, self.vid, throttle=0.0, brake=1.0, steer_rad=0.0)
            time.sleep(1.0 / RATE_HZ)
            if time.time() > settle and speed_kmh(self.state()) < 0.5:
                break
        self.path_manager.current_waypoint = None

    def spin_to(self, target_kmh, limit=SPIN_LIMIT_S):
        """계단을 넣기 전 진입 속도까지 올린다. 표본에 넣지 않는다.

        **일정 스로틀로 올린다.** 처음에는 오차 비례로 올렸는데, 그 게이트가 바로
        지금 고치려는 미달을 그대로 겪었다 — 이득이 모자라 50 km/h 에 닿지 못하고
        제동 계단이 통째로 빠졌다 (2026-09-24 1차 측정). 여기서 필요한 것은 정확한
        속도가 아니라 '그 속도를 지나가는 것' 이다.
        """
        deadline = time.time() + limit
        period = 1.0 / RATE_HZ
        while time.time() < deadline:
            now = time.monotonic()
            st = self.state()
            if speed_kmh(st) >= target_kmh:
                return True
            steer = self.steer_for(st)
            if self.line.length - self.s_of() < END_MARGIN_M:
                return False
            W.control(self.sim, self.vid, throttle=SPIN_THROTTLE, brake=0.0,
                      steer_rad=steer)
            sleep = period - (time.monotonic() - now)
            if sleep > 0:
                time.sleep(sleep)
        return False

    def step(self, label, throttle=0.0, brake=0.0, entry_kmh=0.0,
             stop_kmh=BRAKE_STOP_KMH, cap_kmh=SPEED_CAP_KMH):
        """계단 하나를 넣고 응답을 모은다. 모은 표본 수를 돌려준다."""
        self.reset_to_start()
        if entry_kmh > 0 and not self.spin_to(entry_kmh):
            self.log("  %s — 진입 속도 %.0f km/h 에 닿지 못했다. 건너뛴다"
                     % (label, entry_kmh))
            return 0
        self.log("  %s — 스로틀 %.2f · 제동 %.2f" % (label, throttle, brake))

        period = 1.0 / RATE_HZ
        t0 = time.monotonic()
        taken = 0
        while True:
            now = time.monotonic()
            t = now - t0
            st = self.state()
            kmh = speed_kmh(st)
            s = self.s_of()
            steer = self.steer_for(st)
            W.control(self.sim, self.vid, throttle=throttle, brake=brake,
                      steer_rad=steer)
            acc = st.get("acceleration") or {}
            self.samples.append({
                "step": label, "t": round(t, 4), "throttle": throttle,
                "brake": brake, "v_mps": round(kmh / 3.6, 4),
                "sim_ax": round(float(acc.get("x", 0.0)), 4),
                "s_m": round(s, 2), "steer_rad": round(steer, 4),
            })
            taken += 1

            if t > STEP_LIMIT_S:
                break
            if self.line.length - s < END_MARGIN_M:
                self.log("    남은 거리가 모자라 끊는다 (%.0f m · %.1f km/h)" % (s, kmh))
                break
            if brake > 0 and kmh <= stop_kmh:
                break
            if brake == 0 and kmh >= cap_kmh:
                self.log("    속도 상한 %.0f km/h 에 닿았다" % cap_kmh)
                break
            sleep = period - (time.monotonic() - now)
            if sleep > 0:
                time.sleep(sleep)

        W.control(self.sim, self.vid, throttle=0.0, brake=1.0, steer_rad=0.0)
        return taken


# ── 적합 ───────────────────────────────────────────────────
def blocks(rows):
    """한 계단의 표본을 `BLOCK_S` 씩 묶어 (스로틀, 제동, 속도, 가속도)로.

    가속도는 그 토막 안에서 속도를 시간에 회귀한 기울기다. 토막을 겹치지 않게
    자르므로 표본끼리 상관이 생기지 않는다 — 겹쳐 잡으면 잡음이 줄어든 것처럼
    보이지만 R^2 와 신뢰구간이 부풀려진다.
    """
    rows = sorted(rows, key=lambda r: r["t"])
    t = np.array([float(r["t"]) for r in rows])
    v = np.array([float(r["v_mps"]) for r in rows])
    u = np.array([float(r["throttle"]) for r in rows])
    b = np.array([float(r["brake"]) for r in rows])
    keep = (t > SETTLE_S) & (v > FIT_MIN_KMH / 3.6)
    t, v, u, b = t[keep], v[keep], u[keep], b[keep]
    out = []
    if len(t) < 4:
        return out
    edge = t[0]
    while edge < t[-1]:
        m = (t >= edge) & (t < edge + BLOCK_S)
        edge += BLOCK_S
        if m.sum() < 4:
            continue
        tt, vv = t[m], v[m]
        slope = np.polyfit(tt - tt.mean(), vv, 1)[0]
        out.append((u[m].mean(), b[m].mean(), vv.mean(), slope))
    return out


def fit(samples):
    """dv/dt = k_t x u - k_b x b - r_v x v - r_c 를 최소자승으로 푼다.

    **지령 반영 지연은 여기서 재지 않는다.** 계단이 서 있는 동안은 지령이 상수라
    지연이 응답에 나타나지 않는다 — 지연이 보이는 곳은 계단이 바뀌는 순간뿐인데,
    그 구간(`SETTLE_S`)은 어차피 표본에서 뺀다. 지연까지 재려면 계단을 촘촘히
    흔들어야 하고, 그러면 이 네 계수가 도로 섞인다. 여기서 필요한 것은 정상상태를
    지배하는 네 계수다.
    """
    by_step = {}
    for row in samples:
        by_step.setdefault(row["step"], []).append(row)

    rows = []
    for step_rows in by_step.values():
        rows.extend(blocks(step_rows))
    if len(rows) < 8:
        raise SimError("적합에 쓸 표본이 %d 개뿐이다" % len(rows))

    X = np.array([[u, -b, -v, -1.0] for u, b, v, _ in rows])
    y = np.array([a for _, _, _, a in rows])
    coef, _, _, _ = np.linalg.lstsq(X, y, rcond=None)
    resid = y - X @ coef
    sse = float((resid ** 2).sum())
    return {"n": int(len(y)), "sse": sse,
            "r2": float(1 - sse / ((y - y.mean()) ** 2).sum()),
            "rms": float(np.sqrt(sse / len(y))),
            "k_throttle": float(coef[0]), "k_brake": float(coef[1]),
            "drag_per_speed": float(coef[2]), "drag_constant": float(coef[3])}


def steps_table(samples, model=None):
    """계단마다 무엇을 봤는지. 적합을 믿기 전에 눈으로 확인할 자리.

    모델을 같이 주면 계단마다 **예측과의 차이**를 보여 준다. 스로틀 지도가 휘어
    있으므로(머리말) 한 직선이 모든 계단을 설명하지는 못한다 — 어느 계단에서
    얼마나 벗어나는지가 그 직선을 어디까지 믿을지를 정한다.
    """
    by_step = {}
    for row in samples:
        by_step.setdefault(row["step"], []).append(row)
    print()
    print("계단별 응답 (적합에 쓴 구간만: %.0f km/h 이상 · %.1f 초 토막)"
          % (FIT_MIN_KMH, BLOCK_S))
    print("    계단          토막   속도 [km/h]      평균 dv/dt      모델과 차이")
    for label in sorted(by_step):
        rows = blocks(by_step[label])
        if not rows:
            print("    %-12s    0   (적합 구간 표본 없음)" % label)
            continue
        u = np.array([r[0] for r in rows])
        b = np.array([r[1] for r in rows])
        v = np.array([r[2] for r in rows])
        a = np.array([r[3] for r in rows])
        gap = ""
        if model is not None:
            pred = (model["k_throttle"] * u - model["k_brake"] * b
                    - model["drag_per_speed"] * v - model["drag_constant"])
            gap = "   %+.3f" % (a - pred).mean()
        print("    %-12s %4d   %5.1f -> %5.1f     %+.3f m/s^2%s"
              % (label, len(rows), v[0] * 3.6, v[-1] * 3.6, a.mean(), gap))


def plateau(vt_kmh, pid, model):
    """그 설정으로 달리면 어디에 정착하는지. 제어기와 차량 모델을 함께 푼다.

    등속에서는 미분항이 0 이고, 오차가 integral_band 밖이면 적분도 멈춘다.
    i_gain 0.0001 은 밴드 안이어도 한 주행에서 의미가 없다 (스로틀 0.1 을 만들려면
    적분값 1000 — 오차 0.5 m/s 로 2000 초). 그래서 남는 것은 P 와 feedforward 뿐이다.

        k_t x [p (v_t - v) + tpa (dps v_t + dc)] = r_v v + r_c
    """
    vt = vt_kmh / 3.6
    ff = pid["throttle_per_accel"] * (pid["drag_per_speed"] * vt + pid["drag_constant"])
    num = model["k_throttle"] * (pid["p_gain"] * vt + ff) - model["drag_constant"]
    den = model["drag_per_speed"] + model["k_throttle"] * pid["p_gain"]
    return max(0.0, num / den) * 3.6


def report(model, pid):
    print()
    print("되푼 차량 모델 (표본 %d · R^2 %.3f · rms %.3f m/s^2)"
          % (model["n"], model["r2"], model["rms"]))
    print("    dv/dt = %.3f x throttle - %.3f x brake - %.4f x v - %.4f"
          % (model["k_throttle"], model["k_brake"],
             model["drag_per_speed"], model["drag_constant"]))
    print()
    print("참값 AD 설정으로 (`control/pid.py` 는 이 모델의 역이다)")
    print("    throttle_per_accel  %.4f  (지금 %.4f)"
          % (1.0 / model["k_throttle"], pid["throttle_per_accel"]))
    print("    brake_per_decel     %.4f  (지금 %.4f)"
          % (1.0 / model["k_brake"], pid["brake_per_decel"]))
    print("    drag_per_speed      %.4f  (지금 %.4f)"
          % (model["drag_per_speed"], pid["drag_per_speed"]))
    print("    drag_constant       %.4f  (지금 %.4f)"
          % (model["drag_constant"], pid["drag_constant"]))

    fixed = dict(pid, throttle_per_accel=1.0 / model["k_throttle"],
                 brake_per_decel=1.0 / model["k_brake"],
                 drag_per_speed=model["drag_per_speed"],
                 drag_constant=model["drag_constant"])
    print()
    print("이 모델 위에서 예측한 정착 속도 [km/h]")
    print("    설정      지금 설정으로   고친 값으로")
    for kmh in CHECK_KMH:
        print("    %5.1f     %8.1f       %8.1f"
              % (kmh, plateau(kmh, pid, model), plateau(kmh, fixed, model)))
    print()
    print("`ad/driver.py` 의 SCENARIO_OVERRIDES 에 얹을 값")
    print()
    print("    'control': {'pid': {'throttle_per_accel': %.4f," % (1.0 / model["k_throttle"]))
    print("                        'brake_per_decel': %.4f," % (1.0 / model["k_brake"]))
    print("                        'drag_per_speed': %.4f," % model["drag_per_speed"])
    print("                        'drag_constant': %.4f}}," % model["drag_constant"])
    print()
    print("**넣고 같은 구간을 다시 달려 `check_speed_reach.py` 를 돌릴 것.**")
    return fixed


# ── 입출력 ─────────────────────────────────────────────────
def save(samples, model, meta):
    stamp = time.strftime("%Y%m%d-%H%M%S")
    out = os.path.join(RUNS, "%s-longitudinal" % stamp)
    os.makedirs(out, exist_ok=True)
    with io.open(os.path.join(out, "samples.csv"), "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=SAMPLE_COLUMNS)
        writer.writeheader()
        writer.writerows(samples)
    with io.open(os.path.join(out, "fit.json"), "w", encoding="utf-8") as f:
        f.write(json.dumps(dict(meta, model=model), ensure_ascii=False, indent=2))
    return out


def load(path):
    with io.open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        for key in ("t", "throttle", "brake", "v_mps", "sim_ax", "s_m", "steer_rad"):
            if row.get(key) not in (None, ""):
                row[key] = float(row[key])
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description="종방향 차량 모델 실측")
    ap.add_argument("--actor", default="1", help="잴 차량 id (1 = SUSPECT, 0 = PATROL)")
    ap.add_argument("--map", default=DEFAULT_MAP)
    ap.add_argument("--start", default=None, help="x,y — 구간 시작")
    ap.add_argument("--goal", default=None, help="x,y — 구간 끝")
    ap.add_argument("--target", default=None, help="gRPC 주소 (기본: 자동 탐색)")
    ap.add_argument("--fit", nargs="+", default=None,
                    help="이미 잰 samples.csv 로 적합만 다시 (여러 개를 함께 적합한다)")
    args = ap.parse_args(argv)

    pid = ad_config()["control"]["pid"]
    if args.fit:
        samples = []
        for path in args.fit:
            samples.extend(load(path))
        steps_table(samples, fit(samples))
        report(fit(samples), pid)
        return 0

    def xy(text, fallback):
        if not text:
            return fallback
        a, b = text.split(",")
        return (float(a), float(b))

    line = Straight(args.map, xy(args.start, DEFAULT_START), xy(args.goal, DEFAULT_GOAL))
    print("구간 %s — 경로점 %d 개 · %.0f m" % (args.map, len(line.points), line.length))

    sim = SimClient(target=args.target)
    if not sim.ping():
        print("시뮬레이터에 닿지 못했다 (%s)" % sim.target)
        return 1
    states = sim.states()
    if str(args.actor) not in states:
        print("차량 %s 가 없다. 시뮬레이터에 떠 있는 것: %s"
              % (args.actor, " · ".join(sorted(states)) or "(없음)"))
        return 1
    W.resume(sim)
    W.activate(sim, args.actor)
    if not W.set_speed_limit(sim, args.actor, MEASURE_LIMIT_KMH):
        print("동역학 속도 상한을 걸지 못했다. 49 km/h 부근에서 천장에 막힌다"
              " (위 MEASURE_LIMIT_KMH 주석)")
    spec = W.vehicle_spec(sim, args.actor) or {}
    ground = z_of(states[str(args.actor)])
    print("차량 %s — 제원 %s · 지면 z %.2f"
          % (args.actor, json.dumps(spec, ensure_ascii=False), ground))

    # 재기 전 자리를 기억해 둔다. 끝나면 되돌려 놓는다 — 남의 시나리오 배치를
    # 망가뜨린 채 끝나지 않게.
    home_xy = xy_of(states[str(args.actor)])
    home_yaw = yaw_of(states[str(args.actor)])

    prober = Prober(sim, args.actor, line, ground)
    try:
        for throttle, brake, entry in STEPS:
            label = ("thr%.2f@%.0f" % (throttle, entry) if brake == 0
                     else "brk%.2f@%.0f" % (brake, entry))
            prober.step(label, throttle=throttle, brake=brake, entry_kmh=entry)
    except KeyboardInterrupt:
        print("\n끊겼다. 지금까지 모은 것으로 적합한다")
    finally:
        W.control(sim, args.actor, throttle=0.0, brake=1.0, steer_rad=0.0)
        time.sleep(0.5)
        W.place(sim, args.actor, (home_xy[0], home_xy[1], ground), home_yaw)
        W.release(sim, args.actor)
        W.set_speed_limit(sim, args.actor, None)
        print("차량을 원래 자리로 되돌리고 속도 상한을 해제했다 (%.1f, %.1f)" % home_xy)

    model = fit(prober.samples)
    steps_table(prober.samples, model)
    out = save(prober.samples, model, {
        "measured_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "actor": str(args.actor), "map": args.map,
        "vehicle_spec": spec, "rate_hz": RATE_HZ,
        "steps": [{"throttle": u, "brake": b, "entry_kmh": e} for u, b, e in STEPS],
        "route": {"start": list(xy(args.start, DEFAULT_START)),
                  "goal": list(xy(args.goal, DEFAULT_GOAL)),
                  "length_m": round(line.length, 1)},
        "pid_at_measure": pid,
    })
    report(model, pid)
    print("기록 %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
