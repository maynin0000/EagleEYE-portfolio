#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""속도 프로파일의 감속 한계가 맞게 걸리는지 확인한다. 시뮬레이터 없이 돈다.

S15P21A205-124. 회전 바로 앞까지 최고속도를 유지하다 절벽처럼 떨어지던 것을
뒤→앞 감속 한계로 고쳤다. 여기서 확인하는 것:

    제약      모든 인접 점에서 v_i^2 <= v_{i+1}^2 + 2 a ds (순환로는 이음매 포함)
    낮추기만  곡률 제한보다 빨라진 점이 없다
    ROUTE_B   회전 앞에서 미리 줄어든다 (2026-09-15 사전 계산값과 맞는가)
    ROUTE_A   검증된 주행이 사실상 그대로다 (이론 한 바퀴 시간 변화 2% 이내)

Config 가 싱글턴이라 경로마다 하위 프로세스를 띄운다.

    python3 ros2/scripts/check_velocity_profile.py
"""
import json
import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
ROUTE_B = os.path.join(REPO, "ros2", "scenarios", "route_b.json")

PROBE = r"""
import json, math, sys
sys.path.insert(0, %r)
from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving
from morai_standard.autonomous_driving.config.config import Config
d = AutonomousDriving()
pm = d.path_manager
c = Config()
vp = c["planning"]["velocity_profile"]
maxv = vp["max_velocity"] / 3.6
raw = [pm._curvature_velocity(i, vp["window_size"], maxv, vp["road_friction"])
       for i in range(len(pm.path))]
prof = pm.velocity_profile
n = len(prof)
# 같은 규칙을 여기서 따로 계산해 구현과 비교한다 (두 경로 모두 순환로라 곡률 제한이 출발값)
ref = list(raw)
for _ in range(2 if pm.is_closed_path else 1):
    for i in range(n - 1, -1, -1):
        j = i + 1
        if j == n:
            if not pm.is_closed_path:
                continue
            j = 0
        a, b = pm.path[i], pm.path[j]
        ref[i] = min(ref[i], math.sqrt(ref[j] ** 2 + 2 * pm.DECEL_LIMIT * math.hypot(b.x - a.x, b.y - a.y)))
seg = []
worst = 0.0
for i in range(n):
    j = (i + 1) %% n
    a, b = pm.path[i], pm.path[j]
    ds = math.hypot(b.x - a.x, b.y - a.y)
    seg.append(ds)
    if j == 0 and not pm.is_closed_path:
        continue
    worst = max(worst, prof[i] ** 2 - prof[j] ** 2 - 2 * pm.DECEL_LIMIT * ds)
faster = sum(1 for p, r in zip(prof, raw) if p > r + 1e-9)
t_raw = sum(s / max(r, 0.5) for r, s in zip(raw, seg))
t_new = sum(s / max(p, 0.5) for p, s in zip(prof, seg))
print(json.dumps({
    "route": c.config_source["route"], "points": n, "closed": pm.is_closed_path,
    "decel": pm.DECEL_LIMIT, "worst_violation": worst, "faster_than_raw": faster,
    "ref_diff": max(abs(p - q) for p, q in zip(prof, ref)),
    "changed": sum(1 for p, r in zip(prof, raw) if p < r - 0.05),
    "t_raw": t_raw, "t_new": t_new,
    "kmh": {str(i): [round(raw[i] * 3.6, 1), round(prof[i] * 3.6, 1)]
            for i in (1440, 1464, 1488, 1512, 1524, 1536, 0, 11) if i < n},
    "min_raw_kmh": round(min(raw) * 3.6, 1), "min_new_kmh": round(min(prof) * 3.6, 1),
}))
""" % PACKAGE

failures = []


def probe(scenario):
    env = dict(os.environ)
    env.pop("MORAI_CONFIG", None)
    env["MORAI_VEHICLE_SPEC"] = "0"
    if scenario:
        env["MORAI_SCENARIO"] = scenario
    else:
        env.pop("MORAI_SCENARIO", None)
    out = subprocess.run([sys.executable, "-c", PROBE], env=env,
                         capture_output=True, text=True, timeout=180)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        raise RuntimeError((out.stderr.strip().splitlines() or ["출력 없음"])[-1])
    return json.loads(lines[-1])


def check(name, ok, detail):
    print("  [%s] %-38s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def common(r):
    check("모든 인접 점이 감속 한계를 지킨다", r["worst_violation"] <= 1e-6,
          "최대 위반 %.2e (a=%.1f m/s^2, 이음매 포함=%s)" % (r["worst_violation"], r["decel"], r["closed"]))
    check("곡률 제한보다 빨라진 점이 없다", r["faster_than_raw"] == 0,
          "%d 점" % r["faster_than_raw"])


def main():
    a = probe(None)
    print("%s  %d점  (환경변수 없음)" % (a["route"], a["points"]))
    common(a)
    change = (a["t_new"] - a["t_raw"]) / a["t_raw"] * 100
    check("이론 한 바퀴 시간 변화 2%% 이내", abs(change) <= 2.0,
          "%.1f -> %.1f 초 (%+.2f%%), 낮아진 점 %d" % (a["t_raw"], a["t_new"], change, a["changed"]))

    print()
    b = probe(ROUTE_B)
    print("%s  %d점  (route_b.json)" % (b["route"], b["points"]))
    common(b)
    k = b["kmh"]
    print("     wp     곡률제한  ->  감속한계 반영 (km/h)")
    for wp in ("1440", "1464", "1488", "1512", "1524", "1536", "0", "11"):
        print("   %5s     %5.1f        %5.1f" % (wp, k[wp][0], k[wp][1]))
    check("회전 48 m 앞(wp 1464)에서 이미 줄기 시작한다", k["1464"][1] < k["1464"][0] - 0.5,
          "%.1f -> %.1f" % tuple(k["1464"]))
    check("독립 계산과 모든 점에서 같다", b["ref_diff"] <= 1e-9,
          "최대 차이 %.2e m/s, wp 1512 = %.1f km/h" % (b["ref_diff"], k["1512"][1]))
    check("회전 최저 속도는 그대로다", abs(b["min_new_kmh"] - b["min_raw_kmh"]) <= 0.05,
          "%.1f -> %.1f km/h" % (b["min_raw_kmh"], b["min_new_kmh"]))

    print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
