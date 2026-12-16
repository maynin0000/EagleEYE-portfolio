#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""설정 속도에 도달하는지 확인하고, 미달분에서 **주행저항을 되풀어** 본다.

S15P21A205-198. 시뮬레이터 없이 돈다 — 이미 남은 run 기록만 읽는다.

    python3 ros2/scripts/check_speed_reach.py                    # 최근 시나리오 run
    python3 ros2/scripts/check_speed_reach.py <run_dir> [...]     # 여러 run 을 함께 적합
    python3 ros2/scripts/check_speed_reach.py --point 40:35 --point 60:55

## 왜 되풀 수 있는가

참값 AD 의 종방향 제어는 **차량 모델의 역**이다 (`control/pid.py`, S15P21A205-125).
등속으로 정착한 지점에서는 미분항이 0 이고, 오차가 적분 밴드(`integral_band`)보다
크면 적분도 멈춰 있다. 그러면 나가는 스로틀이 두 항만 남아 계산된다.

    u = p_gain x (목표 - 실제) + throttle_per_accel x (drag_per_speed x 목표 + drag_constant)

그 스로틀로 차가 그 속도를 유지했다는 뜻이므로, 실제 저항은

    실제 저항 / 스로틀 환산 = u = r_v x 실제속도 + r_c

두 개 이상의 (목표, 정착) 쌍이 있으면 `r_v` 와 `r_c` 를 함께 최소자승으로 얻는다.
하나뿐이면 `drag_per_speed` 는 설정값을 믿고 `drag_constant` 만 푼다.

## 미달이 일정하면 상수항, 비례하면 속도항

설정을 40 -> 60 으로 올려도 미달분이 그대로면 속도 비례 저항은 맞고 **상수항이
작게 잡혀 있다**는 뜻이다. 비례해서 커지면 그 반대다. 이 구분이 되어야 어느 계수를
고칠지 정해진다.

적분이 그 오차를 메우지 못하는 것은 설계다 — `integral_band` 가 직선에서 몇 분씩
적분되어 회전에 과속으로 진입하던 것을 막는다(ROUTE_B 5바퀴 붕괴). 그래서 답은
적분을 열는 것이 아니라 모델을 맞추는 것이다.

## 여기서 되푸는 것은 저항뿐이다

위 식은 `throttle_per_accel` 이 맞다고 보고 저항만 푼다. **스로틀 이득이 틀려 있으면
그 오차가 저항항으로 흡수되어 다른 속도에서 다시 어긋난다** (S15P21A205-242 실측:
40·50 두 점으로 되풀었더니 drag_per_speed 가 0.05 -> 0.0098 로 주저앉았다 — 상수항
오차가 아니라 이득 오차의 서명이다. SUSPECT 는 G80 인데 원본 계수는 Sorento 것이다).

차를 바꿨거나 미달분이 속도에 따라 달라지면 저항만 되풀지 말고
`scripts/measure_longitudinal.py` 로 **계단 입력을 넣어 네 계수를 한 번에** 잰다.
이 스크립트는 그 뒤 "맞았는지" 를 run 기록으로 확인하는 자리다.
"""
import argparse
import csv
import io
import json
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.join(REPO, "ros2", "eagleeye_scenario"))

from eagleeye_scenario.ad.driver import ad_config          # noqa: E402

RUNS = os.environ.get("MORAI_RUN_DIR") or os.path.join(REPO, "ros2", "runs")

# 등속 구간으로 볼 조건. 회전·주입·회피·추월이 섞인 구간은 쓰지 않는다.
STRAIGHT_YAW_RATE = 0.02        # rad/s
STEADY_SPAN_KMH = 0.8           # 창 안 속도 폭
MIN_SECONDS = 3.0


def latest_run():
    runs = sorted(d for d in os.listdir(RUNS)
                  if d.endswith("-scenario") and
                  os.path.isfile(os.path.join(RUNS, d, "target_gt", "gt.csv")))
    return os.path.join(RUNS, runs[-1]) if runs else None


def steady_point(run_dir):
    """(설정 km/h, 정착 km/h, 근거 구간) 또는 None."""
    meta_path = os.path.join(run_dir, "meta.json")
    gt_path = os.path.join(run_dir, "target_gt", "gt.csv")
    if not (os.path.isfile(meta_path) and os.path.isfile(gt_path)):
        return None
    with io.open(meta_path, encoding="utf-8") as f:
        meta = json.load(f)
    target = (((meta.get("config") or {}).get("suspect") or {})
              .get("max_velocity_kmh"))
    if not target:
        return None

    with io.open(gt_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    # 쓸 수 있는 샘플만 남긴다
    usable = []
    for r in rows:
        try:
            v, t = float(r["sus_speed_kph"]), float(r["t"])
            yaw = abs(float(r["sus_yaw_rate"]))
        except (KeyError, TypeError, ValueError):
            continue
        if yaw > STRAIGHT_YAW_RATE:
            continue
        if r.get("zone"):                       # 이상주행 주입 구간
            continue
        if r.get("sus_overtake"):               # 추월 기동 중 (속도 상한이 걸린다)
            continue
        if (r.get("avoid_speed_limit") or "") not in ("", "0", "0.0"):
            continue                            # 회피가 상한을 건 구간
        usable.append((t, v))

    # 가장 긴 등속 창을 찾는다 (속도 폭이 STEADY_SPAN_KMH 안)
    best = None
    start = 0
    for end in range(len(usable)):
        while start < end:
            window = [v for _t, v in usable[start:end + 1]]
            if max(window) - min(window) <= STEADY_SPAN_KMH:
                break
            start += 1
        span = usable[end][0] - usable[start][0]
        if span >= MIN_SECONDS and (best is None or span > best[0]):
            window = [v for _t, v in usable[start:end + 1]]
            best = (span, sum(window) / len(window),
                    usable[start][0], usable[end][0])
    if best is None:
        return None
    return float(target), best[1], (best[2], best[3], best[0])


def solve(points, pid):
    """(목표, 정착) 쌍들에서 r_v · r_c 를 얻는다. 단위는 '스로틀/(m/s)' 와 '스로틀'."""
    p_gain = pid["p_gain"]
    per_accel = pid["throttle_per_accel"]
    rows = []
    for target_kmh, settled_kmh in points:
        v_t, v = target_kmh / 3.6, settled_kmh / 3.6
        u = (p_gain * (v_t - v)
             + per_accel * (pid["drag_per_speed"] * v_t + pid["drag_constant"]))
        rows.append((v, u))

    if len(rows) == 1:
        v, u = rows[0]
        r_v = pid["drag_per_speed"] * per_accel      # 설정값을 믿는다
        return r_v, u - r_v * v, False

    n = len(rows)
    sx = sum(v for v, _u in rows)
    sy = sum(u for _v, u in rows)
    sxx = sum(v * v for v, _u in rows)
    sxy = sum(v * u for v, u in rows)
    denom = n * sxx - sx * sx
    if abs(denom) < 1e-12:                           # 같은 속도만 있다
        v, u = rows[0]
        r_v = pid["drag_per_speed"] * per_accel
        return r_v, u - r_v * v, False
    r_v = (n * sxy - sx * sy) / denom
    r_c = (sy - r_v * sx) / n
    return r_v, r_c, True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*", help="run 디렉터리. 없으면 가장 최근 것")
    ap.add_argument("--point", action="append", default=[],
                    metavar="설정:정착", help="run 없이 손으로 준다 (예: 40:35)")
    args = ap.parse_args()

    pid = ad_config()["control"]["pid"]
    print("지금 설정 (원본 config.json)")
    for key in ("p_gain", "i_gain", "integral_band", "throttle_per_accel",
                "drag_per_speed", "drag_constant"):
        print("  %-18s %s" % (key, pid[key]))

    points = []
    for text in args.point:
        target, settled = text.split(":")
        points.append((float(target), float(settled)))

    run_dirs = args.runs or ([] if points else [latest_run()])
    for run_dir in run_dirs:
        if run_dir is None:
            print("\nrun 을 찾지 못했다: %s" % RUNS)
            continue
        got = steady_point(run_dir)
        if got is None:
            print("\n%s — 등속 직선 구간을 찾지 못했다 (회전·주입·기동뿐)"
                  % os.path.basename(run_dir))
            continue
        target, settled, (t0, t1, span) = got
        print("\n%s" % os.path.basename(run_dir))
        print("  설정 %.1f km/h · 정착 %.1f km/h · 미달 %.1f km/h"
              % (target, settled, target - settled))
        print("  근거 구간 t=%.1f~%.1f s (%.1f s)" % (t0, t1, span))
        points.append((target, settled))

    if not points:
        return 1

    print("\n미달분")
    for target, settled in sorted(points):
        print("  설정 %5.1f -> 정착 %5.1f  (미달 %.2f km/h)"
              % (target, settled, target - settled))
    if len(points) >= 2:
        gaps = [t - s for t, s in points]
        spread = max(gaps) - min(gaps)
        print("  미달분의 폭 %.2f km/h — %s" % (
            spread,
            "일정하다. 상수항(drag_constant)이 작게 잡혀 있다" if spread < 1.0 else
            "설정에 따라 달라진다. 속도항(drag_per_speed)도 함께 본다"))

    per_accel = pid["throttle_per_accel"]
    r_v, r_c, fitted = solve(points, pid)
    print("\n되푼 주행저항 (%s)"
          % ("두 계수 최소자승" if fitted else "drag_per_speed 는 설정값을 믿고 상수항만"))
    print("  drag_per_speed  %.4f  (지금 %.4f)" % (r_v / per_accel, pid["drag_per_speed"]))
    print("  drag_constant   %.4f  (지금 %.4f)" % (r_c / per_accel, pid["drag_constant"]))
    print("""
`ad/driver.py` 의 SCENARIO_OVERRIDES 에 얹을 값

    'control': {'pid': {'drag_per_speed': %.4f,
                        'drag_constant': %.4f}},

**넣고 같은 경로를 다시 달려 이 스크립트를 한 번 더 돌릴 것.** 미달분이 0.5 km/h
안으로 들어오면 맞다 — 그때부터는 남은 오차를 적분 밴드가 메운다."""
          % (r_v / per_accel, r_c / per_accel))
    return 0


if __name__ == "__main__":
    sys.exit(main())
