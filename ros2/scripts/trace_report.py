# -*- coding: utf-8 -*-
"""주행 기록을 읽어 요약한다. WSL 에서 실행한다.

    python3 trace_report.py            # 가장 최근 주행
    python3 trace_report.py <run_dir>  # 특정 주행
    python3 trace_report.py --list     # 기록 목록
    python3 trace_report.py A B        # 두 주행 비교

RViz 를 못 쓰는 환경에서 주행 품질을 수치로 보는 용도다.
"""
import argparse
import csv
import io
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.environ.get("MORAI_RUN_DIR") or os.path.normpath(os.path.join(HERE, "..", "runs"))


def load(run_dir):
    rows = []
    with io.open(os.path.join(run_dir, "trace.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append(r)
    meta = {}
    meta_path = os.path.join(run_dir, "meta.json")
    if os.path.exists(meta_path):
        meta = json.load(io.open(meta_path, encoding="utf-8"))
    return rows, meta


def num(rows, key):
    out = []
    for r in rows:
        v = r.get(key, "")
        if v not in ("", None):
            try:
                out.append(float(v))
            except ValueError:
                pass
    return out


def distance(rows):
    total = 0.0
    for i in range(len(rows) - 1):
        try:
            dx = float(rows[i + 1]["x"]) - float(rows[i]["x"])
            dy = float(rows[i + 1]["y"]) - float(rows[i]["y"])
        except (ValueError, KeyError):
            continue
        total += (dx * dx + dy * dy) ** 0.5
    return total


def tracking_error(rows):
    """기동 오프셋을 뺀 이탈. ov_off 열이 없는(예전) 기록이면 빈 목록."""
    if not rows or "ov_off" not in rows[0]:
        return []
    out = []
    for r in rows:
        try:
            out.append(abs(float(r["dev"]) - float(r["ov_off"] or 0.0)))
        except (TypeError, ValueError):
            continue
    return out


def overtakes(rows):
    """추월 기동(planning/overtake_planner.py)을 한 판씩 요약한다."""
    if not rows or "ov" not in rows[0]:
        return
    runs, current = [], None
    for i, r in enumerate(rows):
        if r["ov"]:
            current = current if current is not None else i
        elif current is not None:
            runs.append((current, i))
            current = None
    if current is not None:
        runs.append((current, len(rows)))
    if not runs:
        return
    print("  %-14s %d 번" % ("추월 기동", len(runs)))
    for a, b in runs:
        chunk = rows[a:b]
        shift = next((i for i, r in enumerate(chunk) if r["ov"] == "shift"), None)
        offsets = [abs(float(r["ov_off"] or 0)) for r in chunk]
        lamps = sorted({r.get("lamp", "") for r in chunk} - {""})
        brake = max(float(r["brake"]) for r in chunk)
        line = "    t=%.0f~%.0f초  최대 오프셋 %.2f m  지시등 %s  최대 제동 %.2f" % (
            float(chunk[0]["t"]), float(chunk[-1]["t"]), max(offsets),
            "/".join(lamps) or "-", brake)
        if shift is not None:
            signalled = float(chunk[shift]["t"]) - float(chunk[0]["t"])
            line += "  옮기기 %.0f km/h (지시등 %.1f초 뒤)" % (
                float(chunk[shift]["v"]) * 3.6, signalled)
        else:
            line += "  (옮기지 않고 접음)"
        print(line)


def summarize(run_dir):
    rows, meta = load(run_dir)
    if not rows:
        print("  (빈 기록)")
        return None

    dev = [abs(v) for v in num(rows, "dev")]
    steer = [abs(v) for v in num(rows, "steer_cmd")]
    v = num(rows, "v")
    t = num(rows, "t")
    stops = sum(1 for i in range(1, len(v)) if v[i] < 0.1 <= v[i - 1])
    saturated = sum(1 for s in steer if s >= 0.999)

    print("  %-14s %s" % ("맵/경로", "%s  %s -> %s" % (
        meta.get("map", "?"),
        (meta.get("route") or {}).get("start_node", "?"),
        (meta.get("route") or {}).get("end_node", "?"))))
    print("  %-14s %.0f 초 / %.0f m / %d 프레임" % ("주행", t[-1] if t else 0, distance(rows), len(rows)))
    print("  %-14s 평균 %.2f  최대 %.2f  m" % ("횡이탈", sum(dev) / len(dev), max(dev)))
    print("  %-14s 평균 %.1f  최대 %.1f  km/h" % ("속도", sum(v) / len(v) * 3.6, max(v) * 3.6))
    print("  %-14s %d 회" % ("정지", stops))
    print("  %-14s %d 프레임 (%.1f%%)" % ("조향 포화", saturated, 100.0 * saturated / len(rows)))
    # 추월 기동 중에는 일부러 차로 폭만큼 벗어난다. 그 몫을 뺀 것이 추종 오차다.
    track = tracking_error(rows)
    if track:
        print("  %-14s 평균 %.2f  최대 %.2f  m" % ("추종 오차", sum(track) / len(track), max(track)))
    overtakes(rows)

    # 가장 크게 벗어난 구간
    worst = max(range(len(rows)), key=lambda i: abs(float(rows[i].get("dev") or 0)))
    r = rows[worst]
    print("  %-14s t=%s초  (%s, %s)  이탈 %.2f m  경로점 %s" % (
        "최악 지점", r["t"], r["x"], r["y"], float(r["dev"]), r.get("wp_idx", "?")))

    spec = meta.get("common") or {}
    if spec:
        print("  %-14s wheelbase %s  max_steering %s" % (
            "차량 제원", spec.get("wheelbase"), spec.get("max_steering")))
    if meta.get("git_commit"):
        print("  %-14s %s" % ("커밋", meta["git_commit"]))
    return {"dev_avg": sum(dev) / len(dev), "dev_max": max(dev), "dist": distance(rows),
            "track_max": max(track) if track else None}


def runs_sorted():
    if not os.path.isdir(RUNS):
        return []
    out = [os.path.join(RUNS, d) for d in sorted(os.listdir(RUNS))
           if os.path.exists(os.path.join(RUNS, d, "trace.csv"))]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="*", help="주행 폴더 (생략하면 가장 최근)")
    ap.add_argument("--list", action="store_true", help="기록 목록")
    args = ap.parse_args()

    all_runs = runs_sorted()
    if args.list:
        if not all_runs:
            print("기록이 없다: %s" % RUNS)
            return 1
        print("기록 %d개  (%s)" % (len(all_runs), RUNS))
        for r in all_runs:
            print("  %s" % os.path.basename(r))
        return 0

    targets = args.run or (all_runs[-1:] if all_runs else [])
    if not targets:
        print("기록이 없다: %s" % RUNS)
        print("주행을 한 번 하면 생긴다.")
        return 1

    results = []
    for d in targets:
        if not os.path.isdir(d):
            cand = os.path.join(RUNS, d)
            d = cand if os.path.isdir(cand) else d
        if not os.path.exists(os.path.join(d, "trace.csv")):
            print("%s: trace.csv 가 없다" % d)
            return 1
        print()
        print("== %s" % os.path.basename(os.path.normpath(d)))
        results.append(summarize(d))

    if len(results) == 2 and all(results):
        a, b = results
        print()
        print("== 비교 (뒤 - 앞)")
        print("  횡이탈 평균 %+.2f m   최대 %+.2f m" % (
            b["dev_avg"] - a["dev_avg"], b["dev_max"] - a["dev_max"]))
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
