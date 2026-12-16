#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""제어 노드 로그의 상태 줄로 사행을 잰다 — 속도 구간별 조향 크기 · 경로 이탈. WSL 에서 실행한다 (S15P21A205-252).

    python3 ros2/scripts/steer_stats.py                 # ~/.ros/log 의 control_node 로그 최근 10개
    python3 ros2/scripts/steer_stats.py -n 30           # 최근 30개
    python3 ros2/scripts/steer_stats.py --x 650 950     # 맵 x 가 이 범위인 줄만 (sc_test6 첫 교차로 전 직선)
    python3 ros2/scripts/steer_stats.py <로그 파일> ...

상태 줄은 1 초에 한 번이라 표본이 성기다. 흔들린 run 과 멀쩡한 run 을 가르는 데는 충분했다 — 2026-09-28 상암 sc_test6
에서 v ≥ 7 m/s 는 평균 |steer| 1° 미만인데, 흔들린 run 의 v < 7 m/s 는 평균 4~12° · 최대 35.6°(최대 조향)였다.
앞보기 하한(기동 줄의 '앞보기 0.65×v(4~30 m)')도 같이 찍어 수정 전후 run 을 가른다.
"""
import argparse
import glob
import os
import re
import statistics
import sys
import time

LOG_DIR = os.path.expanduser('~/.ros/log')
STATUS = re.compile(r'판단 (\w+)\] v\s+([\d.]+) →\s+([\d.]+) m/s( ACC)?\s+\(\s*([-\d.]+),\s*([-\d.]+)\)'
                    r'.*?이탈 ([\d.]+) m.*?steer\s+([-+\d.]+)°')
LOOKAHEAD = re.compile(r'앞보기 [\d.]+×v\(([\d.]+)~')
MOVING = ('PATROL', 'FOLLOW')
SLOW_MPS = 7.0      # 이보다 느리면 앞보기가 하한 근처라 사행이 난 구간


def control_logs(n):
    files = [f for f in glob.glob(os.path.join(LOG_DIR, 'python3_*.log'))
             if '[control_node]' in _head(f)]
    return sorted(files, key=os.path.getmtime)[-n:]


def _head(path, size=4000):
    with open(path, encoding='utf-8', errors='ignore') as f:
        return f.read(size)


def summarize(rows):
    if not rows:
        return '-'
    steer = [abs(r[1]) for r in rows]
    return (f'n{len(rows):4d}  |steer| 평균 {statistics.mean(steer):4.1f}° 최대 {max(steer):4.1f}°  '
            f'이탈 최대 {max(r[2] for r in rows):.2f} m')


def report(path, x_range):
    with open(path, encoding='utf-8', errors='ignore') as f:
        text = f.read()
    m = LOOKAHEAD.search(text)
    rows = []
    for state, v, _target, acc, x, _y, off, steer in STATUS.findall(text):
        v, x = float(v), float(x)
        if state not in MOVING or v <= 1.0:
            continue
        if x_range and not (x_range[0] <= x <= x_range[1]):
            continue
        rows.append((v, float(steer), float(off), bool(acc)))
    if not rows:
        return None
    slow = [r for r in rows if r[0] < SLOW_MPS]
    fast = [r for r in rows if r[0] >= SLOW_MPS]
    stamp = time.strftime('%m-%d %H:%M', time.localtime(os.path.getmtime(path)))
    return (f'{stamp}  {os.path.basename(path)[:22]:22s}  앞보기 하한 {m.group(1) if m else "?":>3s} m  '
            f'v 평균 {statistics.mean(r[0] for r in rows):4.1f}  ACC {sum(r[3] for r in rows) / len(rows):4.0%}\n'
            f'    v < {SLOW_MPS:g}   {summarize(slow)}\n'
            f'    v ≥ {SLOW_MPS:g}   {summarize(fast)}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('files', nargs='*', help='control_node 로그. 없으면 ~/.ros/log 에서 찾는다')
    ap.add_argument('-n', type=int, default=10, help='최근 로그 개수 (기본 10)')
    ap.add_argument('--x', nargs=2, type=float, metavar=('MIN', 'MAX'), help='맵 x 범위로 자른다')
    args = ap.parse_args()
    files = args.files or control_logs(args.n)
    if not files:
        sys.exit(f'control_node 로그가 없다 — {LOG_DIR}')
    for path in files:
        out = report(path, args.x)
        if out:
            print(out)


if __name__ == '__main__':
    main()
