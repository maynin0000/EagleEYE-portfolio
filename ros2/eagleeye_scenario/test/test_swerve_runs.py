# -*- coding: utf-8 -*-
"""사행 판정을 **기록된 실제 run** 에 다시 돌린다 — 회전을 사행으로 세지 않는가.

    cd ros2/eagleeye_scenario && python -m pytest test/test_swerve_runs.py -v

전에는 요레이트 크기 한 표본으로 사행을 판정했다. 그 값으로는 교차로 회전과
사행이 갈리지 않는다 (실측 2026-09-17) —

            요레이트 최대   0.20 초과   부호 전환   횡편차 폭
    주입 사행    +0.64        4.0초        4회       2.22 m
    교차로 회전   -0.72        3.5초        1회       0.43 m

그래서 명세(`docs/spec/08-판단노드.md`)대로 **횡편차의 왕복**으로 바꿨다. 이
시험은 그 판정을 실제 기록에 돌려 두 종류가 갈리는지 본다.

**`ros2/runs/` 는 git 이 추적하지 않는다**(.gitignore). 그래서 산출물이 없는
환경에서는 건너뛴다 — 있는 곳에서는 회귀가 잡힌다. 판정 자체의 계약은
`test_recorder.py` 가 합성 시계열로 고정한다.
"""
import csv
import io
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime.recorder import Recorder          # noqa: E402

RUNS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), 'runs')

# 교차로 회전 5세트 (배치가 1·4번을 재시도해 run 디렉터리는 7개다)
TURN_BATCH = '20260917-142704-batch-turn'
# 사행을 주입한 run — 좌우 번갈아 4번씩 쏘았다
SWERVE_RUNS = ('20260916-161409-scenario', '20260916-144035-scenario')


def replay(path):
    """`gt.csv` 의 횡편차를 판정기에 흘리고 나온 이벤트를 모은다."""
    rec = Recorder(enabled=False)               # 파일을 만들지 않는다
    seen = []
    rec.event = lambda t, name, **f: seen.append((name, round(t, 2), f))
    with io.open(path, encoding='utf-8') as f:
        for row in csv.DictReader(f):
            cte = row.get('sus_cte')
            rec._detect_swerve(float(row['t']), None if cte in (None, '') else float(cte))
    return seen


def gt(*parts):
    path = os.path.join(RUNS, *(parts + ('target_gt', 'gt.csv')))
    if not os.path.isfile(path):
        pytest.skip('기록이 없다 (runs/ 는 git 이 추적하지 않는다): %s' % path)
    return path


def turn_runs():
    base = os.path.join(RUNS, TURN_BATCH)
    if not os.path.isdir(base):
        pytest.skip('회전 배치 기록이 없다: %s' % base)
    return sorted(d for d in os.listdir(base) if d.endswith('-scenario'))


def test_교차로_회전은_사행으로_찍히지_않는다():
    """**이것이 사용자가 본 오염이다.** 정상 회전 데이터에 이상주행 증거가 붙었다."""
    runs = turn_runs()
    assert len(runs) == 7, runs
    for d in runs:
        events = [e for e in replay(gt(TURN_BATCH, d))
                  if e[0] in ('SWERVE', 'ZIGZAG')]
        assert events == [], (d, events)


def test_주입한_사행은_찍힌다():
    """회전을 걸러내느라 진짜 사행까지 놓치면 안 된다."""
    for d in SWERVE_RUNS:
        events = [e for e in replay(gt(d)) if e[0] == 'SWERVE']
        assert events, d
        # 진폭이 문턱을 넘은 근거가 이벤트에 남아 있어야 한다
        assert all(e[2]['amplitude'] > 0.3 for e in events), events


def test_사행_run_에서는_지그재그까지_간다():
    """좌우 반전이 반복되면 명세는 ZIGZAG(가중치 25)로 본다."""
    hits = {d: [e for e in replay(gt(d)) if e[0] == 'ZIGZAG']
            for d in SWERVE_RUNS}
    assert any(v for v in hits.values()), hits
