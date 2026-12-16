# -*- coding: utf-8 -*-
"""run 산출물 스키마 회귀 — `docs/RUN_ARTIFACT.md` 가 계약이다.

여기가 깨지면 AI 파트의 `prepare_preprocessed_sample_data.py` 가 조용히
KeyError 를 낸다. 시뮬레이터도 ROS 도 필요 없다.
"""
from __future__ import annotations

import csv
import io
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import lateral_offset          # noqa: E402
from eagleeye_scenario.runtime.recorder import (                 # noqa: E402
    COLUMNS, GT_COLUMNS, NPC_COLUMNS, Recorder, relative)

# AI 파트가 실제로 읽는 열. `PREPROCESSING_INTERFACE.md` 「GT 비교 권장」과
# `prepare_preprocessed_sample_data.py` 에서 그대로 가져왔다.
AI_REQUIRED = [
    't_sim_us', 'sus_x', 'sus_y', 'sus_yaw', 'pat_yaw',
    'rel_x', 'rel_y', 'sus_speed_kph',
]


def state(x=0.0, y=0.0, yaw=0.0, z=0.5, speed=36.0, **kw):
    """gRPC ActorState 흉내. 43열이 요구하는 블록을 전부 담는다."""
    out = {
        'transform': {'location': {'x': x, 'y': y, 'z': z},
                      'rotation': {'x': 0.0, 'y': 0.0, 'z': yaw}},
        'velocity': {'x': speed},                   # 이미 km/h 인 스칼라
        'global_velocity': {'x': speed / 3.6, 'y': 0.0},
        'acceleration': {'x': 0.0, 'y': 0.0},
        'angular_velocity': {'z': 0.0},
        'vehicle_state': {'throttle': 0.3, 'brake': 0.0, 'steer': 0.01},
        'bounding_box': {'extent': {'x': 1.069, 'y': 2.4975, 'z': 0.7}},
    }
    out.update(kw)
    return out


def vehicle(st, s=0.0, cte=0.0, link=''):
    return {'state': st, 'kmh': (st.get('velocity') or {}).get('x'),
            's': s, 'cte': cte, 'link': link}


class GtSchema(unittest.TestCase):

    def test_43열이_먼저_오고_순서가_고정이다(self):
        self.assertEqual(len(GT_COLUMNS), 43)
        self.assertEqual(COLUMNS[:43], GT_COLUMNS)
        self.assertEqual(GT_COLUMNS[:4], ['t', 't_sim_us', 'tick', 'stage'])
        self.assertEqual(GT_COLUMNS[-5:],
                         ['rel_x', 'rel_y', 'rel_range',
                          'rel_speed_kph', 'rel_heading_deg'])

    def test_AI_가_읽는_열이_전부_있다(self):
        for name in AI_REQUIRED:
            self.assertIn(name, GT_COLUMNS, '%s 가 빠졌다' % name)

    def test_지령_열이_실측_열_이름을_덮지_않는다(self):
        # 43열의 pat_throttle 은 vehicle_state 실측이고, 우리가 보낸 지령은
        # pat_cmd_throttle 이다. 같은 이름이면 사후에 둘을 못 가린다.
        self.assertIn('pat_throttle', GT_COLUMNS)
        self.assertIn('pat_cmd_throttle', COLUMNS[43:])
        self.assertNotIn('pat_cmd_throttle', GT_COLUMNS)
        self.assertEqual(len(COLUMNS), len(set(COLUMNS)))


class WrittenRun(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.rec = Recorder(enabled=True, run_dir=self.tmp.name)
        self.assertTrue(self.rec.ok, '기록을 열지 못했다')

    def tearDown(self):
        # 윈도우는 열린 파일이 있는 디렉터리를 지우지 못한다
        self.rec.close()
        self.tmp.cleanup()

    def rows(self):
        self.rec.flush()
        with io.open(os.path.join(self.rec.dir, 'target_gt', 'gt.csv'),
                     encoding='utf-8') as f:
            return list(csv.DictReader(f))

    def test_AI_가_여는_경로에_쓴다(self):
        # lidar_sample_data_adapter.py 와 prepare_preprocessed_sample_data.py 가
        # 여는 경로 그대로여야 한다.
        for rel in ('target_gt', 'ego', 'target_measurements',
                    'context', 'context/mgeo'):
            self.assertTrue(os.path.isdir(os.path.join(self.rec.dir, *rel.split('/'))),
                            '%s 가 없다' % rel)
        self.assertTrue(os.path.isfile(
            os.path.join(self.rec.dir, 'target_gt', 'gt.csv')))

    def test_한_틱이_모든_열을_채운다(self):
        self.rec.sample(
            1.5,
            vehicle(state(x=10.0, y=0.0, yaw=0.0, speed=40.0), s=10.0, cte=0.2,
                    link='A219AR140196'),
            vehicle(state(x=-15.0, y=0.0, yaw=0.0, speed=38.0), s=-15.0, cte=-0.1),
            gap=25.0, gap_target=25.0, zone=None,
            t_sim_us=1788931172345678, stage='STRAIGHT')
        row = self.rows()[0]
        self.assertEqual(len(row), len(COLUMNS))
        self.assertEqual(row['t_sim_us'], '1788931172345678')
        self.assertEqual(row['tick'], '1')
        self.assertEqual(row['stage'], 'STRAIGHT')
        self.assertEqual(row['sus_link'], 'A219AR140196')
        # 43열 중 빈칸이 있으면 안 된다 — zone 같은 고유 열만 빌 수 있다
        for name in GT_COLUMNS:
            self.assertNotEqual(row[name], '', '%s 가 비었다' % name)

    def test_상대량이_PATROL_기준이고_좌측이_양수다(self):
        # PATROL 은 원점에서 +x 를 보고, SUSPECT 는 20 m 앞 · 3 m 왼쪽(+y)
        self.rec.sample(
            0.1,
            vehicle(state(x=20.0, y=3.0, speed=40.0)),
            vehicle(state(x=0.0, y=0.0, speed=30.0)),
            gap=20.0, gap_target=25.0, zone=None)
        row = self.rows()[0]
        self.assertAlmostEqual(float(row['rel_x']), 20.0, places=3)
        self.assertAlmostEqual(float(row['rel_y']), 3.0, places=3)
        self.assertAlmostEqual(float(row['rel_range']), math.hypot(20.0, 3.0),
                               places=3)
        # 속도는 이미 km/h 다. 3.6 을 곱하면 안 된다
        self.assertAlmostEqual(float(row['rel_speed_kph']), 10.0, places=3)

    def test_bbox_는_반치수를_두_배로_편다(self):
        self.rec.sample(0.1, vehicle(state()), vehicle(state()),
                        gap=None, gap_target=None, zone=None)
        row = self.rows()[0]
        self.assertAlmostEqual(float(row['sus_bbox_len']), 4.995, places=3)
        self.assertAlmostEqual(float(row['sus_bbox_width']), 2.138, places=3)

    def test_tick_이_단조_증가하고_행수가_맞는다(self):
        for i in range(5):
            self.rec.sample(i * 0.1, vehicle(state(x=float(i))),
                            vehicle(state(x=float(i) - 25.0)),
                            gap=25.0, gap_target=25.0, zone=None,
                            t_sim_us=1788931172345678 + i * 100000)
        rows = self.rows()
        self.assertEqual(len(rows), 5)
        self.assertEqual([r['tick'] for r in rows], ['1', '2', '3', '4', '5'])
        stamps = [int(r['t_sim_us']) for r in rows]
        self.assertEqual(stamps, sorted(stamps))
        self.assertEqual(len(set(stamps)), len(stamps))

    def test_t_sim_us_를_못_받으면_빈칸이다(self):
        # 빈칸이면 센서와 붙일 수 없다. 0 으로 채우면 조용히 1970년이 된다.
        self.rec.sample(0.1, vehicle(state()), vehicle(state()),
                        gap=None, gap_target=None, zone=None,
                        t_sim_us=None)
        self.assertEqual(self.rows()[0]['t_sim_us'], '')

    def test_PATROL_이_없어도_행을_남긴다(self):
        # DEMO 모드에서는 PATROL 을 우리가 몰지 않는다. 기록이 멈추면 안 된다.
        self.rec.sample(0.1, vehicle(state(x=5.0)), {},
                        gap=None, gap_target=None, zone=None)
        self.assertEqual(len(self.rows()), 1)

    def events(self):
        self.rec.flush()
        with io.open(os.path.join(self.rec.dir, 'events.jsonl'),
                     encoding='utf-8') as f:
            return [json.loads(line) for line in f if line.strip()]

    def test_실측에서_이벤트를_재계산한다(self):
        self.rec.sample(0.0, vehicle(state(speed=40.0)), vehicle(state()),
                        gap=None, gap_target=None, zone=None)
        # 0.5 초에 40 -> 15 km/h 면 -13.9 m/s^2
        self.rec.sample(0.5, vehicle(state(speed=15.0)), vehicle(state()),
                        gap=None, gap_target=None, zone=None)
        names = [e['event'] for e in self.events()]
        self.assertIn('HARD_BRAKE', names)

    # ── 사행은 횡편차의 왕복이다 (명세 08-판단노드) ─────────
    #
    # 전에는 요레이트 크기로 봤다. 그 값으로는 교차로 회전과 사행이 갈리지
    # 않는다 — 실측(2026-09-17): 주입 사행 요레이트 최대 0.64 · 회전 0.72.
    # 갈리는 것은 부호 전환 횟수(4회 vs 1회)와 횡편차 폭(2.22 m vs 0.43 m)이다.
    def drive(self, series):
        """(t, cte) 를 순서대로 흘린다. 차는 제 속도로 달리고 있다."""
        for t, cte in series:
            self.rec.sample(t, vehicle(state(x=t * 10.0), cte=cte),
                            vehicle(state()),
                            gap=None, gap_target=None, zone=None)

    def zigzag(self, amplitude=0.8, half=0.4, cycles=4, step=0.05):
        """진폭 `amplitude` m 로 `half` 초마다 좌우를 뒤집는 횡편차 시계열."""
        out, t = [], 0.0
        for i in range(cycles * 2):
            side = amplitude if i % 2 == 0 else -amplitude
            while t < (i + 1) * half:
                out.append((round(t, 3), side))
                t += step
        return out

    def test_사행은_횡편차가_왕복할_때_찍힌다(self):
        self.drive(self.zigzag())
        swerve = [e for e in self.events() if e['event'] == 'SWERVE']
        self.assertGreaterEqual(len(swerve), 3, '좌우로 왕복했는데 안 찍혔다')
        # 근거를 같이 남긴다 — 문턱을 바꿀 때 기존 run 을 다시 볼 수 있어야 한다
        self.assertAlmostEqual(swerve[0]['amplitude'], 0.8, places=2)
        self.assertLessEqual(swerve[0]['seconds'], 2.0)

    def test_사행이_반복되면_지그재그다(self):
        self.drive(self.zigzag())
        names = [e['event'] for e in self.events()]
        self.assertIn('ZIGZAG', names)
        zig = [e for e in self.events() if e['event'] == 'ZIGZAG']
        self.assertEqual(len(zig), 1, '한 구간에 하나만 남아야 한다')
        self.assertGreaterEqual(zig[0]['reversals'], 3)

    def test_한쪽으로만_도는_것은_사행이_아니다(self):
        """**이 시험이 그 결함을 고정한다.** 교차로 회전은 사행이 아니다.

        실측(`runs/20260917-142704-batch-turn`)에서 88도 우회전 중 요레이트가
        0.72 rad/s(임계값의 3.6배)였지만 횡편차는 -0.17~+0.27 m 안에 있었다 —
        차가 **자기 경로를 정확히 따라갔다.**
        """
        series = []
        t = 0.0
        for cte in (-0.05, -0.12, -0.17, 0.09, 0.27, 0.18, -0.03):
            for _ in range(10):                # 0.5초씩 (회전 3.5초)
                series.append((round(t, 3), cte))
                t += 0.05
        self.drive(series)
        self.assertEqual([e for e in self.events()
                          if e['event'] in ('SWERVE', 'ZIGZAG')], [])

    def test_미세한_흔들림은_사행이_아니다(self):
        # 정상 주행의 횡편차 폭은 실측 0.04~0.11 m 다
        self.drive(self.zigzag(amplitude=0.1))
        self.assertEqual([e for e in self.events()
                          if e['event'] == 'SWERVE'], [])

    def test_천천히_한_번_넘어가는_것은_사행이_아니다(self):
        """정상 차로변경 한 번은 C1(사행)이 아니다 — AI 기법3 가이드 §9.2.

        진폭은 크지만 창(2초)보다 오래 걸린다.
        """
        self.drive(self.zigzag(amplitude=1.5, half=3.0, cycles=2))
        self.assertEqual([e for e in self.events()
                          if e['event'] == 'SWERVE'], [])

    def test_시뮬레이터_요레이트는_쓰지_않는다(self):
        """`angular_velocity.z` 는 회전을 담아 주지 않는다 (`_YawRate` 머리말).

        실측 2026-09-17 — 88도 우회전 중에 그 값이 **+0.36**(좌회전)이었다.
        그것을 그대로 믿으면 사행 라벨이 엉뚱한 시점에 찍힌다.
        """
        for i in range(4):
            self.rec.sample(i * 0.1,
                            vehicle(state(yaw=0.0, angular_velocity={'z': 0.9})),
                            vehicle(state()),
                            gap=None, gap_target=None, zone=None)
        row = self.rows()[-1]
        self.assertEqual(float(row['sus_yaw_rate']), 0.0, '안 도는데 값이 찍혔다')
        self.assertEqual([e for e in self.events() if e['event'] == 'SWERVE'], [])

    def test_요레이트가_yaw_를_미분한_값이다(self):
        # 0.5 초 동안 −30 도 (우회전) 면 -1.047 rad/s 다. 창(0.25초)을 다 채운
        # 뒤의 값을 본다.
        for i in range(16):
            self.rec.sample(i / 30.0, vehicle(state(yaw=-i * 2.0)),
                            vehicle(state()),
                            gap=None, gap_target=None, zone=None)
        rate = float(self.rows()[-1]['sus_yaw_rate'])
        self.assertAlmostEqual(rate, math.radians(-2.0) * 30.0, places=2)

    def test_yaw_가_180도를_넘어가도_튀지_않는다(self):
        # 179 -> -179 는 2 도 회전이다. 접지 않으면 -358 도로 읽혀 요레이트가
        # 수십 rad/s 로 튄다.
        for i, yaw in enumerate((178.0, 179.0, -180.0, -179.0)):
            self.rec.sample(i * 0.1, vehicle(state(yaw=yaw)), vehicle(state()),
                            gap=None, gap_target=None, zone=None)
        rate = float(self.rows()[-1]['sus_yaw_rate'])
        self.assertLess(abs(rate), 0.5, rate)
        self.assertGreater(rate, 0.0)          # 좌회전(증가)이다

    def test_meta_에_단위_규약이_남는다(self):
        self.rec.write_meta({'map': 'R_KR_PG_KIAPI'},
                            {'length': 406.2, 'points': [(0, 0)]})
        with io.open(os.path.join(self.rec.dir, 'meta.json'),
                     encoding='utf-8') as f:
            meta = json.load(f)
        self.assertIn('units', meta)
        self.assertIn('t_sim_us', meta['units'])


class Geometry(unittest.TestCase):

    def test_횡편차는_좌측이_양수다(self):
        points = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
        # +x 로 가는 경로에서 +y 쪽은 왼쪽이다
        self.assertGreater(lateral_offset(points, 0, (0.0, 2.0)), 0.0)
        self.assertLess(lateral_offset(points, 0, (0.0, -2.0)), 0.0)
        self.assertAlmostEqual(lateral_offset(points, 1, (10.0, 1.5)), 1.5,
                               places=3)

    def test_rel_y_와_cte_의_부호_규약이_같다(self):
        points = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
        ego = state(x=0.0, y=0.0, yaw=0.0)
        left = state(x=10.0, y=2.0, yaw=0.0)
        _, rel_y = relative(ego, left)
        self.assertGreater(rel_y, 0.0)
        self.assertGreater(lateral_offset(points, 1, (10.0, 2.0)), 0.0)


if __name__ == '__main__':
    unittest.main()


class SimClock(unittest.TestCase):
    """`t_sim_us` — 1초마다 재동기하고 사이는 monotonic 으로 외삽한다.

    매 틱 `GetTimestamp` 를 부르면 30 Hz 루프에 gRPC 왕복이 하나 더 얹힌다.
    """

    def runner(self, values):
        from eagleeye_scenario.runtime.runner import ScenarioRunner

        class FakeSim:
            def __init__(self):
                self.calls = 0

            def soft(self, method, payload=None, timeout=None):
                self.calls += 1
                value = values.pop(0) if values else None
                return None if value is None else {'value': value}

        sim = FakeSim()
        return ScenarioRunner(sim), sim

    def test_1초에_한_번만_묻는다(self):
        run, sim = self.runner([1_000_000_000, 1_001_000_000])
        base = 100.0
        for i in range(30):                     # 30 Hz 로 1초치
            run._sim_time_us(base + i / 30.0)
        self.assertEqual(sim.calls, 1, 'RPC 를 %d 번 불렀다' % sim.calls)
        run._sim_time_us(base + 1.5)            # 1초를 넘기면 다시 묻는다
        self.assertEqual(sim.calls, 2)

    def test_사이_값은_외삽한다(self):
        run, _ = self.runner([1_000_000_000])
        self.assertEqual(run._sim_time_us(100.0), 1_000_000_000)
        # 0.5 초 뒤면 500,000 us 가 늘어야 한다
        self.assertEqual(run._sim_time_us(100.5), 1_000_500_000)

    def test_못_받으면_None_이고_매_틱_재시도하지_않는다(self):
        run, sim = self.runner([])              # 시뮬레이터가 답하지 않는다
        for i in range(30):
            self.assertIsNone(run._sim_time_us(100.0 + i / 30.0))
        self.assertEqual(sim.calls, 1, '실패 왕복을 매 틱 반복하면 루프가 밀린다')

    def test_재동기화_값이_외삽보다_작아도_역행하지_않는다(self):
        run, _ = self.runner([1_000_000_000, 1_000_900_000])
        values = [
            run._sim_time_us(100.0),
            run._sim_time_us(100.9),
            run._sim_time_us(101.1),
            run._sim_time_us(101.2),
        ]

        self.assertTrue(all(right > left for left, right in zip(values, values[1:])))
        self.assertEqual(values[2], values[1] + 1)


class EventClock(unittest.TestCase):
    """`events.jsonl` 안에서 `t` 의 뜻은 하나여야 한다.

    `END` 를 `time.monotonic()` 기준으로 적으면 기록 생성부터 주행 시작까지의
    준비 시간(캡처 포트 여는 시간)이 섞여 마지막 샘플보다 몇 초 뒤가 된다.
    """

    def test_END_가_마지막_샘플_시각이다(self):
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            for i in range(3):
                rec.sample(i * 0.5, vehicle(state()), vehicle(state()),
                           gap=None, gap_target=None, zone=None)
            rec.close({'samples': rec.samples})
            with io.open(os.path.join(rec.dir, 'events.jsonl'),
                         encoding='utf-8') as f:
                events = [json.loads(line) for line in f if line.strip()]
            end = [e for e in events if e['event'] == 'END'][0]
            self.assertEqual(end['t'], 1.0, 'END 가 마지막 샘플 시각이 아니다')

    def test_샘플이_없으면_0_이다(self):
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            rec.close({'samples': 0})
            with io.open(os.path.join(rec.dir, 'events.jsonl'),
                         encoding='utf-8') as f:
                events = [json.loads(line) for line in f if line.strip()]
            self.assertEqual(events[0]['t'], 0.0)


def npc(vid, st, kind='DRIVING', slot=None, done=False, link=''):
    """`runtime/npc.py:observed` 가 만드는 모양."""
    return {'id': vid, 'kind': kind, 'slot': slot, 'done': done,
            'link': link, 'kmh': (st.get('velocity') or {}).get('x'),
            'state': st}


def read_npc_gt(rec):
    path = os.path.join(rec.dir, 'npc_gt', 'gt.csv')
    if not os.path.exists(path):
        return None
    with io.open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


class NpcGt(unittest.TestCase):
    """`npc_gt/gt.csv` — NPC 참값. `docs/RUN_ARTIFACT.md` 가 계약이다."""

    def test_NPC_가_없으면_파일을_만들지_않는다(self):
        """파일이 있고 없음이 곧 "이 run 에 주변 트래픽이 있었는가" 다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            rec.sample(0.0, vehicle(state()), vehicle(state()),
                       gap=None, gap_target=None, zone=None)
            rec.close()
            self.assertIsNone(read_npc_gt(rec))

    def test_한_틱에_NPC_수만큼_행이_난다(self):
        """대수가 달라도 **열은 고정이다** — 43열에 붙이지 않은 까닭."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            for i in range(4):
                rec.sample(i * 0.1, vehicle(state()), vehicle(state()),
                           gap=None, gap_target=None, zone=None,
                           npcs=[npc('npc_1', state(x=10.0)),
                                 npc('npc_2', state(x=20.0))])
            rec.close()
            rows = read_npc_gt(rec)
            self.assertEqual(len(rows), 8)
            self.assertEqual(list(rows[0]), NPC_COLUMNS)

    def test_tick_으로_gt_csv_와_붙는다(self):
        """두 파일을 잇는 열쇠다. 어긋나면 어느 틱의 트래픽인지 알 수 없다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            for i in range(3):
                rec.sample(i * 0.1, vehicle(state()), vehicle(state()),
                           gap=None, gap_target=None, zone=None,
                           npcs=[npc('npc_1', state(x=10.0))])
            rec.close()
            with io.open(os.path.join(rec.dir, 'target_gt', 'gt.csv'),
                         encoding='utf-8') as f:
                main = list(csv.DictReader(f))
            rows = read_npc_gt(rec)
            self.assertEqual([r['tick'] for r in rows],
                             [r['tick'] for r in main])
            self.assertEqual([r['t'] for r in rows], [r['t'] for r in main])

    def test_상대량은_PATROL_과_SUSPECT_양쪽_기준이다(self):
        """쓰임이 다르다 — 카메라에 무엇이 담겼는지는 PATROL 기준이고,
        "대상 차량 주변에 차가 몇 대" 는 SUSPECT 기준이다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            # PATROL 원점 · SUSPECT 25 m 앞 · NPC 40 m 앞 (전부 yaw 0)
            rec.sample(0.0, vehicle(state(x=25.0)), vehicle(state(x=0.0)),
                       gap=None, gap_target=None, zone=None,
                       npcs=[npc('npc_1', state(x=40.0))])
            rec.close()
            row = read_npc_gt(rec)[0]
            self.assertAlmostEqual(float(row['rel_x']), 40.0, places=2)
            self.assertAlmostEqual(float(row['sus_rel_x']), 15.0, places=2)
            self.assertAlmostEqual(float(row['rel_range']), 40.0, places=2)

    def test_좌측이_양수다(self):
        """43열의 `rel_y` 와 같은 규약이어야 한 축으로 읽을 수 있다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            rec.sample(0.0, vehicle(state()), vehicle(state()),
                       gap=None, gap_target=None, zone=None,
                       npcs=[npc('npc_1', state(x=10.0, y=3.5))])
            rec.close()
            self.assertAlmostEqual(float(read_npc_gt(rec)[0]['rel_y']), 3.5,
                                   places=2)

    def test_요레이트는_차마다_따로_만든다(self):
        """시뮬레이터의 angular_velocity.z 는 회전을 담아 주지 않는다
        (`_YawRate` 머리말). NPC 도 yaw 를 미분해서 쓴다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            for i in range(6):
                rec.sample(i * 0.1, vehicle(state()), vehicle(state()),
                           gap=None, gap_target=None, zone=None,
                           npcs=[npc('npc_1', state(yaw=i * 1.0)),
                                 npc('npc_2', state(yaw=0.0))])
            rec.close()
            rows = read_npc_gt(rec)
            turning = [float(r['npc_yaw_rate']) for r in rows
                       if r['npc_id'] == 'npc_1']
            still = [float(r['npc_yaw_rate']) for r in rows
                     if r['npc_id'] == 'npc_2']
            # 0.1초에 1도면 10도/s = 0.175 rad/s
            self.assertAlmostEqual(turning[-1], math.radians(10.0), places=2)
            self.assertEqual(max(abs(v) for v in still), 0.0)

    def test_자리와_도착_여부가_남는다(self):
        """**어느 자리에 놓았고 언제 멈췄는지**가 없으면 사후에 가릴 수 없다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            rec.sample(0.0, vehicle(state()), vehicle(state()),
                       gap=None, gap_target=None, zone=None,
                       npcs=[npc('npc_1', state(), slot='AHEAD_1',
                                 link='A219AR140001')])
            rec.sample(0.1, vehicle(state()), vehicle(state()),
                       gap=None, gap_target=None, zone=None,
                       npcs=[npc('npc_1', state(), slot='AHEAD_1',
                                 done=True, link='A219AR140001')])
            rec.close()
            rows = read_npc_gt(rec)
            self.assertEqual([r['npc_slot'] for r in rows],
                             ['AHEAD_1', 'AHEAD_1'])
            self.assertEqual([r['npc_arrived'] for r in rows], ['0', '1'])
            self.assertEqual(rows[0]['npc_link'], 'A219AR140001')

    def test_NPC_bbox_도_반치수를_두_배로_편다(self):
        """43열의 `sus_bbox_*` 와 같은 규약이다."""
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(enabled=True, run_dir=tmp)
            rec.sample(0.0, vehicle(state()), vehicle(state()),
                       gap=None, gap_target=None, zone=None,
                       npcs=[npc('npc_1', state())])
            rec.close()
            row = read_npc_gt(rec)[0]
            self.assertAlmostEqual(float(row['npc_bbox_len']), 4.995, places=3)
            self.assertAlmostEqual(float(row['npc_bbox_width']), 2.138, places=3)

    def test_기록을_끄면_아무것도_안_남는다(self):
        rec = Recorder(enabled=False)
        rec.sample(0.0, vehicle(state()), vehicle(state()),
                   gap=None, gap_target=None, zone=None,
                   npcs=[npc('npc_1', state())])
        self.assertEqual(rec.npc_samples, 0)
