# -*- coding: utf-8 -*-
"""센서 캡처 — 루프백 UDP 로 확인한다. 시뮬레이터도 ROS 도 필요 없다.

`.bin` 형식이 계약이다. AI 파트의 `lidar_sample_data_adapter.py` 가
`read_binary_packets` 로 이 형식을 읽는다.
"""
from __future__ import annotations

import io
import json
import os
import socket
import struct
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.capture.udp_capture import (                   # noqa: E402
    HEADER, UdpCapture, subdir_for)
from eagleeye_scenario.sim import world as W                          # noqa: E402


def free_port():
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sk.bind(('127.0.0.1', 0))
    port = sk.getsockname()[1]
    sk.close()
    return port


def sensor(kind, uid, port, period=0.1):
    return {'type': kind, 'unique_id': uid, 'name': kind, 'period': period,
            'position': [0, 0, 0], 'rotation': [0, 0, 0],
            'udp': {'destinationPort': port, 'hostPort': port + 1000}}


def send(port, payloads, spacing=0.0):
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for payload in payloads:
        sk.sendto(payload, ('127.0.0.1', port))
        if spacing:
            time.sleep(spacing)
    sk.close()


def read_packets(path):
    """AI 쪽 `read_binary_packets` 와 같은 방식으로 되읽는다."""
    out = []
    with io.open(path, 'rb') as f:
        while True:
            head = f.read(HEADER.size)
            if len(head) < HEADER.size:
                break
            length, ts = HEADER.unpack(head)
            out.append((ts, f.read(length)))
    return out


def settle(capture, tag, want, timeout=3.0):
    limit = time.monotonic() + timeout
    while time.monotonic() < limit:
        if capture.streams[tag].packets >= want:
            return True
        time.sleep(0.02)
    return False


class Layout(unittest.TestCase):

    def test_자차와_대상이_다른_디렉터리다(self):
        # AI 검증 코드가 ego/ 와 target_measurements/ 를 따로 연다
        self.assertEqual(subdir_for('SENSOR_TYPE_GPS'), 'ego')
        self.assertEqual(subdir_for('SENSOR_TYPE_IMU'), 'ego')
        self.assertEqual(subdir_for('SENSOR_TYPE_LIDAR3D'), 'target_measurements')
        self.assertEqual(subdir_for('SENSOR_TYPE_CAMERA'), 'target_measurements')

    def test_AI_가_쓰는_센서만_고른다(self):
        path = W.default_sensor_file()
        self.assertIsNotNone(path, 'sensor_revise.json 을 찾지 못했다')
        from eagleeye_scenario.capture.__main__ import pick_sensors
        tags = [W.sensor_tag(s) for s in pick_sensors(path)]
        self.assertEqual(sorted(tags),
                         ['camera-4', 'gps-2', 'imu-3', 'lidar3d-1'])
        # 2D LiDAR 와 Radar 는 쓰지 않는다 (협업구조 §2, 2026-09-14)
        self.assertNotIn('radar-5', tags)
        self.assertTrue(all(not t.startswith('lidar2d') for t in tags))

    def test_전부_받기도_된다(self):
        from eagleeye_scenario.capture.__main__ import pick_sensors
        tags = [W.sensor_tag(s)
                for s in pick_sensors(W.default_sensor_file(), keep_all=True)]
        self.assertIn('radar-5', tags)


class Capture(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.capture = None

    def tearDown(self):
        if self.capture is not None:
            self.capture.close()
        self.tmp.cleanup()

    def test_패킷을_원본_그대로_적는다(self):
        port = free_port()
        self.capture = UdpCapture([sensor('SENSOR_TYPE_LIDAR3D', 1, port)],
                                  self.tmp.name)
        payloads = [b'\x01\x02\x03', b'MOR' + b'\xff' * 40, b'x' * 1200]
        send(port, payloads, spacing=0.01)
        self.assertTrue(settle(self.capture, 'lidar3d-1', 3))
        self.capture.close()

        path = os.path.join(self.tmp.name, 'target_measurements', 'lidar3d-1.bin')
        got = read_packets(path)
        self.assertEqual([p for _, p in got], payloads)
        # 시각은 epoch ns 이고 단조 증가한다 — gt.csv 의 t_sim_us*1000 과 붙는다
        stamps = [ts for ts, _ in got]
        self.assertEqual(stamps, sorted(stamps))
        self.assertGreater(stamps[0], 1_600_000_000_000_000_000)

    def test_한_패킷도_못_받으면_파일을_만들지_않되_줄은_남긴다(self):
        port = free_port()
        self.capture = UdpCapture([sensor('SENSOR_TYPE_CAMERA', 4, port)],
                                  self.tmp.name)
        summary = self.capture.close()
        path = os.path.join(self.tmp.name, 'target_measurements', 'camera-4.bin')
        self.assertFalse(os.path.exists(path), '0 바이트 파일을 남기면 안 된다')
        self.assertIn('camera-4', summary['sensors'])
        self.assertEqual(summary['sensors']['camera-4']['packets'], 0)
        self.assertIsNone(summary['sensors']['camera-4']['file'])

    def test_누락_구간을_적는다(self):
        port = free_port()
        # 주기 0.02 s → 누락 임계 0.06 s
        self.capture = UdpCapture(
            [sensor('SENSOR_TYPE_IMU', 3, port, period=0.02)], self.tmp.name)
        send(port, [b'a'])
        self.assertTrue(settle(self.capture, 'imu-3', 1))
        time.sleep(0.25)                        # 임계값보다 길게 끊는다
        send(port, [b'b'])
        self.assertTrue(settle(self.capture, 'imu-3', 2))
        summary = self.capture.close()

        info = summary['sensors']['imu-3']
        self.assertEqual(info['packets'], 2)
        self.assertEqual(len(info['gaps']), 1, '누락 구간을 못 잡았다')
        gap = info['gaps'][0]
        self.assertGreater(gap['ms'], 60.0)
        self.assertGreater(gap['to_ns'], gap['from_ns'])
        self.assertAlmostEqual(info['gap_threshold_ms'], 60.0, places=1)

    def test_요약에_통계가_담긴다(self):
        port = free_port()
        self.capture = UdpCapture([sensor('SENSOR_TYPE_GPS', 2, port)],
                                  self.tmp.name)
        send(port, [b'$GPGGA,1' for _ in range(5)], spacing=0.02)
        self.assertTrue(settle(self.capture, 'gps-2', 5))
        summary = self.capture.close()

        info = summary['sensors']['gps-2']
        self.assertEqual(info['packets'], 5)
        self.assertEqual(info['bytes'], 5 * len(b'$GPGGA,1'))
        self.assertEqual(info['file'], 'gps-2.bin')
        self.assertIsNotNone(info['measured_hz'])
        self.assertEqual(summary['errors'], [])


class BadConfig(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.tmp.cleanup()

    def test_dest_와_host_가_같으면_원인을_말한다(self):
        # 실측 — RADAR 가 이 상태였고 패킷이 하나도 오지 않았다
        bad = {'type': 'SENSOR_TYPE_RADAR', 'unique_id': 5, 'period': 0.05,
               'udp': {'destinationPort': 9090, 'hostPort': 9090}}
        capture = UdpCapture([bad], self.tmp.name)
        capture.close()
        self.assertEqual(len(capture.errors), 1)
        self.assertIn('9090', capture.errors[0])
        self.assertIn('destinationPort', capture.errors[0])
        self.assertEqual(capture.streams, {}, '받을 수 없는 센서를 열면 안 된다')

    def test_포트가_겹치면_뒤엣것을_건너뛴다(self):
        port = free_port()
        capture = UdpCapture([sensor('SENSOR_TYPE_GPS', 2, port),
                              sensor('SENSOR_TYPE_IMU', 3, port)], self.tmp.name)
        capture.close()
        self.assertEqual(list(capture.streams), ['gps-2'])
        self.assertEqual(len(capture.errors), 1)
        self.assertIn('겹친다', capture.errors[0])


class SummaryFile(unittest.TestCase):

    def test_요약을_context_에_쓴다(self):
        from eagleeye_scenario.capture.udp_capture import capture_summary
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'context', 'capture_summary.json')
            self.assertTrue(capture_summary(path, {'sensors': {}, 'errors': []}))
            with io.open(path, encoding='utf-8') as f:
                self.assertEqual(json.load(f), {'sensors': {}, 'errors': []})


if __name__ == '__main__':
    unittest.main()


class Process(unittest.TestCase):
    """실제로 프로세스를 띄워 본다. 시나리오 노드가 하는 것과 같은 방식이다."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.proc = None

    def tearDown(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(timeout=5)
        self.tmp.cleanup()

    def spawn(self, sensors_path):
        import subprocess
        self.proc = subprocess.Popen(
            # `--stop-on-stdin` 은 시나리오 노드가 쓰는 경로다. 테스트도 같은
            # 경로를 밟아야 한다.
            [sys.executable, '-m', 'eagleeye_scenario.capture',
             '--out', self.tmp.name, '--sensors', sensors_path,
             '--stop-on-stdin'],
            cwd=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True)
        return self.proc

    def test_READY_를_내고_stdin_종료에_요약을_남긴다(self):
        port = free_port()
        cfg = {'GPSList': [{'m_SensorUniqueID': 2,
                            'pos': {'x': 0, 'y': 0, 'z': 0},
                            'rot': {'roll': 0, 'pitch': 0, 'yaw': 0},
                            'gc': {'sensorName': 'gps', 'sensorPeriod': 0.1,
                                   'udpConfig': {'destinationPort': port,
                                                 'hostPort': port + 1000}}}]}
        path = os.path.join(self.tmp.name, 'sensors.json')
        with io.open(path, 'w', encoding='utf-8') as f:
            json.dump(cfg, f)

        proc = self.spawn(path)
        line = proc.stdout.readline()
        self.assertTrue(line.startswith('READY '), '준비 신호가 없다: %r' % line)
        self.assertEqual(json.loads(line[6:]), ['gps-2'])

        # READY 뒤에 보낸 것은 한 패킷도 잃지 않아야 한다
        send(port, [b'$GPGGA,%d' % i for i in range(20)], spacing=0.005)
        # **stdin 을 닫아서 세운다.** terminate() 는 윈도우에서 시그널 핸들러를
        # 건너뛰어 요약이 안 남는다 (`runner._stop_capture` 참고).
        proc.stdin.close()
        proc.wait(timeout=10)

        out = os.path.join(self.tmp.name, 'context', 'capture_summary.json')
        self.assertTrue(os.path.isfile(out), 'capture_summary.json 이 없다')
        with io.open(out, encoding='utf-8') as f:
            summary = json.load(f)
        self.assertEqual(summary['sensors']['gps-2']['packets'], 20)
        self.assertEqual(summary['errors'], [])

        packets = read_packets(os.path.join(self.tmp.name, 'ego', 'gps-2.bin'))
        self.assertEqual(len(packets), 20)

    def test_부모가_죽으면_따라_죽는다(self):
        # 고아 캡처가 포트를 물고 있으면 다음 run 이 조용히 0 패킷이 된다
        port = free_port()
        cfg = {'IMUList': [{'m_SensorUniqueID': 3,
                            'pos': {'x': 0, 'y': 0, 'z': 0},
                            'rot': {'roll': 0, 'pitch': 0, 'yaw': 0},
                            'ic': {'sensorName': 'imu', 'sensorPeriod': 0.05,
                                   'udpConfig': {'destinationPort': port,
                                                 'hostPort': port + 1000}}}]}
        path = os.path.join(self.tmp.name, 'sensors.json')
        with io.open(path, 'w', encoding='utf-8') as f:
            json.dump(cfg, f)

        proc = self.spawn(path)
        self.assertTrue(proc.stdout.readline().startswith('READY '))
        proc.stdin.close()                      # 부모가 사라진 것과 같다
        proc.wait(timeout=10)
        self.assertIsNotNone(proc.poll())


class Spawn(unittest.TestCase):
    """시나리오 노드가 실제로 쓰는 기동 경로. **다른 cwd 에서도 떠야 한다.**

    `-m eagleeye_scenario.capture` 는 패키지의 **부모**가 sys.path 에 있어야
    한다. 이걸 cwd 로 맞추려다 패키지 자신을 가리켜 기동에 실패한 적이 있다.
    """

    def test_아무_디렉터리에서나_기동된다(self):
        import subprocess

        from eagleeye_scenario.runtime import runner as runner_mod

        # `runner._start_capture` 와 **같은 계산**이어야 한다
        parent = os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.realpath(runner_mod.__file__))))
        self.assertTrue(os.path.isdir(os.path.join(parent, 'eagleeye_scenario')),
                        'sys.path 에 넣을 경로가 패키지의 부모가 아니다: %s' % parent)

        env = dict(os.environ)
        env['PYTHONPATH'] = os.pathsep.join(
            [parent] + ([env['PYTHONPATH']] if env.get('PYTHONPATH') else []))
        with tempfile.TemporaryDirectory() as elsewhere:
            proc = subprocess.run(
                [sys.executable, '-m', 'eagleeye_scenario.capture',
                 '--out', elsewhere, '--list'],
                cwd=elsewhere, env=env, capture_output=True, text=True,
                timeout=60)
            self.assertEqual(proc.returncode, 0,
                             '기동 실패: %s' % (proc.stderr or proc.stdout))
            self.assertIn('lidar3d-1', proc.stdout)


class Lifecycle(unittest.TestCase):
    """`runner._start_capture` / `_stop_capture` 를 실제 프로세스로 돌린다.

    정지 경로에 교착이 있으면 여기서 드러난다 — 캡처가 끝내면서 내는 요약 줄을
    부모가 안 읽으면 파이프가 차서 캡처가 쓰기에서 멈춘다.
    """

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.tmp.cleanup()

    def runner_with_run_dir(self):
        from eagleeye_scenario.runtime.runner import ScenarioRunner

        class FakeSim:
            def soft(self, *a, **k):
                return None

        run = ScenarioRunner(FakeSim())
        run.log = lambda _m: None

        class FakeRecorder:
            ok = True
            dir = self.tmp.name
            started = time.monotonic()

            def event(self, *a, **k):
                pass

        run.recorder = FakeRecorder()
        return run

    def test_띄우고_세우면_요약이_남는다(self):
        run = self.runner_with_run_dir()
        run._start_capture()
        self.assertIsNotNone(run.capture_proc, '캡처를 띄우지 못했다')
        started = time.monotonic()
        run._stop_capture()
        elapsed = time.monotonic() - started
        self.assertLess(elapsed, 9.0, '정지에 %.1f초가 걸렸다 — 교착이다' % elapsed)

        out = os.path.join(self.tmp.name, 'context', 'capture_summary.json')
        self.assertTrue(os.path.isfile(out), 'capture_summary.json 이 없다')
        with io.open(out, encoding='utf-8') as f:
            summary = json.load(f)
        # 시뮬레이터가 없으니 패킷은 0 이지만 센서 줄은 전부 있어야 한다
        self.assertEqual(sorted(summary['sensors']),
                         ['camera-4', 'gps-2', 'imu-3', 'lidar3d-1'])

    def test_두_번_세워도_터지지_않는다(self):
        run = self.runner_with_run_dir()
        run._start_capture()
        run._stop_capture()
        run._stop_capture()
        self.assertIsNone(run.capture_proc)


class StdinStop(unittest.TestCase):
    """`--stop-on-stdin` 이 opt-in 이어야 한다.

    켜져 있는데 stdin 이 파이프도 터미널도 아니면(리다이렉션·스크립트) 시작하자마자
    EOF 로 읽혀 즉시 멈춘다. 오류가 나지 않아 **"MORAI 가 안 보낸다" 로 잘못
    읽힌다** — 실측에서 센서마다 딱 1 패킷만 남았다.
    """

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.port = free_port()
        cfg = {'IMUList': [{'m_SensorUniqueID': 3,
                            'pos': {'x': 0, 'y': 0, 'z': 0},
                            'rot': {'roll': 0, 'pitch': 0, 'yaw': 0},
                            'ic': {'sensorName': 'imu', 'sensorPeriod': 0.05,
                                   'udpConfig': {'destinationPort': self.port,
                                                 'hostPort': self.port + 1000}}}]}
        self.cfg_path = os.path.join(self.tmp.name, 'sensors.json')
        with io.open(self.cfg_path, 'w', encoding='utf-8') as f:
            json.dump(cfg, f)

    def tearDown(self):
        self.tmp.cleanup()

    def run_capture(self, extra_args, duration='3'):
        """stdin 이 EOF 인 상태로 돌린다 — 손으로 돌리는 것과 같다.

        패킷 수가 아니라 **얼마나 살아 있었는지**를 잰다. 패킷 수로 재면 부하에
        따라 값이 흔들리는 경쟁 조건 위에 단언을 세우게 된다.
        """
        import subprocess
        started = time.monotonic()
        proc = subprocess.Popen(
            [sys.executable, '-m', 'eagleeye_scenario.capture',
             '--out', self.tmp.name, '--sensors', self.cfg_path,
             '--duration', duration] + extra_args,
            cwd=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True)
        self.assertTrue(proc.stdout.readline().startswith('READY '))
        ready_at = time.monotonic()
        proc.wait(timeout=30)
        return ready_at - started, time.monotonic() - ready_at

    def test_기본값이면_duration_만큼_산다(self):
        # stdin 이 EOF 여도 --duration 을 채워야 한다. 이걸 못 지키면 손으로
        # 돌렸을 때 센서마다 딱 1 패킷만 남고, 오류가 없어 원인을 못 찾는다.
        _ready, alive = self.run_capture([], duration='3')
        self.assertGreater(alive, 2.0, '%.1f초만 살았다' % alive)

    def test_옵션을_켜면_stdin_EOF_에_바로_멈춘다(self):
        # 노드는 stdin 을 파이프로 쥐고 있으므로 이 경로가 맞다
        _ready, alive = self.run_capture(['--stop-on-stdin'], duration='10')
        self.assertLess(alive, 3.0, '%.1f초나 살았다 — 정지 신호를 못 봤다' % alive)
