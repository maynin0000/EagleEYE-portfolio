# -*- coding: utf-8 -*-
"""캡처 프로세스 진입점.

시나리오 노드가 띄우고 내린다. 손으로 확인할 수도 있다.

    python -m eagleeye_scenario.capture --out ros2/runs/20260916-143329-scenario
    python -m eagleeye_scenario.capture --out /tmp/x --duration 10 --list

**정지는 stdin 을 닫아서 한다.** SIGTERM 도 받지만 그쪽은 윈도우에서 동작하지
않는다 — `Popen.terminate()` 가 `TerminateProcess` 로 가서 파이썬 시그널 핸들러가
아예 돌지 않고, 요약을 쓰지 못한 채 죽는다. stdin 경로는 두 OS 가 같고 부모가
갑자기 사라졌을 때도 같은 방식으로 동작한다.

요약(`context/capture_summary.json`)이 없으면 누락 구간을 알 수 없고, 그런
데이터로는 AI 가 `valid_mask` 를 채울 수 없다. 검증기가 그 run 을 잡아낸다.

종료할 때 요약을 stdout 으로 한 줄 JSON 으로도 내보낸다. 부모가 파일을 기다리지
않고 바로 읽을 수 있게 하기 위한 것이다.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time

from ..sim import world as W
from .udp_capture import UdpCapture, capture_summary


def _use_utf8():
    """출력 인코딩을 UTF-8 로 고정한다.

    윈도우 python 의 기본 stderr 는 cp949 라, WSL 쪽에서 파일로 받아 UTF-8 로
    읽으면 글자가 깨져 **오류 메시지를 못 읽는다.** 환경변수(`PYTHONIOENCODING`)
    로는 못 고친다 — WSL 은 환경변수를 윈도우 프로세스로 넘기지 않는다.
    """
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            try:
                stream.reconfigure(encoding='utf-8', errors='replace')
            except Exception:                  # noqa: BLE001
                pass


def build_parser():
    p = argparse.ArgumentParser(
        prog='python -m eagleeye_scenario.capture',
        description='MORAI 센서 UDP 원본을 run 디렉터리에 받아 적는다')
    p.add_argument('--out', required=True,
                   help='run 디렉터리. 아래에 ego/ · target_measurements/ · '
                        'context/ 를 만든다')
    p.add_argument('--sensors', default=None,
                   help='sensor_revise.json 경로. 기본은 레포의 것')
    p.add_argument('--bind', default='0.0.0.0', help='바인드 IP')
    p.add_argument('--duration', type=float, default=0.0,
                   help='초. 0 이면 정지 신호가 올 때까지')
    p.add_argument('--all-sensors', action='store_true',
                   help='2D LiDAR · Radar 까지 전부 받는다. 기본은 AI 파트가 쓰는 '
                        '4종(Camera · 3D LiDAR · GPS · IMU)만')
    p.add_argument('--list', action='store_true',
                   help='무엇을 받을지만 보이고 끝낸다')
    p.add_argument('--stop-on-stdin', action='store_true',
                   help='stdin 이 닫히면 정지한다. **시나리오 노드가 쓰는 경로다.** '
                        '손으로 돌릴 때는 켜지 말 것 — 터미널에서 stdin 이 이미 '
                        'EOF 면 시작하자마자 멈춘다')
    return p


def pick_sensors(path, keep_all=False):
    sensors = W.load_sensor_config(path)
    if keep_all:
        return sensors
    # 2D LiDAR 와 Radar 는 쓰지 않는다 (`sim/world.py:CAPTURE_TYPES` 근거 참고).
    return [s for s in sensors if s['type'] in W.CAPTURE_TYPES]


def main(argv=None):
    _use_utf8()
    args = build_parser().parse_args(argv)

    path = args.sensors or W.default_sensor_file()
    if not path or not os.path.isfile(path):
        print('센서 구성 파일을 찾지 못했다: %s' % path, file=sys.stderr)
        return 2
    sensors = pick_sensors(path, args.all_sensors)
    if not sensors:
        print('받을 센서가 없다: %s' % path, file=sys.stderr)
        return 2

    if args.list:
        for sn in sensors:
            udp = sn.get('udp') or {}
            print('%-12s port=%-6s period=%s'
                  % (W.sensor_tag(sn), udp.get('destinationPort'), sn.get('period')))
        return 0

    stop = threading.Event()

    def _stop(*_):
        stop.set()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    capture = UdpCapture(sensors, args.out, bind_ip=args.bind, log=_log)
    for problem in capture.errors:
        _log(problem)
    _log('센서 %d 개 수신 시작 — %s'
         % (len(capture.streams), ' · '.join(capture.streams)))

    # **바인드가 끝난 뒤에 READY 를 낸다.** 부모(시나리오 노드)는 이 줄을 보고
    # 주행을 시작한다. 이 신호가 없으면 프로세스가 뜨는 동안 나간 첫 패킷들이
    # 사라져 주행 첫머리가 빈다.
    ready = sorted(tag for tag, s in capture.streams.items()
                   if s.socket is not None)
    print('READY %s' % json.dumps(ready), flush=True)

    # 부모가 파이프를 닫으면(= 노드가 죽으면) 같이 끝난다. 고아 캡처가 남아
    # 포트를 물고 있으면 **다음 run 이 조용히 0 패킷이 된다.**
    #
    # **opt-in 이다.** 손으로 돌릴 때는 stdin 이 파이프도 터미널도 아닌 경우가
    # 많고(리다이렉션·스크립트), 그러면 `for _ in sys.stdin` 이 즉시 EOF 로
    # 끝나 시작하자마자 정지한다. 실측 — 그 상태로 `--duration 5` 를 주면
    # 센서마다 딱 1 패킷만 남았다. 오류도 나지 않아 "MORAI 가 안 보낸다" 로
    # 잘못 읽힌다.
    if args.stop_on_stdin:
        threading.Thread(target=_watch_stdin, args=(stop,), daemon=True).start()

    deadline = (time.monotonic() + args.duration) if args.duration > 0 else None
    try:
        while not stop.is_set():
            if deadline and time.monotonic() >= deadline:
                break
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass

    summary = capture.close()
    out = os.path.join(args.out, 'context', 'capture_summary.json')
    capture_summary(out, summary)
    for tag, info in summary['sensors'].items():
        _log('%-12s %6d 패킷 · %s · 누락 %d 구간'
             % (tag, info['packets'],
                ('%.2f Hz' % info['measured_hz']) if info['measured_hz'] else '- Hz',
                len(info['gaps'])))
    print(json.dumps(summary, ensure_ascii=False))
    return 0


def _watch_stdin(stop):
    try:
        for _ in sys.stdin:
            pass
    except Exception:                          # noqa: BLE001
        pass
    stop.set()


def _log(message):
    print('[capture] %s' % message, file=sys.stderr, flush=True)


if __name__ == '__main__':
    sys.exit(main())
