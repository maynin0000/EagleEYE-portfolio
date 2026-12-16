#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""센서 UDP 진단 — "MORAI 가 안 보내는가" 와 "우리가 못 받는가" 를 가른다.

    cd tools/morai-grpc-tester
    ./.venv/Scripts/python.exe ../../ros2/eagleeye_scenario/test/probe_sensor_udp.py

run `20260916-121159` 에서 센서가 0 패킷이었다. 설정은 맞았다 — 관리 페이지가
남긴 `context/sensors.json` 이 MORAI GUI 값과 정확히 일치했고(카메라 640x480
FOV 90, GNSS 10 Hz), 캡처는 네 포트를 전부 바인드했으며 오류도 없었다.
**시뮬레이터가 UDP 를 한 패킷도 보내지 않았다.**

이 스크립트는 시나리오 노드를 빼고 같은 조건을 만든다. 순서대로 확인한다.

    [1] gRPC 로 붙는가 · 어떤 센서가 붙어 있는가   (GetSensorInfos)
    [2] 포트를 그냥 듣기만 해도 오는가             ← 여기서 오면 노드 문제다
    [3] LoadSensorFile 을 부르면 오는가            ← 오면 수동 조작을 없앨 수 있다
    [4] 사람이 Disconnect -> Connect 를 누르면 오는가

**[4] 에서만 온다면 MORAI 의 알려진 함정이다.** UI 는 "연결됨" 으로 보이지만
소켓은 끊겨 있는 상태가 된다 — 시뮬레이션을 다시 시작하면 센서가 새로 만들어져
그전에 눌러 둔 Connect 가 무효가 된다 (`docs/데이터수집-사용법.md` §2-3 에
레이더로 같은 것을 겪었다).

어느 단계에서 패킷이 오는지가 곧 고칠 자리다.
"""
from __future__ import annotations

import argparse
import os
import socket
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve()
PKG = HERE.parents[1]
REPO = HERE.parents[3]
TESTER = REPO / 'tools' / 'morai-grpc-tester'
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(TESTER))
sys.path.insert(0, str(TESTER / 'scenarios'))

for _s in (sys.stdout, sys.stderr):
    if hasattr(_s, 'reconfigure'):
        _s.reconfigure(encoding='utf-8', errors='replace')

from eagleeye_scenario.capture.__main__ import pick_sensors      # noqa: E402
from eagleeye_scenario.sim import world as W                     # noqa: E402
from eagleeye_scenario.sim.client import SENSOR, SimClient       # noqa: E402


def listen(sensors, seconds, label):
    """포트를 듣고 센서별 패킷 수를 센다. 캡처와 같은 방식으로 바인드한다."""
    socks = {}
    for sn in sensors:
        tag = W.sensor_tag(sn)
        port = (sn.get('udp') or {}).get('destinationPort')
        if not port:
            continue
        try:
            sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sk.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
            sk.setblocking(False)
            sk.bind(('0.0.0.0', int(port)))
            socks[tag] = (sk, int(port))
        except OSError as exc:
            print('    %-12s 포트 %s 바인드 실패 — %s' % (tag, port, exc))

    counts = {tag: 0 for tag in socks}
    deadline = time.monotonic() + seconds
    print('    %s — %.0f초 듣는다...' % (label, seconds))
    while time.monotonic() < deadline:
        got = False
        for tag, (sk, _port) in socks.items():
            while True:
                try:
                    sk.recv(65535)
                except (BlockingIOError, OSError):
                    break
                counts[tag] += 1
                got = True
        if not got:
            time.sleep(0.005)

    for sk, _port in socks.values():
        sk.close()
    return counts


def report(counts):
    total = sum(counts.values())
    for tag in sorted(counts):
        mark = 'OK ' if counts[tag] else '   '
        print('      %s %-12s %6d 패킷' % (mark, tag, counts[tag]))
    return total


def main(argv=None):
    p = argparse.ArgumentParser(description='MORAI 센서 UDP 진단')
    p.add_argument('--seconds', type=float, default=5.0, help='단계별 청취 시간')
    p.add_argument('--sensors', default=None, help='sensor_revise.json 경로')
    p.add_argument('--target', default=None, help='gRPC 주소 (기본: 자동 탐색)')
    p.add_argument('--skip-manual', action='store_true',
                   help='[4] 사람 조작 단계를 건너뛴다')
    args = p.parse_args(argv)

    path = args.sensors or W.default_sensor_file()
    if not path:
        print('센서 구성 파일을 찾지 못했다')
        return 2
    sensors = pick_sensors(path)
    print('센서 구성 : %s' % path)
    for sn in sensors:
        print('    %-12s dest %s  host %s'
              % (W.sensor_tag(sn), (sn.get('udp') or {}).get('destinationPort'),
                 (sn.get('udp') or {}).get('hostPort')))
    print()

    # [1] gRPC
    print('[1] gRPC 연결과 부착된 센서')
    sim = SimClient(target=args.target)
    if not sim.ping(timeout=3.0):
        print('    시뮬레이터에 붙지 못했다. MORAI 가 켜져 있는지 확인할 것')
        return 1
    print('    붙었다 — %s' % sim.target)
    print('    버전 : %s' % sim.version())
    try:
        states = sim.states(timeout=3.0)
        print('    차량 : %s' % (', '.join(states) or '없음'))
        for vid in states:
            infos = sim.soft(SENSOR + 'GetSensorInfos',
                             {'id': {'value': str(vid)},
                              'object_type': 'OBJECT_TYPE_VEHICLE',
                              'client_key': sim.key}, timeout=3.0) or {}
            values = infos.get('values') or []
            print('      차량 %s 에 센서 %d 개' % (vid, len(values)))
    except Exception as exc:                    # noqa: BLE001
        print('    센서 조회 실패 — %s' % exc)
    print()

    # [2] 그냥 듣기
    print('[2] 듣기만 한다 (시나리오 노드 없이)')
    counts = listen(sensors, args.seconds, '아무것도 하지 않고')
    if report(counts):
        print('\n  => MORAI 는 보내고 있다. 시나리오 노드 쪽에서 막힌 것이다.')
        return 0
    print('    한 패킷도 안 온다')
    print()

    # [3] LoadSensorFile
    print('[3] LoadSensorFile 로 센서 구성을 다시 읽힌다')
    print('    보내는 경로 : %s' % os.path.abspath(path))
    res = sim.soft(SENSOR + 'LoadSensorFile',
                   {'value': os.path.abspath(path)}, timeout=10.0)
    print('    응답 : %r' % (res,))
    counts = listen(sensors, args.seconds, 'LoadSensorFile 뒤')
    if report(counts):
        print('\n  => LoadSensorFile 로 살아난다. **수동 조작을 없앨 수 있다** —')
        print('     시나리오 노드의 센서 부착 단계에서 이것을 부르면 된다.')
        return 0
    print('    여전히 안 온다')
    print()

    if args.skip_manual:
        return 1

    # [4] 사람 조작
    print('[4] 사람이 MORAI 에서 눌러야 하는가')
    print('    MORAI Sensor Properties 에서 **각 센서마다**')
    print('    Network Setting 의 Disconnect -> Connect 를 지금 누를 것')
    try:
        input('    다 눌렀으면 Enter: ')
    except (EOFError, KeyboardInterrupt):
        return 1
    counts = listen(sensors, args.seconds, '수동 연결 뒤')
    if report(counts):
        print('\n  => MORAI 의 알려진 함정이다. UI 는 연결됨으로 보이지만 소켓이')
        print('     끊겨 있었다. 시뮬레이션 재시작이 센서를 새로 만들기 때문이다.')
        print('     노드가 이것을 감지해 관리 페이지에서 알려 줘야 한다.')
        return 0

    print('\n  => 네 단계 모두 0 패킷이다. 다음을 의심할 것')
    print('     - MORAI 가 다른 PC 에서 돈다 (destination IP 가 127.0.0.1 이다)')
    print('     - 방화벽이 UDP 를 막는다')
    print('     - 센서가 붙은 차량이 우리가 보는 차량이 아니다')
    return 1


if __name__ == '__main__':
    sys.exit(main())
