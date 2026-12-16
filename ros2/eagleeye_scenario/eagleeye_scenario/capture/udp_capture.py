# -*- coding: utf-8 -*-
"""센서 UDP 포트를 그대로 받아 길이 접두 바이너리로 떨어뜨린다.

`collect_suspect.py` 의 `UdpCapture` 를 옮겨 왔고 **누락 구간 기록**을 더했다.
형식은 그대로다 — AI 파트의 `lidar_sample_data_adapter.py` 가 이미 이 형식을
읽는다.

    반복: <uint32 LE payload_len><uint64 LE host_epoch_ns><payload ...>

**패킷을 해석하지 않는다.** MORAI 의 카메라·LiDAR UDP 규격은 센서마다 다르고
빌드에 따라 바뀌므로 여기서는 원본을 잃지 않는 것만 책임진다. 형식을 유지해야
하는 이유는 호환 때문만이 아니다 — `ai/README.md` 가 "저장 데이터 Replay 와
실시간 입력이 같은 피처 계산 코드를 사용한다" 를 요구하므로, 저장본이 실시간
스트림과 같은 모양으로 재생돼야 한다.

## 왜 파일을 나눠 두는가

AI 검증 코드가 자차 상태와 대상 관측을 다른 디렉터리에서 연다.

    ego/                 GPS · IMU     — 자차 motion 보정
    target_measurements/ 3D LiDAR · Camera — 대상 차량 관측

Ego IMU·GPS 를 대상 차량의 가속도나 위치 정답처럼 쓰면 안 된다는 원칙이
디렉터리로 드러나 있다 (`기법3_..._v3.md` §5.8).
"""
from __future__ import annotations

import io
import json
import os
import socket
import struct
import threading
import time

# 자차 상태냐 대상 관측이냐로 나눈다. `docs/RUN_ARTIFACT.md` 의 배치다.
EGO_TYPES = ('SENSOR_TYPE_GPS', 'SENSOR_TYPE_IMU')
TARGET_TYPES = ('SENSOR_TYPE_LIDAR3D', 'SENSOR_TYPE_CAMERA')

# 이보다 오래 끊기면 누락 구간으로 적는다. 센서 주기의 3배가 기본이고,
# 주기를 모르면 아래 값을 쓴다.
GAP_FACTOR = 3.0
DEFAULT_GAP_MS = 500.0

RECV_BUFFER = 8 << 20          # 8 MB. LiDAR 가 한 회전에 수백 패킷을 쏟는다
HEADER = struct.Struct('<IQ')


def subdir_for(sensor_type):
    """센서 타입 → run 안의 하위 디렉터리. 모르는 타입은 대상 관측으로 둔다."""
    if sensor_type in EGO_TYPES:
        return 'ego'
    return 'target_measurements'


class _Stream:
    """센서 하나. 소켓 하나, 파일 하나, 통계 하나."""

    def __init__(self, tag, port, path, gap_ns):
        self.tag = tag
        self.port = int(port)
        self.path = path
        self.gap_ns = int(gap_ns)
        self.socket = None
        self.packets = 0
        self.bytes = 0
        self.first_ns = None
        self.last_ns = None
        self.gaps = []
        self.error = None

    def bind(self, bind_ip):
        """**생성자에서 동기적으로 바인드한다.**

        스레드 안에서 바인드하면 `UdpCapture(...)` 가 돌아온 뒤에도 아직 소켓이
        없을 수 있다. UDP 는 받는 쪽이 없으면 조용히 버려지므로 그 사이에 온
        패킷이 사라진다 — 시나리오 노드는 캡처를 띄우자마자 주행을 시작하므로
        **주행 첫머리가 비는 형태로 나타난다.**

        바인드 실패도 여기서 바로 드러나 `errors` 에 담긴다.
        """
        try:
            sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sk.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, RECV_BUFFER)
            sk.settimeout(0.5)
            sk.bind((bind_ip, self.port))
        except OSError as exc:
            self.error = '포트 %d 바인드 실패: %s' % (self.port, exc)
            return False
        self.socket = sk
        return True

    def summary(self):
        span = ((self.last_ns - self.first_ns) / 1e9
                if self.first_ns and self.last_ns and self.last_ns > self.first_ns
                else 0.0)
        return {
            'tag': self.tag,
            'port': self.port,
            # 한 패킷도 못 받았으면 파일을 만들지 않지만 **줄은 남긴다.**
            # 줄이 없으면 왜 없는지 알 길이 없다.
            'file': (os.path.basename(self.path) if self.packets else None),
            'packets': self.packets,
            'bytes': self.bytes,
            'first_ns': self.first_ns,
            'last_ns': self.last_ns,
            'measured_hz': (round(self.packets / span, 2) if span > 0 else None),
            'gap_threshold_ms': round(self.gap_ns / 1e6, 1),
            'gaps': self.gaps,
            'error': self.error,
        }


class UdpCapture:
    """센서별로 스레드 하나씩 띄워 UDP 를 그대로 받아 적는다."""

    def __init__(self, sensors, out_dir, bind_ip='0.0.0.0', log=None):
        self.out = out_dir
        self.log = log or (lambda _msg: None)
        self.stop_flag = threading.Event()
        self.streams = {}
        self.errors = []
        self.threads = []

        seen = {}
        for sn in sensors:
            tag, port, problem = _plan(sn, seen)
            if problem:
                self.errors.append(problem)
            if not port:
                continue
            seen[port] = tag
            path = os.path.join(out_dir, subdir_for(sn['type']), tag + '.bin')
            os.makedirs(os.path.dirname(path), exist_ok=True)
            period = sn.get('period')
            gap_ns = ((float(period) * GAP_FACTOR * 1e9) if period
                      else DEFAULT_GAP_MS * 1e6)
            stream = _Stream(tag, port, path, gap_ns)
            # 소켓을 여기서 연다. 아래 스레드 시작 전에 전부 열려 있어야
            # `UdpCapture(...)` 가 돌아온 순간부터 한 패킷도 놓치지 않는다.
            if not stream.bind(bind_ip):
                self.errors.append('%s %s' % (tag, stream.error))
            # 바인드에 실패해도 **요약에는 남긴다.** 줄이 없으면 그 센서를
            # 왜 못 받았는지 사후에 알 길이 없다.
            self.streams[tag] = stream

        for stream in self.streams.values():
            if stream.socket is None:
                continue
            thread = threading.Thread(target=self._pump, args=(stream,),
                                      daemon=True)
            thread.start()
            self.threads.append(thread)

    def _pump(self, stream):
        sk = stream.socket
        fh = None
        try:
            while not self.stop_flag.is_set():
                try:
                    data = sk.recv(65535)
                except socket.timeout:
                    continue
                except OSError:
                    break
                now_ns = time.time_ns()
                if fh is None:
                    # 파일은 **첫 패킷이 올 때** 만든다. 한 패킷도 안 오는 센서가
                    # 0 바이트 파일을 남기면 "받았는데 비었다" 로 읽힌다.
                    fh = io.open(stream.path, 'wb')
                    stream.first_ns = now_ns
                elif now_ns - stream.last_ns > stream.gap_ns:
                    # AI 가 valid_mask 를 채우려면 **언제 끊겼는지**가 있어야
                    # 한다. 패킷 수만으로는 보간값과 실측을 구분할 수 없다
                    # (`ai/README.md` 「학습 데이터 구성」).
                    stream.gaps.append({
                        'from_ns': stream.last_ns,
                        'to_ns': now_ns,
                        'ms': round((now_ns - stream.last_ns) / 1e6, 1),
                    })
                fh.write(HEADER.pack(len(data), now_ns) + data)
                stream.last_ns = now_ns
                stream.packets += 1
                stream.bytes += len(data)
        finally:
            if fh is not None:
                fh.close()
            # 소켓은 `close()` 가 닫는다. 주인을 하나로 둬야 일찍 빠져나온
            # 스레드와 정지 경로가 서로 엇갈리지 않는다.

    def close(self, timeout=1.5):
        self.stop_flag.set()
        for thread in self.threads:
            thread.join(timeout=timeout)
        # 스레드가 시간 안에 안 끝났어도 소켓은 놓는다. 포트를 물고 있으면
        # 다음 run 이 조용히 0 패킷이 된다.
        for stream in self.streams.values():
            if stream.socket is not None:
                try:
                    stream.socket.close()
                except OSError:
                    pass
                stream.socket = None
        return self.summary()

    def summary(self):
        return {
            'sensors': {tag: s.summary() for tag, s in self.streams.items()},
            'errors': list(self.errors),
        }


def _plan(sensor, seen):
    """센서 하나에서 (태그, 포트, 문제) 를 뽑는다. 포트가 없으면 건너뛴다."""
    from ..sim.world import sensor_tag

    tag = sensor_tag(sensor)
    udp = sensor.get('udp') or {}
    dest = udp.get('destinationPort')
    host = udp.get('hostPort')

    if not dest:
        return tag, None, '%s UDP 목적지 포트가 없다 — 건너뜀' % tag
    dest = int(dest)
    if host and int(host) == dest:
        # 실측 — RADAR 가 이 상태였고 패킷이 하나도 오지 않았다. hostPort 는
        # 시뮬레이터가 **자기 송신 소켓으로 잡는** 포트라, 같으면 시뮬레이터가
        # 그 포트를 점유해 우리 바인드로는 아무것도 받을 수 없다.
        return tag, None, (
            '%s destinationPort 와 hostPort 가 모두 %d 다. 시뮬레이터가 그 포트를 '
            '점유하므로 수신은 0 이 된다 — MORAI 센서 설정에서 destinationPort 를 '
            '다른 값으로 바꿀 것' % (tag, dest))
    if dest in seen:
        return tag, None, '%s 포트 %d 가 %s 와 겹친다 — 건너뜀' % (tag, dest, seen[dest])
    return tag, dest, None


def capture_summary(path, summary):
    """`context/capture_summary.json` 으로 적는다."""
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with io.open(path, 'w', encoding='utf-8') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        return True
    except Exception:                          # noqa: BLE001
        return False
