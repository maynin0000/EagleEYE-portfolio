"""gRPC 제어 명령 펌프 — 최신 명령을 고정 주기로 계속 보낸다.

**MORAI 는 ControlVehicle 한 번을 잠깐만 반영한다.** 제어 틱(10 Hz)마다 한 번씩
보내면 조향·스로틀이 지령의 일부만 먹는다. 같은 명령(throttle 0.3 · steer 0.2 rad ·
3초 · AUTO_MODE)을 송신 주기만 바꿔 잰 값이다(2026-09-13 K-City 직선) —

    송신 주기   실효 조향 ÷ 지령   가속 m/s²   비고
    10 Hz         (속도 부족)       +0.09      주행 중 89 표본 중앙값 0.20
    20 Hz            0.59           +0.24
    40 Hz            0.82           +0.60
    80 Hz            0.99           +0.94      호출 지연 2 ms · 실패 0

그래서 수신과 송신을 뗀다. /control/cmd 콜백은 set() 으로 최신 명령만 바꾸고, 이
스레드가 hz 로 보낸다. 콜백이 gRPC 응답을 기다리지 않게 되는 것은 덤이다.

**감시.** set() 이 stale_sec 넘게 없으면 제동을 보낸다. 제어 노드가 죽거나 멈췄는데
마지막 스로틀을 계속 밀어 넣으면 안 된다. 시작 명령도 제동이다.

gRPC 를 모른다. 보내는 함수(send)를 받는다 — 시뮬레이터 없이 시험할 수 있게.
"""

import threading
import time

BRAKE = (0.0, 1.0, 0.0)          # (throttle, brake, steer_rad)


class CommandPump:

    def __init__(self, send, hz=80.0, stale_sec=0.5):
        """send(throttle, brake, steer_rad) -> bool. 실패면 False 를 돌려준다."""
        if hz <= 0.0:
            raise ValueError(f'hz 는 양수여야 한다: {hz}')
        self._send = send
        self._period = 1.0 / hz
        self._stale_sec = stale_sec
        self._lock = threading.Lock()
        self._cmd = BRAKE
        self._at = time.monotonic()
        self._stop = threading.Event()
        self._thread = None
        # 누적 횟수. 노드 상태 줄이 읽는다 — 조향이 덜 먹을 때 실제 송신 주기가
        # 모자란 탓인지 가를 수 있어야 한다. 쓰는 쪽은 펌프 스레드 하나뿐이다.
        self.sent = 0
        self.failed = 0
        self.stale = 0

    def set(self, throttle, brake, steer_rad):
        with self._lock:
            self._cmd = (float(throttle), float(brake), float(steer_rad))
            self._at = time.monotonic()

    def start(self):
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._run, name='grpc-command-pump', daemon=True)
            self._thread.start()

    def stop(self, timeout=1.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
            self._thread = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def _current(self):
        with self._lock:
            cmd, at = self._cmd, self._at
        if time.monotonic() - at > self._stale_sec:
            self.stale += 1
            return BRAKE
        return cmd

    def _run(self):
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                ok = self._send(*self._current())
            except Exception:  # noqa: BLE001 — 스레드가 죽으면 명령 없이 굴러간다
                ok = False
            if ok:
                self.sent += 1
            else:
                self.failed += 1
            next_t += self._period
            delay = next_t - time.monotonic()
            if delay > 0.0:
                self._stop.wait(delay)
            else:
                # 밀렸다(시뮬 응답 지연). 몰아 보내 따라잡지 않고 지금부터 다시 센다.
                next_t = time.monotonic()
