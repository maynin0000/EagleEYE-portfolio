"""신호 상태 조회기 — 교차로 제어기마다 신호 상태를 읽고, 제어기 응답에 없는 차량 신호는 id 로 하나씩 읽어
최신 스냅숏을 들고 있는다(S15P21A205-100).

**명령 펌프 · ROS 콜백과 다른 스레드에서 돈다.** K-City 교차로 제어기 7곳을 GetIntersectionTLInfo 로 차례로
읽으면 한 바퀴 11~20 ms 다(2026-09-15 실측 · 시뮬이 느려지면 더 걸린다). /control/cmd 콜백과 같은 그룹에서 부르면
그동안 명령 수신이 막힌다. 노드의 발행 타이머는 snapshot() 만 꺼낸다.

**제어기 응답에 없는 차량 신호는 id 로 읽는다.** 노드가 쓰는 로컬 MGeo(ros2/data/MgeoData)의 K-City 제어기 IntTL8 을
시뮬레이터는 모른다 — 신호 0개를 돌려준다. 거기 묶인 C119BS010040 · 046 · 047 은 순찰 코스 위 신호인데
GetTrafficLightInfo 로 id 를 주면 답한다(2026-09-15 실측). 맵 판본이 달라 생기는 빈틈이라 제어기 목록만 믿지 않는다.
시뮬레이터가 응답하는 바퀴(제어기를 하나라도 읽은 바퀴)에 id 로 세 번 연달아 못 읽은 신호는 시뮬레이터에 없는
것으로 보고 더 묻지 않는다 — 한 바퀴가 타임아웃만큼 늘지 않게.

제어기 하나가 실패하면 그 제어기 신호도 id 로 읽는다. 하나도 못 읽으면 스냅숏을 바꾸지 않는다 — 받는 쪽에서는
신호의 나이가 늘어 끊김이 된다.

gRPC 를 모른다. 읽는 함수를 받는다 — 시뮬레이터 없이 시험할 수 있게.
"""

import collections
import threading
import time

# at — 한 바퀴 읽기를 마친 시각(monotonic) · lights — {신호 id: 색 비트} · round — 몇 번째 스냅숏인지(1부터) ·
# by_id — 이번 바퀴에 제어기가 아니라 id 로 읽은 신호(정렬된 튜플)
Snapshot = collections.namedtuple('Snapshot', 'at lights round by_id')

# 시뮬레이터가 응답하는 바퀴에 id 로 이만큼 연달아 못 읽으면 더 묻지 않는다.
GIVE_UP_AFTER = 3


def _call(fn, arg):
    try:
        return fn(arg)
    except Exception:  # noqa: BLE001 — 조회 스레드가 죽으면 신호 상태가 끊긴다
        return None


class TrafficLightPoller:

    def __init__(self, read, intersections, hz=10.0, read_light=None, lights=()):
        """read(교차로 제어기 id) -> [(신호 id, 색 비트)] · read_light(신호 id) -> 색 비트. 실패면 None 을 돌려준다.

        lights 는 읽어야 할 차량 신호 id 다. 제어기 응답에 없으면 read_light 로 하나씩 읽는다.
        """
        if hz <= 0.0:
            raise ValueError(f'hz 는 양수여야 한다: {hz}')
        self._read = read
        self._read_light = read_light
        self.intersections = list(intersections)
        self.expected = list(lights)
        self._period = 1.0 / hz
        self._lock = threading.Lock()
        self._snapshot = None
        self._stop = threading.Event()
        self._thread = None
        self._misses = collections.Counter()    # 신호 id → 시뮬레이터가 응답하는 바퀴의 id 조회 연속 실패
        self.given_up = set()                   # 시뮬레이터에 없는 것으로 본 신호
        # 누적 횟수. 노드 상태 줄이 창마다 뺀다 — 쓰는 쪽은 조회 스레드 하나뿐이다.
        self.rounds = 0
        self.failed = 0
        self.last_round_ms = 0.0

    def poll_once(self):
        """한 바퀴 읽는다. 하나라도 읽었으면 스냅숏을 바꾼다. 읽은 신호를 돌려준다."""
        t0 = time.monotonic()
        lights = {}
        answered = False                         # 이번 바퀴에 제어기를 하나라도 읽었나
        for iid in self.intersections:
            got = _call(self._read, iid)
            if got is None:
                self.failed += 1
                continue
            answered = True
            lights.update(got)
        by_id = []
        if self._read_light is not None:
            for lid in self.expected:
                if lid in lights or lid in self.given_up:
                    continue
                color = _call(self._read_light, lid)
                if color is None:
                    self.failed += 1
                    if answered:
                        self._misses[lid] += 1
                        if self._misses[lid] >= GIVE_UP_AFTER:
                            self.given_up.add(lid)
                    continue
                self._misses[lid] = 0
                lights[lid] = color
                by_id.append(lid)
        done = time.monotonic()
        self.last_round_ms = (done - t0) * 1000.0
        if lights:
            self.rounds += 1
            with self._lock:
                self._snapshot = Snapshot(done, lights, self.rounds, tuple(sorted(by_id)))
        return lights

    def snapshot(self):
        """마지막 스냅숏. 아직 한 번도 못 읽었으면 None."""
        with self._lock:
            return self._snapshot

    def start(self):
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._run, name='traffic-light-poller', daemon=True)
            self._thread.start()

    def stop(self, timeout=1.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
            self._thread = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def _run(self):
        next_t = time.monotonic()
        while not self._stop.is_set():
            self.poll_once()
            next_t += self._period
            delay = next_t - time.monotonic()
            if delay > 0.0:
                self._stop.wait(delay)
            else:
                # 밀렸다(시뮬 응답 지연). 몰아 읽어 따라잡지 않고 지금부터 다시 센다.
                next_t = time.monotonic()
