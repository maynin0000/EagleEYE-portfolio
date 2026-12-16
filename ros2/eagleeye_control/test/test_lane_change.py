"""LaneChange — 가짜 트랙으로 요청 · 방향지시등 · 기다림 · 옮김 · 되돌림 · 강제 복귀 · SAFE-06 을 본다 (S15P21A205-129).

x 축 직선 400 m 경로 · 왼쪽 구간 100~300 m(옆 차로 3.5 m) · 8 m/s · 0.1 s 틱. 단계 3 이면 옮기는 길이는 32 m 다.
"""

import math

import pytest

from eagleeye_common import turn_signal
from eagleeye_common.lane_spans import LaneSpan
from eagleeye_control.driving import aggressiveness
from eagleeye_control.driving.lane_change import (IDLE, IDLE_COMMAND, KEEP, RETURN, RETURN_SIGNAL, SHIFT, SIGNAL,
                                                  LaneChange)
from eagleeye_control.driving.lane_occupancy import Track
from eagleeye_control.driving.path_frame import PathFrame

SPACING = 0.5
POINTS = [(i * SPACING, 0.0) for i in range(801)]
FRAME = PathFrame(POINTS, False, SPACING)
P3 = aggressiveness.profile(3)
SPAN = LaneSpan(100.0, 300.0, 'left', tuple([3.5] * 401), SPACING, ('A',))
V = 8.0


def car(ego_s, rel, lateral, speed=V, known=True):
    return Track(ego_s + rel, lateral, speed, 0.0, 5, 'lidar', known)


class Drive:
    """자차를 경로 위로 일정 속도로 민다. log — (시각, s, 명령, 자차 자리 옆 거리)."""

    def __init__(self, s):
        self.lc = LaneChange([SPAN], len(POINTS) * SPACING, False)
        self.s, self.now, self.log = s, 0.0, []

    def step(self, tracks=(), observe=False):
        found = tracks(self.s) if callable(tracks) else tracks
        cmd = self.lc.update(self.now, self.s, V, found, FRAME, int(round(self.s / SPACING)), P3, observe)
        self.log.append((self.now, self.s, cmd, cmd.offset(0.0) if cmd.offset else 0.0))
        self.s += V * 0.1
        self.now += 0.1
        return cmd

    def until(self, done, limit=3000, **kw):
        for _ in range(limit):
            cmd = self.step(**kw)
            if done(cmd):
                return cmd
        raise AssertionError(f'조건을 못 만났다 — s {self.s:.1f} · 상태 {self.lc.state}')

    def states(self):
        out = []
        for _, _, cmd, _ in self.log:
            if not out or out[-1] != cmd.state:
                out.append(cmd.state)
        return out

    def said(self, text):
        return any(text in line for _, line in self.lc.events)


def test_request_without_a_span_ahead_is_rejected():
    d = Drive(320.0)
    assert d.lc.request('left') and not d.lc.request('up')
    assert d.step() == IDLE_COMMAND and d.said('구간이 없다')


def test_requested_change_signals_shifts_keeps_and_returns():
    d = Drive(50.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP)
    assert d.log[-1][3] == pytest.approx(3.5)
    signal_at = next(s for _, s, c, _ in d.log if c.signal == turn_signal.LEFT)
    shift_at = next(s for _, s, c, _ in d.log if c.state == SHIFT)
    assert signal_at == pytest.approx(70.0, abs=1.0) and shift_at >= 100.0 and shift_at - signal_at >= 29.0
    d.lc.request('return')
    d.until(lambda c: c.state == IDLE)
    assert d.states() == [SIGNAL, SHIFT, KEEP, RETURN_SIGNAL, RETURN, IDLE]
    assert all(c.signal == turn_signal.RIGHT for _, _, c, _ in d.log if c.state in (RETURN_SIGNAL, RETURN))
    offsets = [o for *_, o in d.log]
    assert max(abs(b - a) for a, b in zip(offsets, offsets[1:])) < 0.3        # 옆 거리가 튀지 않는다


def test_waits_while_the_target_lane_is_occupied():
    d = Drive(90.0)
    d.lc.request('left')
    d.until(lambda c: c.state == SHIFT, tracks=lambda s: [car(s, 0.0, 3.4)] if s < 130.0 else [])
    assert d.s >= 130.0 and d.said('막힘 — 옆')


def test_gives_up_when_the_span_is_too_short():
    d = Drive(240.0)
    d.lc.request('left')
    assert d.step() == IDLE_COMMAND and d.said('모자란다')


def test_occupied_during_the_first_half_of_the_shift_goes_back():
    d = Drive(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == SHIFT)
    fast = lambda s: [car(s, -15.0, 3.5, speed=16.0)]                          # 뒤차 TTC 1.8 s
    cmd = d.until(lambda c: c.state == RETURN, tracks=fast, limit=5)
    assert cmd.signal == turn_signal.RIGHT and d.said('옮기다 되돌린다')
    d.until(lambda c: c.state == IDLE, tracks=fast)                            # 되돌림은 점유를 다시 보지 않는다


def test_forced_return_near_the_span_end_stops_inside_the_span_while_blocked():
    d = Drive(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP)
    blocker = lambda s: [car(s, 0.0, 0.2)]                                     # 경로 차로에 나란히 달린다
    d.until(lambda c: c.state == RETURN_SIGNAL, tracks=blocker)
    assert d.lc.forced and d.log[-1][1] >= 300.0 - (32.0 + 30.0 + 2.0) - 1.0
    for _ in range(40):
        cmd = d.step(tracks=blocker)
        assert cmd.state == RETURN_SIGNAL
        assert cmd.speed_cap == pytest.approx(math.sqrt(2.0 * 2.0 * max(0.0, 300.0 - 12.0 - 2.0 - d.log[-1][1])))
    d.until(lambda c: c.state == RETURN)                                       # 비키면 돌아간다
    for _ in range(5):
        assert d.step().speed_cap is None                                      # 복귀 램프 중에는 묶지 않는다


def test_safe06_allows_one_change_while_observing_and_forced_return_still_happens():
    d = Drive(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP, observe=True)
    assert d.lc.observe_changes == 1
    d.lc.request('return')
    d.step(observe=True)
    assert d.lc.state == KEEP and d.said('SAFE-06')
    d.until(lambda c: c.state == IDLE, observe=True)                           # 구간 끝 강제 복귀는 예외
    assert d.lc.observe_changes == 1
    d.lc.request('left')
    assert d.step(observe=True) == IDLE_COMMAND
    d.step(observe=False)
    assert d.lc.observe_changes == 0


def test_signal_runs_the_full_30_m_before_shifting_when_moving():
    d = Drive(150.0)                                                           # 구간 안에서 요청
    d.lc.request('left')
    d.until(lambda c: c.state == SHIFT)
    signal_at = next(s for _, s, c, _ in d.log if c.signal == turn_signal.LEFT)
    assert d.log[-1][1] - signal_at >= 29.5                                    # 8 m/s 면 5 s(40 m)보다 30 m 가 먼저 찬다


def test_cancel_before_the_shift_turns_the_signal_off():
    d = Drive(75.0)
    d.lc.request('left')
    assert d.step().signal == turn_signal.LEFT
    d.lc.request('cancel')
    assert d.step() == IDLE_COMMAND


def test_reset_drops_the_offset_at_once():
    d = Drive(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP)
    d.lc.reset(d.now, '판단 ABORT')
    assert d.step() == IDLE_COMMAND and d.said('판단 ABORT')


class Obeying(Drive):
    """상한을 **지키는** 주행 — 교착을 보려면 차가 실제로 서야 한다.

    위 Drive 는 상한과 무관하게 V 로 밀기 때문에, 상한 0 이 나와도 경로 위 거리가 계속 늘어
    램프가 끝나 버린다. 실차는 그렇지 않다.
    """

    def __init__(self, s):
        super().__init__(s)
        self.v = V

    def step(self, tracks=(), observe=False):
        found = tracks(self.s) if callable(tracks) else tracks
        cmd = self.lc.update(self.now, self.s, self.v, found, FRAME, int(round(self.s / SPACING)), P3, observe)
        self.log.append((self.now, self.s, cmd, cmd.offset(0.0) if cmd.offset else 0.0))
        self.v = V if cmd.speed_cap is None else min(V, cmd.speed_cap)
        self.s += self.v * 0.1
        self.now += 0.1
        return cmd


def test_a_forced_return_never_strands_the_car_at_zero():
    """**구간 안에 설 자리가 없으면 묶기를 푼다.**

    전에는 그때 상한 0 을 냈다. 그러면 차가 서고 — 서면 경로 위 거리 x 가 안 늘고 — x 가 안
    늘면 `room` 이 영원히 음수이고 램프도 `done(x)` 이 되지 않는다. 스스로 못 빠져나온다.

    2026-09-24 KIAPI 실측 — 앞차 뒤에 선 뒤 순찰로 돌아왔는데도
    `차선 옮기는 중 · 추월 복귀 중 · brk 1.00` 으로 56 초 넘게 멈춰 있었다.
    """
    d = Obeying(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP)
    blocker = lambda s: [car(s, 0.0, 0.2)]                  # 경로 차로를 계속 막는다
    d.until(lambda c: c.state == RETURN_SIGNAL, tracks=blocker)
    assert d.lc.forced

    # 막힌 채로 구간 끝까지 간다 — 설 자리가 사라지는 순간까지
    for _ in range(3000):
        cmd = d.step(tracks=blocker)
        if cmd.speed_cap is None:
            break
    else:
        raise AssertionError(f'묶기가 안 풀렸다 — s {d.s:.1f} · v {d.v:.2f} · 상태 {d.lc.state}')

    assert d.said('구간 안에 설 자리가 없다')
    assert not d.lc.forced
    # 그리고 실제로 다시 굴러가 옮김을 마친다 — 이게 교착이 없다는 증거다
    d.until(lambda c: c.state == IDLE, tracks=blocker)
    assert d.v > 0.0


def test_giving_up_the_stop_cap_is_said_once_not_every_tick():
    """**묶기를 푸는 말은 구간마다 한 번이다.**

    `_step_return_signal` 이 매 틱 `forced = forced or _near_end(...)` 로 다시 세우고
    `_stop_cap` 이 매 틱 그것을 풀며 로그를 찍으면, 같은 줄이 20 Hz 로 쏟아진다.
    2026-09-25 KIAPI 실측 — `구간 안에 설 자리가 없다` 가 0.4 s 에 10 줄 나왔다. 주행은
    멀쩡한데 로그가 묻혀서 **다른 문제를 못 본다.**
    """
    d = Obeying(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP)
    blocker = lambda s: [car(s, 0.0, 0.2)]
    d.until(lambda c: c.state == RETURN_SIGNAL, tracks=blocker)

    for _ in range(3000):
        if d.step(tracks=blocker).speed_cap is None:
            break
    for _ in range(200):                                    # 그 뒤로도 한참 더 굴린다
        d.step(tracks=blocker)

    said = [t for _, t in d.lc.events if '설 자리가 없다' in t]
    assert len(said) == 1, f'같은 말을 {len(said)} 번 했다 — 구간마다 한 번이어야 한다'


def test_obeying_drive_reproduces_the_old_deadlock_shape():
    """묶기를 안 풀면 어떤 모양이 되는지 못으로 박아 둔다 — 상한 0 이 이어지면 차가 못 움직인다."""
    d = Obeying(95.0)
    d.lc.request('left')
    d.until(lambda c: c.state == KEEP)
    d.lc.forced = True
    d.lc.span = LaneSpan(100.0, d.s + 1.0, 'left', tuple([3.5] * 401), SPACING, ('A',))
    cmd = d.step(tracks=lambda s: [car(s, 0.0, 0.2)])
    # 자리가 없으니 묶기를 풀고 None 을 낸다 — 0 을 내면 여기서 영영 선다
    assert cmd.speed_cap is None, '설 자리가 없는데 0 을 내면 교착이다'
