"""CommandPump — 시뮬레이터 없이 시작 제동 · 송신 주기 · 감시 제동 · 실패 · 정지를 본다."""

import threading
import time

from eagleeye_morai_io.command_pump import BRAKE, CommandPump


class Recorder:
    """send 자리에 끼우는 가짜. 부른 시각과 명령을 쌓는다."""

    def __init__(self):
        self.calls = []
        self._lock = threading.Lock()

    def __call__(self, throttle, brake, steer_rad):
        with self._lock:
            self.calls.append((throttle, brake, steer_rad))
        return True


def test_first_command_is_brake():
    rec = Recorder()
    pump = CommandPump(rec, hz=100.0, stale_sec=10.0)
    pump.start()
    time.sleep(0.05)
    pump.stop()
    assert rec.calls[0] == BRAKE


def test_sends_latest_command_at_rate():
    rec = Recorder()
    pump = CommandPump(rec, hz=80.0, stale_sec=10.0)
    pump.set(0.5, 0.0, 0.1)
    pump.start()
    time.sleep(1.0)
    pump.stop()
    assert rec.calls[-1] == (0.5, 0.0, 0.1)
    # 80 Hz · 1초. 테스트 기계 부하를 감안해 넉넉히 본다
    assert 60 <= len(rec.calls) <= 90, len(rec.calls)
    assert pump.sent == len(rec.calls)


def test_stale_command_turns_into_brake():
    rec = Recorder()
    pump = CommandPump(rec, hz=100.0, stale_sec=0.2)
    pump.set(1.0, 0.0, 0.3)
    pump.start()
    time.sleep(0.5)
    pump.stop()
    assert (1.0, 0.0, 0.3) in rec.calls
    assert rec.calls[-1] == BRAKE
    assert pump.stale > 0


def test_send_failure_is_counted_not_raised():
    def boom(*_):
        raise RuntimeError('시뮬레이터 없음')

    pump = CommandPump(boom, hz=100.0)
    pump.start()
    time.sleep(0.1)
    assert pump.running
    pump.stop()
    assert pump.failed > 0
    assert pump.sent == 0


def test_stop_ends_thread():
    pump = CommandPump(Recorder(), hz=50.0)
    pump.start()
    assert pump.running
    pump.stop()
    assert not pump.running


def test_rejects_non_positive_rate():
    try:
        CommandPump(Recorder(), hz=0.0)
    except ValueError:
        return
    raise AssertionError('hz=0 을 받아들였다')
