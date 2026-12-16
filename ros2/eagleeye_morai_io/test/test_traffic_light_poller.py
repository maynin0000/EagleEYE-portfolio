"""TrafficLightPoller — 교차로 제어기를 한 바퀴 읽고 빠진 차량 신호는 id 로 읽어 스냅숏을 바꾼다. 가짜 read 로 본다."""

import threading

import pytest

from eagleeye_morai_io.traffic_light_poller import GIVE_UP_AFTER, TrafficLightPoller


def test_poll_merges_intersections_and_counts_failures():
    table = {'I1': [('C1', 16), ('C2', 1)], 'I2': None, 'I3': [('C3', 48)]}
    poller = TrafficLightPoller(table.get, ['I1', 'I2', 'I3'])
    assert poller.snapshot() is None
    assert poller.poll_once() == {'C1': 16, 'C2': 1, 'C3': 48}
    snap = poller.snapshot()
    assert (snap.lights, snap.round, snap.by_id, poller.failed) == ({'C1': 16, 'C2': 1, 'C3': 48}, 1, (), 1)


def test_lights_missing_from_controllers_are_read_by_id():
    # 로컬 MGeo 의 제어기를 시뮬레이터가 모르면 신호 0개가 온다 — 그 신호는 id 로 읽는다
    table = {'I1': [('C1', 16)], 'I8': []}
    singles = {'C40': 16, 'C46': 1}
    poller = TrafficLightPoller(table.get, ['I1', 'I8'], read_light=singles.get, lights=['C1', 'C40', 'C46'])
    assert poller.poll_once() == {'C1': 16, 'C40': 16, 'C46': 1}
    assert poller.snapshot().by_id == ('C40', 'C46') and poller.failed == 0


def test_light_unknown_to_the_simulator_is_given_up_after_repeated_misses():
    table = {'I1': [('C1', 16)]}
    poller = TrafficLightPoller(table.get, ['I1'], read_light={}.get, lights=['C1', 'C99'])
    for _ in range(GIVE_UP_AFTER):
        poller.poll_once()
    assert poller.given_up == {'C99'} and poller.failed == GIVE_UP_AFTER
    poller.poll_once()
    assert poller.failed == GIVE_UP_AFTER                   # 더 묻지 않는다


def test_no_give_up_while_the_simulator_does_not_answer_at_all():
    poller = TrafficLightPoller(lambda iid: None, ['I1'], read_light=lambda lid: None, lights=['C1'])
    for _ in range(GIVE_UP_AFTER + 2):
        assert poller.poll_once() == {}
    assert poller.given_up == set() and poller.snapshot() is None


def test_exception_is_a_failure_and_all_failed_keeps_the_last_snapshot():
    answers = {'I1': [('C1', 16)]}

    def read(iid):
        if iid not in answers:
            raise RuntimeError('deadline exceeded')
        return answers[iid]

    poller = TrafficLightPoller(read, ['I1', 'I2'])
    poller.poll_once()
    answers.clear()
    assert poller.poll_once() == {}
    assert poller.snapshot().round == 1 and poller.failed == 3


def test_rejects_non_positive_rate():
    with pytest.raises(ValueError):
        TrafficLightPoller(lambda iid: [], ['I1'], hz=0.0)


def test_thread_keeps_reading_until_stopped():
    enough = threading.Event()
    calls = []

    def read(iid):
        calls.append(iid)
        if len(calls) >= 3:
            enough.set()
        return [('C1', 1)]

    poller = TrafficLightPoller(read, ['I1'], hz=100.0)
    poller.start()
    try:
        assert enough.wait(2.0)
    finally:
        poller.stop()
    assert not poller.running and poller.snapshot().round >= 3
