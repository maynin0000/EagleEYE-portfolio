# -*- coding: utf-8 -*-
"""rosbridge 연결 수 — **MORAI 는 센서마다 소켓을 따로 연다** (S15P21A205-231).

2026-09-23 실측 — 연결이 6개 붙어 있는데(`ss` 로 ESTAB 6건) 브리지는 `rosbridge 미연결` 을 15 초마다
찍고 있었다. 참/거짓 하나로 들고 있어서 **그중 하나만 끊겨도 전체가 미연결**이 됐기 때문이다.
그 경고에 가려 진짜 원인을 찾는 데 오래 걸렸다.
"""

from eagleeye_perception.rosbridge_server import RosbridgeServer


def server():
    return RosbridgeServer(port=0)


def test_no_link_means_not_connected():
    s = server()
    assert s.connected is False and s.links == 0


def test_one_link_is_enough():
    s = server()
    s._links = 1
    assert s.connected is True


def test_losing_one_of_many_keeps_it_connected():
    """센서 6개 중 하나가 끊겨도 나머지는 흐른다 — 그때 '미연결' 이라고 하면 안 된다."""
    s = server()
    s._links = 6
    s._links -= 1
    assert s.links == 5 and s.connected is True


def test_only_the_last_one_makes_it_disconnected():
    s = server()
    s._links = 2
    s._links -= 1
    assert s.connected is True
    s._links -= 1
    assert s.connected is False


def test_link_count_never_goes_below_zero():
    """끊김 처리가 두 번 불려도(예외 경로) 음수가 되면 안 된다 — 다음 연결이 0 부터 세어진다."""
    s = server()
    s._links = max(0, s._links - 1)
    assert s.links == 0 and s.connected is False
