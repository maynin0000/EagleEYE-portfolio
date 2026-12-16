# -*- coding: utf-8 -*-
"""제어의 첫 코스 생성과 판단 경로가 겹칠 때 — 판단 경로가 이긴다(2026-09-26 검토).

판단이 코스 표(route_code)로 곧바로 깐 코스를 보낸 사이 제어가 자기 순환 탐색(상암 수~수십 s)을 끝내고
그 위를 덮으면, 두 노드가 다른 길을 봐서 판단이 경로 이탈 ABORT 를 낸다. `_build_route` 만 떼어 부른다.
"""

import threading
import types

import pytest

pytest.importorskip('rclpy')

from eagleeye_control import control_node as cn  # noqa: E402


class Log:
    def __init__(self):
        self.said = []

    def info(self, text, **_):
        self.said.append(text)

    warn = error = info


def fake(route_chain=None):
    f = types.SimpleNamespace(route_error=None, route_chain=route_chain, _route_lock=threading.Lock(),
                              installed=[], log=Log())
    f.get_parameter = lambda name: types.SimpleNamespace(value='')
    f.get_logger = lambda: f.log
    f._install_route = lambda points, meta, src='', pose=None: f.installed.append(meta)
    return f


POSE = types.SimpleNamespace(position=types.SimpleNamespace(x=1.0, y=2.0), yaw=0.0)


def test_decision_route_arriving_during_the_search_wins(monkeypatch):
    f = fake()

    def slow_plan(*a, **k):
        f.route_chain = ['A', 'B']                      # 탐색하는 사이 on_route 가 판단 경로를 깔았다
        return [(0.0, 0.0)], {'chain': ['X']}

    monkeypatch.setattr(cn, 'plan_route', slow_plan)
    cn.ControlNode._build_route(f, POSE, 'perception')
    assert f.installed == [], '판단 경로를 덮으면 안 된다'
    assert any('버린다' in t for t in f.log.said)


def test_own_course_is_used_when_no_decision_route(monkeypatch):
    f = fake()
    monkeypatch.setattr(cn, 'plan_route', lambda *a, **k: ([(0.0, 0.0)], {'chain': ['X']}))
    cn.ControlNode._build_route(f, POSE, 'perception')
    assert f.installed == [{'chain': ['X']}]


def test_route_install_is_serialised_by_the_lock():
    """on_route 도 같은 잠금으로 설치한다 — 구조로 확인한다."""
    import inspect
    src = inspect.getsource(cn.ControlNode.on_route)
    assert 'with self._route_lock' in src


def test_own_route_waits_for_the_decision_route_first():
    """첫 pose 뒤 판단 경로를 기다린다 — 그 안에 오면 순환 탐색(상암 수십 s)을 아예 안 돈다."""
    f = fake()
    f._first_pose_at = None
    assert not cn.ControlNode._may_build_own_route(f, 100.0)
    assert not cn.ControlNode._may_build_own_route(f, 100.0 + cn.DECISION_ROUTE_WAIT_SEC - 0.1)
    assert cn.ControlNode._may_build_own_route(f, 100.0 + cn.DECISION_ROUTE_WAIT_SEC)
    assert any('기다린다' in t for t in f.log.said)
