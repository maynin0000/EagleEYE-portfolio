"""control_node 구조 — __init__ 이 끝까지 이어져 발행 · 구독 · 타이머를 만드는지 소스로 본다. ROS 없이 돈다.

2026-09-15 패치가 '# ── 방향지시등' 구분선을 클래스 단이 아니라 __init__ 안의 같은 이름 주석에서 찾아 메서드를 __init__
한가운데 끼웠다. 그 뒤 초기화가 전부 다른 메서드 본문이 되어 노드가 로그 · 타이머 · 구독 없이 spin 만 했다(S15P21A205-129).
문법은 맞아 import 로는 잡히지 않는다.
"""

import ast
import pathlib

SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'eagleeye_control' / 'control_node.py'


def _node_class():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    return next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ControlNode')


def _method(cls, name):
    return next((n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name), None)


def _called(fn):
    return [n.func.attr for n in ast.walk(fn) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]


def test_init_creates_publisher_subscriptions_timers_and_parameter_callback():
    calls = _called(_method(_node_class(), '__init__'))
    assert calls.count('create_timer') == 2
    for name in ('create_publisher', 'add_on_set_parameters_callback', '_subscribe_perception',
                 '_subscribe_decision', '_subscribe_traffic_lights', '_subscribe_lane_change_request'):
        assert name in calls, name


def test_tick_and_log_methods_are_defined_on_the_class():
    cls = _node_class()
    for name in ('on_control_tick', 'on_report_tick', '_lane_change_tick', '_log_lane_events',
                 '_overtake_tick', '_overtake_lead', '_hazard_ahead', '_log_overtake_events',
                 '_avoid_tick', '_in_queue_zone', '_log_avoid_events', '_follow_step',
                 '_update_turn_signal', '_log_signal_events', '_signal_cap'):
        assert _method(cls, name) is not None, name
