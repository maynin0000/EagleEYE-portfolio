# -*- coding: utf-8 -*-
"""끝이 있는 경로(추적 · 복귀) 위에서 **순찰 코스로 못 돌아오는 것**을 막는다.

`DecisionNode._back_step` 만 떼어 부른다 — 노드를 띄우면 rclpy · 파라미터 · MGeo 가 다
필요한데, 여기서 볼 것은 「자차 링크를 못 구할 때 무엇을 하는가」 하나뿐이다.

2026-09-25 KIAPI 실측 — 자차가 `{"kind": "chase", "closed": false}` 경로를 문 채
`차로 0` 으로 **20 분 넘게** 서 있었다. 앞에는 아무것도 없었다. 추적 · 복귀 경로는 끝이
있는 길이라 제어의 속도 곡선이 끝에서 0 이 되고, 그 자리에서 자차 링크를 못 구하면
`_back_step` 이 조용히 반환해 코스를 영영 다시 깔지 못했다.
"""

import types

import pytest

from eagleeye_decision import decision_node as dn


class Pose:
    x, y, yaw, v = 10.0, 20.0, 0.0, 0.0


class FakeLogger:
    def __init__(self):
        self.said = []

    def warn(self, text, **_):
        self.said.append(text)

    info = error = warn


def node(ego_link, route_kind='chase'):
    """`_back_step` 이 건드리는 것만 갖춘 가짜 self."""
    fake = types.SimpleNamespace(
        _back_lost_at=0.0, _back_retry_at=0.0, route_kind=route_kind, patrol_chain=['L0', 'L1'],
        chain=['B1', 'B2'], link_map=object(), lanes=object(),
        logger=FakeLogger(), replanned=[], switched=[])
    fake._ego_link = lambda pose: ego_link
    fake.get_logger = lambda: fake.logger
    fake._plan_route = lambda pose: fake.replanned.append(pose)
    fake._switch = lambda chain, kind, label: fake.switched.append((tuple(chain), kind))
    return fake


def step(fake, now):
    dn.DecisionNode._back_step(fake, now, Pose())


def test_a_missing_ego_link_relays_the_patrol_course_instead_of_waiting_forever():
    fake = node(ego_link='')
    step(fake, 100.0)                                   # 처음 놓친 순간 — 조금 기다린다
    assert not fake.replanned and not fake.logger.said

    step(fake, 100.0 + dn.BACK_REPLAN_SEC - 0.1)        # 아직 유예 안이다
    assert not fake.replanned

    step(fake, 100.0 + dn.BACK_REPLAN_SEC + 0.1)
    assert len(fake.replanned) == 1, '유예가 지나면 자세로 코스를 다시 깔아야 한다'
    assert any('자차 링크를 못 구한다' in t for t in fake.logger.said), '조용히 넘어가면 안 된다'


def test_a_blink_of_a_missing_link_does_not_relay_the_course(monkeypatch):
    """한두 틱 못 구한 것만으로 코스를 새로 깔면, 멀쩡히 돌아가던 복귀가 끊긴다."""
    monkeypatch.setattr(dn, 'plan_back', lambda *a, **k: None)      # 길 찾기는 여기서 볼 것이 아니다
    fake = node(ego_link='')
    step(fake, 100.0)
    fake._ego_link = lambda pose: 'B2'                  # 다시 보인다
    step(fake, 100.5)
    assert fake._back_lost_at == 0.0, '다시 보이면 시계를 풀어야 한다'

    fake._ego_link = lambda pose: ''                    # 또 놓쳤다 — 처음부터 센다
    step(fake, 101.0)
    step(fake, 101.0 + dn.BACK_REPLAN_SEC - 0.1)
    assert not fake.replanned


def test_a_known_ego_link_still_goes_through_plan_back(monkeypatch):
    called = {}

    def fake_plan_back(lm, chain, patrol, ego, max_links=40):
        called['ego'], called['max_links'] = ego, max_links
        return ['L0'], 'patrol'

    monkeypatch.setattr(dn, 'plan_back', fake_plan_back)
    fake = node(ego_link='B2')
    step(fake, 100.0)
    assert called['ego'] == 'B2'
    assert fake.switched == [(('L0',), 'patrol')]
    assert not fake.replanned, '링크가 보이면 코스를 새로 깔 이유가 없다'


@pytest.mark.parametrize('kind', ['chase', 'back'])
def test_the_warning_names_the_route_kind_so_the_log_says_which_dead_end(kind, monkeypatch):
    monkeypatch.setattr(dn, 'plan_back', lambda *a, **k: None)
    fake = node(ego_link='', route_kind=kind)
    step(fake, 100.0)
    step(fake, 200.0)
    assert any(kind in t for t in fake.logger.said)
