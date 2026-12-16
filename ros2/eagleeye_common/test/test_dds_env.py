"""dds_env — 노드별 ParticipantIndex 가 겹치지 않고, URI 덮어쓰기가 한 번만 붙는지."""

import pytest

from eagleeye_common import dds_env

INDICES = {
    name: getattr(dds_env, name) for name in dir(dds_env) if name.startswith('INDEX_')}


def test_indices_are_unique_and_in_auto_range():
    values = list(INDICES.values())
    assert len(values) == len(set(values))
    assert all(0 < v < 30 for v in values)         # MaxAutoParticipantIndex 30 안이라 상대가 훑는다
    assert 11 not in values                        # ros2 daemon 이 잡는 자리
    assert {13, 14}.isdisjoint(values)             # 측정 스크립트 자리


def test_claim_appends_index_once(monkeypatch):
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///tmp/cyclonedds.xml')
    assert dds_env.claim_participant_index(dds_env.INDEX_CONTROL) == 7
    uri = dds_env.claim_participant_index(dds_env.INDEX_CONTROL)
    assert uri is None                             # 이미 붙어 있으면 건드리지 않는다
    assert '<ParticipantIndex>7</ParticipantIndex>' in __import__('os').environ['CYCLONEDDS_URI']


def test_claim_without_uri_does_nothing(monkeypatch):
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    assert dds_env.claim_participant_index(dds_env.INDEX_PERCEPTION) is None


@pytest.mark.parametrize('parent', [
    'file:///tmp/c.xml',
    'file:///tmp/c.xml,<CycloneDDS><Domain><Discovery><ParticipantIndex>6</ParticipantIndex></Discovery></Domain></CycloneDDS>',
])
def test_override_replaces_parent_index(parent):
    child = dds_env.override_index(parent, dds_env.INDEX_BRIDGE)
    assert child.startswith('file:///tmp/c.xml,')
    assert child.count('ParticipantIndex') == 2 and '>5<' in child
    assert dds_env.override_index('', 5) == ''


def test_panel_index_is_reserved():
    assert dds_env.INDEX_PANEL == 15               # 관리 패널 쪽 ROS 노드 몫 — 우리 노드는 쓰지 않는다
    assert dds_env.INDEX_VIDEO == 16               # 카메라 WebRTC 송출 노드
