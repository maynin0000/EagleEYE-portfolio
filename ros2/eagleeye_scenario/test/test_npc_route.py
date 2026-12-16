# -*- coding: utf-8 -*-
"""NPC 고정 경로 — 요청 본문을 **MORAI 디스크립터와 직접 대조**하고,
관리 페이지가 찍은 점에서 밟을 링크가 나오는지 본다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_npc_route.py -v

`VehicleRoute.links` 는 `repeated map.LinkInfo` 인데 코드가 **문자열 목록**을
보내고 있었다. 이름이 틀린 것이 아니라 종류가 틀린 것이라 눈으로는 안 보인다.
틀린 본문은 시뮬레이터에 닿기도 전에 직렬화에서 깨지는데, 그 예외를 `soft()`
가 삼켜 **`routed=False` 만 남았다.** 기록에 남은 NPC 209대 중 링크 목록을
받은 107대가 전부 그랬다 — 즉 "경로를 우리가 쥔다" 고 적어 둔 차가 한 대도
그러지 못했다. 센서 부착이 똑같이 당했고, 그때 세운 대조를 여기서도 쓴다
(`test/test_sensor_attach.py`).

디스크립터는 레포 안 파일이라 **시뮬레이터 없이** 확인된다. 시뮬레이터가 그
길을 실제로 따라가는지는 `test/probe_npc.py --route` 가 본다.
"""
from __future__ import annotations

import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import MGeoError                  # noqa: E402
from eagleeye_scenario.runtime import config as cfgmod              # noqa: E402
from eagleeye_scenario.runtime.app import ScenarioApp               # noqa: E402
from eagleeye_scenario.sim import world as W                        # noqa: E402
from eagleeye_scenario.sim.client import ACTOR, default_tester_dir  # noqa: E402


def load_catalog():
    base = default_tester_dir()
    if not base:
        return None
    desc = os.path.join(base, 'descriptors', 'morai.desc')
    if not os.path.isfile(desc):
        return None
    if base not in sys.path:
        sys.path.insert(0, base)
    try:
        import catalog
    except ImportError:
        return None
    return catalog.load_descriptor_set(desc)


class FakeSim:
    """`SimClient.actor()` 만 흉내 낸다. 네트워크는 쓰지 않는다."""

    key = 'eagleeye-scenario'

    def actor(self, vid):
        return {'id': {'value': str(vid)}, 'object_type': 'OBJECT_TYPE_VEHICLE',
                'client_key': self.key}


LINKS = ['A219AR140001', 'A219AR140002', 'A219AR140071']


# ── 요청 본문 ───────────────────────────────────────────────
def test_links_are_messages_not_strings():
    body = W.route_request(FakeSim(), 'npc_1', LINKS)
    assert body['links'] == [{'id': {'value': lid}} for lid in LINKS]


def test_no_links_means_no_request():
    """링크가 없으면 부를 까닭이 없다. 빈 목록을 보내면 거부만 받는다."""
    assert W.route_request(FakeSim(), 'npc_1', []) is None
    assert W.route_request(FakeSim(), 'npc_1', None) is None


def test_the_descriptor_actually_accepts_it():
    cat = load_catalog()
    if cat is None:
        pytest.skip('morai.desc 를 찾지 못했다')
    from google.protobuf import json_format

    cls = cat.message_class(cat.method(ACTOR + 'SetVehicleRoute')['input_type'])
    # 틀린 종류면 여기서 ParseError 가 난다 — 예전 코드가 그랬다
    json_format.ParseDict(W.route_request(FakeSim(), 'npc_1', LINKS), cls())


def test_the_old_shape_is_rejected():
    """회귀 방지 — 문자열 목록으로 되돌리면 이 시험이 먼저 잡는다.

    되돌린 코드는 **시험 없이는 조용하다.** `soft()` 가 예외를 삼켜
    `routed=False` 만 남기고, 그 칸은 "시뮬레이터가 거부했다" 와 구분되지 않는다.
    """
    cat = load_catalog()
    if cat is None:
        pytest.skip('morai.desc 를 찾지 못했다')
    from google.protobuf import json_format
    from google.protobuf.json_format import ParseError

    cls = cat.message_class(cat.method(ACTOR + 'SetVehicleRoute')['input_type'])
    body = W.route_request(FakeSim(), 'npc_1', LINKS)
    body['links'] = list(LINKS)                 # 예전 모양
    with pytest.raises(ParseError):
        json_format.ParseDict(body, cls())


# ── 찍은 점 -> 밟을 링크 ────────────────────────────────────
#
# 여기부터는 MGeo 가 필요하다. 지도를 못 찾으면 건너뛴다 (다른 시험과 같은 규약).
@pytest.fixture
def app():
    out = ScenarioApp()
    try:
        out.graph()
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)
    return out


def on_road(app, distance):
    """첫 링크를 따라 `distance` m 쯤 되는 지점. 도로 위 좌표가 필요할 때 쓴다."""
    graph = app.graph()
    points = graph.links[sorted(graph.links)[0]]['points']
    i = min(int(distance / 1.0), len(points) - 1)
    return [points[i][0], points[i][1]]


def test_a_two_click_npc_still_gets_a_fixed_route(app):
    """경유점을 안 찍어도 링크열이 정해진다 — 그래야 run 마다 같은 길로 간다."""
    npcs = app.add_npc({'kind': 'DRIVING', 'start': on_road(app, 5),
                        'goal': on_road(app, 120)})
    assert npcs[0]['route_links'], '밟을 링크가 비어 있다'
    assert npcs[0]['fixed'] is True


def test_the_start_sits_on_its_own_route(app):
    """차가 서는 자리는 **제 길 위**여야 한다. 길 밖에 세우면 내장 AI 가 경로에
    올라타느라 첫머리에서 엉뚱하게 움직인다.

    길의 **첫 점**일 필요는 없다. 밟을 링크는 링크 통째로 세는데 차는 링크
    중간(찍은 자리)에서 출발하기 때문이다 — `route_between` 이 클릭 지점에서
    링크를 자른다.
    """
    npc = app.add_npc({'kind': 'DRIVING', 'start': on_road(app, 5),
                       'goal': on_road(app, 120)})[0]
    path = app.graph().join_links(npc['route_links'])[0]
    near = min(((npc['start'][0] - p[0]) ** 2
                + (npc['start'][1] - p[1]) ** 2) ** 0.5 for p in path)
    assert near < 2.0


def test_a_via_is_kept_and_reaches_the_links(app):
    """찍은 경유점을 지나는 링크열이어야 한다. 아니면 그 점은 그림일 뿐이다."""
    npc = app.add_npc({'kind': 'DRIVING', 'start': on_road(app, 5),
                       'vias': [on_road(app, 60)],
                       'goal': on_road(app, 120)})[0]
    assert len(npc['vias']) == 1
    # 경유점은 경로 위로 앉는다 (`app._route_npc`)
    path = app.graph().join_links(npc['route_links'])[0]
    near = min(((npc['vias'][0][0] - p[0]) ** 2
                + (npc['vias'][0][1] - p[1]) ** 2) ** 0.5 for p in path)
    assert near < 2.0


def test_a_via_that_cannot_be_reached_is_reported(app):
    """**조용히 버리면 안 된다.** 찍은 대로 안 가는 차를 놓게 된다."""
    with pytest.raises((MGeoError, cfgmod.ConfigError)):
        app.add_npc({'kind': 'DRIVING', 'start': on_road(app, 5),
                     'vias': [[99999.0, 99999.0]],
                     'goal': on_road(app, 120)})


def test_a_waiting_npc_is_routed_too(app):
    """대기 차량은 **출발만 미룬 주행 차량**이다. 큐가 출발시키면 같은 길을 간다."""
    npc = app.add_npc({'kind': 'WAITING', 'start': on_road(app, 5),
                       'goal': on_road(app, 120)})[0]
    assert npc['route_links']


def test_a_stopped_npc_gets_no_route(app):
    """갈 데가 없는 차다. 길을 주면 설정만 보고는 움직이는지 알 수 없다."""
    npc = app.add_npc({'kind': 'STOPPED', 'start': on_road(app, 5)})[0]
    assert not npc.get('route_links')
    assert npc['fixed'] is False


def test_loading_a_preset_re_paves_the_links(app, tmp_path):
    """이 기능이 생기기 전에 저장한 설정도 고정 경로가 된다 (`_reroute_npcs`).

    저장에는 좌표만 남는다 — 링크열은 좌표와 맵에서 다시 나오므로, 저장 파일에
    링크를 박아 두면 맵이 바뀌었을 때 옛 링크를 그대로 들고 간다.
    """
    app.presets.dir = str(tmp_path)
    app.add_npc({'kind': 'DRIVING', 'start': on_road(app, 5),
                 'goal': on_road(app, 120)})
    app.save_preset('route-test')
    # 저장된 설정에서 링크만 지운다 — 옛 판이 남긴 모양이다
    for npc in app.config['npcs']:
        npc['route_links'] = None
    saved = app.presets.load('route-test')
    for npc in saved['npcs']:
        npc['route_links'] = None
    app.presets.save('route-test', saved)

    npcs = app.load_preset('route-test')['npcs']
    assert npcs[0]['route_links'], '불러온 NPC 에 길이 다시 안 깔렸다'
