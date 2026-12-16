"""관제 사건 내용 — 위경도 · 방향 · 속력 · 근거 · 사건 번호 · 메시지 상수."""

import math
import uuid

import pytest

from eagleeye_common.geo import MapGeo
from eagleeye_decision import event
from eagleeye_decision.target import TrackState

GEO = MapGeo(302459.942, 4122635.537)


def test_report_carries_positions_motion_and_evidence():
    e = event.build(event.REPORT, 'abc', 12, 71.5, TrackState(100.0, 200.0, 0.0, 10.0), (90.0, 180.0), GEO,
                    [('LANE_CROSS', 22.0), ('SWERVE', 8.5)])
    assert (e.event_id, e.event_type, e.track_id, e.risk_score) == ('abc', 1, 12, 71.5)
    assert (e.suspect_lat, e.suspect_lon) == GEO.map_to_wgs84(100.0, 200.0)
    assert (e.patrol_lat, e.patrol_lon) == GEO.map_to_wgs84(90.0, 180.0)
    assert math.isclose(e.suspect_heading, math.pi / 2) and math.isclose(e.suspect_speed, 10.0)
    assert e.evidence_codes == ['LANE_CROSS', 'SWERVE'] and e.evidence_values == [22.0, 8.5]


def test_unknown_origin_or_position_gives_zero_latlon():
    e = event.build(event.ABORT, 'abc', 12, 0.0, None, None, GEO, [])
    assert (e.suspect_lat, e.suspect_lon, e.patrol_lat, e.patrol_lon, e.suspect_speed) == (0.0, 0.0, 0.0, 0.0, 0.0)
    e = event.build(event.ABORT, 'abc', 12, 0.0, TrackState(1.0, 2.0, 0.0, 0.0), (3.0, 4.0), None, [])
    assert (e.suspect_lat, e.patrol_lon, e.suspect_heading) == (0.0, 0.0, 0.0)


def test_event_ids_are_unique_uuids():
    a, b = event.new_event_id(), event.new_event_id()
    assert a != b and str(uuid.UUID(a)) == a


def test_types_match_message_constants():
    msgs = pytest.importorskip('eagleeye_msgs.msg')
    if not hasattr(msgs, 'SuspectEvent'):
        pytest.skip('eagleeye_msgs 에 SuspectEvent 가 아직 없다')
    for value, name in enumerate(event.NAMES):
        assert getattr(msgs.SuspectEvent, f'EVENT_{name}') == value
