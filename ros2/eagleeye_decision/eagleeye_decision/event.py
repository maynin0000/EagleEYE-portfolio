"""관제 사건(SuspectEvent) 내용 — 대상 · 순찰차 위치를 위경도로 바꾸고 근거를 싣는다. ROS 없이 돈다(S15P21A205-102).

  REPORT   OBSERVE → REPORT 에 들어갈 때 — 새 event_id
  ABORT    보고한 대상을 놓을 때(ABORT · SAFE-06 추종 포기) — 같은 event_id

REGISTER · UPDATE · HANDOVER 는 관제 응답을 받는 S15P21A205-103 에서 낸다 — 관제 API 는 확정 사건만 등록한다(명세 14 §7.5).
맵 원점(MGeo global_info)을 모르거나 위치가 없으면 위경도는 0 이다. 번호판 · 외형은 카메라 인지 전이라 빈 문자열이다.
"""

import collections
import math
import uuid

# SuspectEvent.EVENT_* 와 같은 값이다.
REGISTER, REPORT, UPDATE, HANDOVER, ABORT = range(5)
NAMES = ('REGISTER', 'REPORT', 'UPDATE', 'HANDOVER', 'ABORT')

Event = collections.namedtuple('Event', 'event_id event_type track_id risk_score suspect_lat suspect_lon '
                                        'suspect_heading suspect_speed patrol_lat patrol_lon '
                                        'evidence_codes evidence_values')


def new_event_id():
    return str(uuid.uuid4())


def build(event_type, event_id, track_id, risk, target, patrol, geo, evidence):
    """target — 대상 TrackState(x y vx vy) 또는 None. patrol — 순찰차 (x, y) 또는 None. geo — MapGeo 또는 None.
    evidence — [(코드, 값)]. → Event."""

    def latlon(xy):
        return (0.0, 0.0) if xy is None or geo is None else geo.map_to_wgs84(*xy)

    s_lat, s_lon = latlon(None if target is None else (target.x, target.y))
    p_lat, p_lon = latlon(patrol)
    speed = 0.0 if target is None else math.hypot(target.vx, target.vy)
    heading = math.atan2(target.vy, target.vx) if target is not None and speed > 1e-3 else 0.0
    return Event(str(event_id), int(event_type), int(track_id), float(risk), s_lat, s_lon, heading, speed,
                 p_lat, p_lon, [str(c) for c, _ in evidence], [float(v) for _, v in evidence])
