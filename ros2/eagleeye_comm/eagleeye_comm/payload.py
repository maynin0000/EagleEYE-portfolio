# -*- coding: utf-8 -*-
"""관제 백엔드로 보낼 값 만들기 — ROS 없이 돈다 (S15P21A205-199).

백엔드 계약은 `backend/src/realtime/contracts.ts` 의 zod 스키마다. **그 스키마가 계약이고,
그 안에서 무엇을 채울지는 우리가 정한다** — 아래 표의 값은 2026-09-18 에 백엔드 · 프런트
코드를 읽고 정했다. 물어서 받은 값이 아니므로 바뀌면 이 표가 먼저다.

    좌표        `/perception/pose` 맵 좌표 그대로. FE `MGeoMapCanvas.vue` 는 지도를
                **상암으로 고정**했다(`/maps/sangam.json` · R_KR_PR_Sangam_NoBuildings ·
                bounds [-1403.98, -2548.91, 1893.38, 214.25], 2026-09-21 FE). 차량 x · y 를
                그 bounds 와 직접 비교해 그리므로 **스택도 상암 맵으로 띄워야 제자리에 찍힌다**
                — 다른 맵의 좌표는 상암 지도 위 엉뚱한 곳에 찍히거나 안 보인다
    상태        우리 7 → 백엔드 5 (STATUS 표)
    risk_level  25 미만 LOW · 65 미만 MEDIUM · 그 위 HIGH — 판단 노드 OBSERVE · REPORT
                임계값과 같은 수다. 화면 색과 상태 전이가 어긋나지 않는다
    track_id    `TRACK-%d`. 판단 노드는 이미 양쪽을 읽는다(`decision/command.py`)
    속도        m/s × 3.6
    bbox        카메라 인지 전에는 None

**봉투(`message_id` · `sent_at`)는 모든 메시지에 붙는다.** 백엔드가 최근 60 초의
`message_id` 로 중복을 거른다(명세 14 §8).
"""

from __future__ import annotations

import datetime
import re
import uuid

_LABEL = re.compile(r'(?:CAM|TRACK)-[1-9][0-9]*')

# 백엔드 operating_status — contracts.ts 의 enum 그대로.
IDLE = 'IDLE'
PATROLLING = 'PATROLLING'
TRACKING = 'TRACKING'
RETURNING = 'RETURNING'
ERROR = 'ERROR'

# 우리 PatrolState.state 상수(eagleeye_msgs/PatrolState.msg). 이 모듈은 ROS 를 import 하지
# 않으므로 숫자를 옮겨 적는다 — 메시지를 고치면 여기도 고친다.
STATE_PATROL = 0
STATE_OBSERVE = 1
STATE_REPORT = 2
STATE_TRACKING = 3
STATE_HANDOVER = 4
STATE_RETURN = 5
STATE_ABORT = 6

# 우리 7 → 백엔드 5.
#
#   OBSERVE · REPORT 를 PATROLLING 으로 보내는 이유 — 관제 입장에서 그 둘은 아직 순찰 중이다.
#   대상을 쫓기 시작하는 것은 TRACKING 부터고, 그때는 target_track_id 가 필수다(BE superRefine).
#   HANDOVER 는 아직 대상을 따라가는 중이라 TRACKING 이다.
#   ABORT 는 안전 때문에 순찰을 접은 상태라 ERROR 다 — IDLE 로 보내면 관제가 정상 종료로 읽는다.
STATUS = {
    STATE_PATROL: PATROLLING,
    STATE_OBSERVE: PATROLLING,
    STATE_REPORT: PATROLLING,
    STATE_TRACKING: TRACKING,
    STATE_HANDOVER: TRACKING,
    STATE_RETURN: RETURNING,
    STATE_ABORT: ERROR,
}

# 백엔드 status_changed.reason.
REASON_COMMAND = 'COMMAND'
REASON_AUTO_TRACKING = 'AUTO_TRACKING'
REASON_TARGET_LOST = 'TARGET_LOST'
REASON_SAFETY_STOP = 'SAFETY_STOP'
REASON_ERROR = 'ERROR'

# 위험 등급 경계 — 판단 노드 OBSERVE(25) · REPORT(65) 와 같은 수.
RISK_MEDIUM = 25.0
RISK_HIGH = 65.0

# 명령을 받은 뒤 이 시간(초) 안에 상태가 바뀌면 그 명령 때문으로 본다.
COMMAND_WINDOW_SEC = 5.0


def now_iso(when=None):
    """`2026-09-15T10:30:01.250+09:00` — zod `datetime({offset: true})` 를 통과해야 한다.

    offset 이 없는 naive 시각은 백엔드가 거절한다. 주지 않으면 이 기계의 지역 시각을 쓴다.
    """
    moment = when or datetime.datetime.now().astimezone()
    if moment.tzinfo is None:
        moment = moment.astimezone()
    return moment.isoformat(timespec='milliseconds')


def envelope(kind, data, when=None, message_id=None):
    """봉투를 씌운다. `message_id` 는 재전송할 때만 직접 준다 — 백엔드가 중복으로 거른다."""
    return {'type': kind,
            'message_id': message_id or str(uuid.uuid4()),
            'sent_at': now_iso(when),
            'data': data}


def track_label(track_id):
    """`17` → `'TRACK-17'`. 0 · None 은 대상 없음이라 None 이다(백엔드 nullable).

    이미 만든 이름표(`'CAM-3'` · `'TRACK-17'`)는 그대로 둔다 — 관제 표시 모의 AI 가 참값 대상을 SUSPECT 의 카메라
    번호로 바꿔 보낸다(demo_monitor.py).
    """
    if isinstance(track_id, str) and _LABEL.fullmatch(track_id):
        return track_id
    try:
        number = int(track_id)
    except (TypeError, ValueError):
        return None
    return 'TRACK-%d' % number if number > 0 else None


def kph(speed_mps):
    """m/s → km/h. 백엔드는 음수를 거절한다(`nonnegative`) — 후진도 크기로 보낸다."""
    if speed_mps is None:
        return None
    return round(abs(float(speed_mps)) * 3.6, 2)


def risk_level(score):
    """0~100 → LOW · MEDIUM · HIGH."""
    value = float(score or 0.0)
    if value >= RISK_HIGH:
        return 'HIGH'
    if value >= RISK_MEDIUM:
        return 'MEDIUM'
    return 'LOW'


# 판단이 관제 STOP_PATROLLING 으로 세웠을 때 PatrolState.hold_reason 에 싣는 문구
# (patrol_fsm 의 두 자리에서 같은 글자를 쓴다). 상태 코드는 STATE_PATROL 그대로라 이 문구가
# 없으면 '순찰 중' 과 구분되지 않는다.
HOLD_STOPPED = '관제 순찰 정지'


def operating_status(state, hold_reason=''):
    """PatrolState → 백엔드 operating_status. 상태가 없으면(판단 노드 전) IDLE.

    **관제가 세운 차는 IDLE 이다.** 순찰을 멈춰도 state 는 STATE_PATROL 이라 그대로 보내면
    PATROLLING 으로 나가고, STOP_PATROLLING 명령이 늘 STATE_NOT_CONFIRMED 로 실패한다
    (2026-09-22 실측). 관제 화면에도 멈춘 차가 순찰 중으로 보인다.
    """
    if state is None:
        return IDLE
    if hold_reason == HOLD_STOPPED:
        return IDLE
    return STATUS.get(int(state), ERROR)


def change_reason(before, after, since_command_sec=None, hold_reason=''):
    """상태가 왜 바뀌었는지 — 백엔드 `status_changed.reason`.

    **우리 `PatrolState` 에는 이 축이 없다.** 전이와 '최근에 명령을 받았는가' 로 고른다.
    관제 화면이 "왜 복귀했나" 를 이걸로 보여주므로 TARGET_LOST 와 COMMAND 를 가르는 것이 값이다.
    """
    if hold_reason == HOLD_STOPPED:
        # 관제가 세운 차다. 명령을 받은 시각 창(COMMAND_WINDOW_SEC)을 놓쳐도 이유는 COMMAND 다 —
        # ERROR 로 내면 관제 화면에 '오류로 정지' 로 보인다(2026-09-22 실측).
        return REASON_COMMAND
    if since_command_sec is not None and since_command_sec <= COMMAND_WINDOW_SEC:
        return REASON_COMMAND                       # 관제가 시킨 것이 먼저다
    if before is None:
        # 노드가 막 떠서 **처음 알리는 상태**다. 백엔드 enum 에 "그냥 지금 상태" 가 없어
        # COMMAND 로 낸다 — ERROR 로 내면 관제에 '오류로 순찰 시작' 으로 보인다
        # (2026-09-21 실측에서 첫 보고가 ERROR 로 나갔다).
        return REASON_COMMAND
    if after == STATE_ABORT:
        return REASON_SAFETY_STOP
    if after == STATE_TRACKING and before in (STATE_PATROL, STATE_OBSERVE, STATE_REPORT):
        return REASON_AUTO_TRACKING                 # 관제 명령 없이 우리가 쫓기 시작했다
    if after in (STATE_RETURN, STATE_PATROL) and before in (STATE_TRACKING, STATE_HANDOVER):
        return REASON_TARGET_LOST
    return REASON_ERROR


def heartbeat(vehicle_code, when=None):
    return envelope('vehicle.heartbeat', {'vehicle_code': vehicle_code}, when)


def telemetry(vehicle_code, state, target_id, speed_mps, x=None, y=None, heading_rad=None,
              when=None, hold_reason=''):
    """`vehicle.telemetry` — 5 Hz 로 낸다. 좌표는 맵 좌표 그대로다(모듈 설명).

    위치를 모르면(측위 전) None 으로 둔다. 백엔드가 nullable 로 받는다 — 0 을 보내면
    관제 지도에서 차가 맵 밖으로 튄다.
    """
    return envelope('vehicle.telemetry', {
        'vehicle_code': vehicle_code,
        'operating_status': operating_status(state, hold_reason),
        'target_track_id': track_label(target_id),
        'speed_kph': kph(speed_mps),
        'x': None if x is None else float(x),
        'y': None if y is None else float(y),
        'heading_rad': None if heading_rad is None else float(heading_rad),
    }, when)


def status_changed(vehicle_code, state, target_id, reason, event_id=None, when=None, hold_reason=''):
    """`vehicle.status_changed` — 상태가 바뀔 때만.

    **TRACKING 이면 `target_track_id` 가 반드시 있어야 한다**(백엔드 superRefine 이 거절한다).
    대상 번호를 모르는 채 TRACKING 을 알릴 수는 없으므로, 그때는 PATROLLING 으로 낮춰 보낸다 —
    상태를 못 보내는 것보다 낫고, 다음 telemetry 가 곧 고친다.
    """
    status = operating_status(state, hold_reason)
    label = track_label(target_id)
    if status == TRACKING and not label:
        status = PATROLLING
    return envelope('vehicle.status_changed', {
        'vehicle_code': vehicle_code,
        'operating_status': status,
        'reason': reason,
        'target_track_id': label,
        'event_id': event_id or None,
    }, when)


def sensor_down(vehicle_code, when=None):
    """`vehicle.status_changed` — **센서가 끊겨 자차 위치를 모른다**(2026-09-23).

    그 전에는 heartbeat 만 멈춰서, 관제 화면에는 마지막 위치가 그대로 떠 있고 왜 안 움직이는지 알 수
    없었다. 차가 위험한 것이 아니라 **믿을 수 없는** 상태라 ERROR 로 올린다.

    `reason` 은 백엔드가 다섯 가지만 받는다(COMMAND · AUTO_TRACKING · TARGET_LOST · SAFETY_STOP ·
    ERROR) — 센서 끊김에 맞는 것이 없어 ERROR 를 쓴다. 상세는 로그에 남는다.
    """
    return envelope('vehicle.status_changed', {
        'vehicle_code': vehicle_code,
        'operating_status': ERROR,
        'reason': 'ERROR',
        'target_track_id': None,
        'event_id': None,
    }, when)


def target_entry(track_id, score, speed_mps=None, behavior=None, bbox=None):
    """`target.risk_updated` 의 한 대. 번호가 없으면(0) None — 백엔드가 빈 문자열을 거절한다."""
    label = track_label(track_id)
    if not label:
        return None
    entry = {'track_id': label,
             'risk_score': round(max(0.0, min(100.0, float(score or 0.0))), 2),
             'risk_level': risk_level(score)}
    if speed_mps is not None:
        entry['speed_kph'] = kph(speed_mps)
    if behavior:
        entry['behavior'] = behavior
    if bbox:
        entry['bbox'] = [int(v) for v in bbox]
    return entry


def targets(vehicle_code, entries, when=None):
    """`target.risk_updated`. 번호 없는 트랙은 빠진다."""
    return envelope('target.risk_updated', {
        'vehicle_code': vehicle_code,
        'targets': [e for e in entries if e],
    }, when)
