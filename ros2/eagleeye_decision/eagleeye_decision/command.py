"""관제 · 관리 패널 명령 — /comm/command(std_msgs/String JSON) 해석. ROS 없이 돈다(S15P21A205-103).

형식은 백엔드 차량 채널 command.request 의 data 그대로다(명세 14 §9.2 · 2026-09-15 결정). 봉투째({"type": "command.request",
"data": {...}}) 와도 받는다.

  {"command_id": "uuid", "command_type": "RETURN_TO_PATROL", "session_id": "uuid", "vehicle_code": "PV_001",
   "route_code": "ROUTE_A", "scenario_id": null, "event_id": "uuid-or-null", "track_id": "TRACK-17-or-null"}

command_type 은 백엔드 START_PATROL · RETURN_TO_PATROL · STOP_PATROLLING 과, 백엔드에 아직 없는 추적 시작 START_TRACKING 을
안다 — 백엔드가 추적 시작을 어떻게 알릴지 정해지면 판단 파라미터 tracking.start_command 만 바꾼다. track_id 는 백엔드 문자열
'TRACK-17' 과 정수 17 을 다 받는다(없으면 0).
"""

import collections
import json
import re

KNOWN = ('START_PATROL', 'RETURN_TO_PATROL', 'STOP_PATROLLING', 'START_TRACKING')

Command = collections.namedtuple('Command', 'command_id command_type event_id track_id session_id vehicle_code route_code')


class CommandError(ValueError):
    """명령으로 읽을 수 없는 글."""


def parse(text):
    """JSON 글 → Command. 읽을 수 없으면 CommandError."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise CommandError(f'JSON 이 아니다 — {exc}') from exc
    if isinstance(data, dict) and isinstance(data.get('data'), dict):
        data = data['data']
    if not isinstance(data, dict):
        raise CommandError('JSON 객체가 아니다')
    kind = _text(data.get('command_type')).upper()
    if not kind:
        raise CommandError('command_type 이 없다')
    return Command(_text(data.get('command_id')), kind, _text(data.get('event_id')), _track(data.get('track_id')),
                   _text(data.get('session_id')), _text(data.get('vehicle_code')), _text(data.get('route_code')))


def reject_reason(c, open_event_id, target):
    """이 명령을 지금 대상에 적용하면 안 되는 이유. 받아도 되면 None.

    **사건 번호가 오면 그것이 기준이다.** 백엔드는 사건을 등록할 때의 track_id 를 명령에 싣는데, 판단은 추적 중에
    인지 번호가 바뀌면 대상 번호를 옮긴다(번호 다시 잇기). 예전에는 번호가 다르다고 버려서, 관제가 사건을 기각 ·
    인계해도 차는 추적을 계속했다(전체 검토 #26). 같은 사건이면 번호가 달라도 같은 차다 — 사건 번호가 없거나
    열린 사건이 없을 때만 track_id 로 가린다.
    """
    if c.event_id and open_event_id:
        if c.event_id != open_event_id:
            return f'사건 {c.event_id[:8]} 는 열린 사건 {open_event_id[:8]} 가 아니다'
        return None
    if c.track_id and target and c.track_id != target:
        return f'대상 #{c.track_id} 는 지금 대상 #{target} 가 아니다'
    return None


def _text(value):
    return '' if value is None else str(value).strip()


def _track(value):
    if value is None or value == '':
        return 0
    if isinstance(value, bool):
        raise CommandError(f'track_id 를 읽을 수 없다 — {value!r}')
    if isinstance(value, int):
        return max(0, value)
    found = re.fullmatch(r'\s*(?:TRACK-)?(\d+)\s*', str(value), re.IGNORECASE)
    if found is None:
        raise CommandError(f'track_id 를 읽을 수 없다 — {value!r}')
    return int(found.group(1))


class CommandLog:
    """같은 command_id 를 다시 받으면 한 번만 처리한다 — 백엔드는 재연결 뒤 대기 명령을 다시 보낸다(명세 14 §9.2)."""

    def __init__(self, keep=200):
        self.order = collections.deque()
        self.ids = set()
        self.keep = int(keep)

    def fresh(self, command):
        """처음 보는 명령이면 True. command_id 가 없으면 늘 True."""
        if not command.command_id:
            return True
        if command.command_id in self.ids:
            return False
        self.order.append(command.command_id)
        self.ids.add(command.command_id)
        while len(self.order) > self.keep:
            self.ids.discard(self.order.popleft())
        return True
