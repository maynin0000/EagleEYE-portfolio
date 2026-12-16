# -*- coding: utf-8 -*-
"""관제 명령이 **실제로 먹었는지** 지켜보고 결과를 정한다. ROS 없이 돈다 (S15P21A205-200).

백엔드 요구 —

> WebSocket 메시지를 받았다는 이유만으로 바로 `COMPLETED` 를 보내면 안 됩니다.
> 명령 수신 → ROS2 에 전달 → **실제 상태 변경 확인** → COMPLETED 전송

그래서 명령을 넘긴 뒤 **판단 노드의 상태가 기대한 대로 바뀌는지** 지켜본다. 제한 시간 안에
안 바뀌면 `FAILED` 다. 판단 노드는 "명령을 실행했다" 고 알려 주는 경로가 없으므로
(`/decision/state` 만 낸다) 상태 변화로 읽는 수밖에 없다.

    START_PATROL        → PATROLLING            30 s
    RETURN_TO_PATROL    → RETURNING · PATROLLING 90 s
    STOP_PATROLLING     → IDLE                  30 s

`RETURN_TO_PATROL` 이 둘을 받는 이유 — 대상을 쫓다 복귀하면 RETURNING 을 거치지만, 이미
순찰 경로 위면 곧장 PATROLLING 으로 간다. 둘 다 "명령이 먹었다" 는 뜻이다.

**상태가 기대값이면 즉시 성공이다.** 이미 그 상태였더라도 명령이 거부된 것은 아니므로
(예: 순찰 중에 START_PATROL) 성공으로 본다 — 백엔드는 같은 결과 재전송을 멱등 처리한다.
"""

from __future__ import annotations

import collections

from . import payload

COMPLETED = 'COMPLETED'
FAILED = 'FAILED'

# 명령 → (기대 상태들, 제한 시간 초). 시간은 백엔드 기본값과 같다(명세 14 §7.4).
EXPECT = {
    'START_PATROL': ((payload.PATROLLING,), 30.0),
    'RETURN_TO_PATROL': ((payload.RETURNING, payload.PATROLLING), 90.0),
    'STOP_PATROLLING': ((payload.IDLE,), 30.0),
    # 백엔드에 아직 없는 명령(판단 노드 tracking.start_command). 오면 추적 시작을 본다.
    'START_TRACKING': ((payload.TRACKING,), 30.0),
}

# 제한 시간 안에 못 봤을 때 백엔드에 적어 보낼 사유.
REASON_TIMEOUT = 'STATE_NOT_CONFIRMED'
# 모르는 명령이라 지켜볼 상태가 없다.
REASON_UNKNOWN = 'UNKNOWN_COMMAND'

Pending = collections.namedtuple('Pending', 'command_id command_type expect deadline')
Result = collections.namedtuple('Result', 'command_id result reason')


class CommandWatch:
    """넘긴 명령을 들고 있다가 상태가 바뀌면 결과를 낸다.

    시각은 부르는 쪽이 준다(`now`) — 단조 시계든 벽시계든 한 가지로만 쓰면 된다.
    """

    def __init__(self):
        self.pending = {}                   # command_id → Pending

    def start(self, command_id, command_type, now):
        """명령을 지켜보기 시작한다. 모르는 명령이면 그 자리에서 FAILED 를 돌려준다."""
        if not command_id:
            return None                     # 번호 없는 명령은 보고할 곳이 없다(시험 도구)
        kind = str(command_type or '').upper()
        if kind not in EXPECT:
            return Result(command_id, FAILED, REASON_UNKNOWN)
        expect, limit = EXPECT[kind]
        self.pending[command_id] = Pending(command_id, kind, expect, float(now) + limit)
        return None

    def on_status(self, status, now):
        """지금 상태를 보고 **끝난 명령들**을 돌려준다. 기대 상태에 닿은 것만."""
        done = []
        for key, item in list(self.pending.items()):
            if status in item.expect:
                done.append(Result(key, COMPLETED, None))
                del self.pending[key]
        return done

    def on_tick(self, now):
        """제한 시간이 지난 명령을 FAILED 로 돌려준다."""
        late = []
        for key, item in list(self.pending.items()):
            if float(now) >= item.deadline:
                late.append(Result(key, FAILED, REASON_TIMEOUT))
                del self.pending[key]
        return late

    def forget(self, command_id):
        self.pending.pop(command_id, None)

    def __len__(self):
        return len(self.pending)


def result_body(result, when=None):
    """백엔드 `POST .../vehicle-commands/{id}/result` 본문."""
    return {'result': result.result,
            'occurred_at': payload.now_iso(when),
            'reason': result.reason}


def result_path(command_id):
    return f'/api/v1/internal/vehicle-commands/{command_id}/result'
