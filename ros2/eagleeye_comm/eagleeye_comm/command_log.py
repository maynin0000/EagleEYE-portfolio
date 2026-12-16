# -*- coding: utf-8 -*-
"""관제 명령 기록 — 같은 명령을 두 번 실행하지 않는다. ROS 없이 돈다 (S15P21A205-199).

명세 14 §9.4 —

> 로직 서버는 command ID 를 SQLite 에 저장한다. 같은 ID 가 다시 오면 재실행하지 않고
> 과거 결과를 REST 로 다시 보고한다. 재연결 후 첫 정상 메시지로 차량이 확인되면 BE 는
> 그 차량의 PENDING 명령을 요청 시각 순으로 재전송한다.

**재전송은 정상 동작이다.** 연결이 끊겼다 붙을 때마다 백엔드가 PENDING 명령을 다시 보낸다.
그때 STOP_PATROLLING 을 두 번 실행하면 이미 복귀한 차가 또 선다. 그래서 받은 즉시 기록하고,
아는 번호면 판단 노드에 넘기지 않는다.

**프로세스가 죽어도 남아야 한다.** 노드를 다시 띄우는 것과 명령을 다시 받는 것은 자주 겹친다
— 메모리에만 두면 재기동 직후 재전송을 전부 새 명령으로 읽는다. 그래서 파일이다.
"""

from __future__ import annotations

import collections
import os
import sqlite3
import time

Seen = collections.namedtuple('Seen', 'command_id command_type result reason first_at last_at count')

SCHEMA = """
CREATE TABLE IF NOT EXISTS commands (
    command_id   TEXT PRIMARY KEY,
    command_type TEXT NOT NULL,
    result       TEXT,
    reason       TEXT,
    first_at     REAL NOT NULL,
    last_at      REAL NOT NULL,
    count        INTEGER NOT NULL DEFAULT 1
)
"""


class CommandLog:
    """명령 번호별 실행 여부. 파일 하나를 연다 — 노드 하나가 쓴다."""

    def __init__(self, path=':memory:', logger=None):
        # **`~` 는 여기서 푼다.** 노드의 기본값은 declare 때 이미 풀리지만 comm.yaml · 런치 인자로
        # 들어온 값은 문자열 그대로다. 그대로 열면 작업 폴더 밑에 **리터럴 `~` 폴더**가 생겨
        # (2026-09-24 `ros2/~/.local/state/eagleeye/commands.sqlite3` 발견) 기록이 홈이 아니라
        # 그때그때의 cwd 에 쌓인다 — 다른 폴더에서 띄우면 이전 명령을 못 찾아 재전송을 전부
        # 새 명령으로 읽는다. 절대 경로에 쓰면 expanduser 는 아무 일도 하지 않는다.
        self.path = os.path.expanduser(path) if path != ':memory:' else path
        self.logger = logger
        if self.path != ':memory:':
            folder = os.path.dirname(os.path.abspath(self.path))
            if folder:
                os.makedirs(folder, exist_ok=True)
        # 같은 노드 안에서 콜백 스레드가 여럿이라 check_same_thread 를 끈다. 쓰기는 짧고
        # 드물어서(명령은 이벤트성) 직렬화 비용이 문제되지 않는다.
        self.db = sqlite3.connect(self.path, check_same_thread=False)
        self.db.execute(SCHEMA)
        self.db.commit()

    def close(self):
        try:
            self.db.close()
        except sqlite3.Error:
            pass

    def seen(self, command_id):
        """이미 아는 명령이면 `Seen`, 처음이면 None."""
        if not command_id:
            return None                     # 번호 없는 명령은 멱등을 걸 수 없다(아래 accept 참고)
        row = self.db.execute(
            'SELECT command_id, command_type, result, reason, first_at, last_at, count '
            'FROM commands WHERE command_id = ?', (command_id,)).fetchone()
        return Seen(*row) if row else None

    def accept(self, command_id, command_type, now=None):
        """이 명령을 실행해도 되는지. 처음이면 True 를 주고 기록한다.

        **번호가 없으면 True 다.** 시험 도구(`comm_command.py`)나 관리 패널이 번호 없이 낼 수
        있는데, 멱등을 걸 수 없다고 명령을 버리면 사람이 누른 것이 조용히 사라진다.
        """
        if not command_id:
            return True
        moment = float(now if now is not None else time.time())
        known = self.seen(command_id)
        if known is not None:
            self.db.execute(
                'UPDATE commands SET last_at = ?, count = count + 1 WHERE command_id = ?',
                (moment, command_id))
            self.db.commit()
            return False
        self.db.execute(
            'INSERT INTO commands (command_id, command_type, first_at, last_at) VALUES (?, ?, ?, ?)',
            (command_id, str(command_type or ''), moment, moment))
        self.db.commit()
        return True

    def finish(self, command_id, result, reason=None):
        """실행 결과를 남긴다 — 재전송 때 이 값을 그대로 다시 보고한다(스토리 200)."""
        if not command_id:
            return
        self.db.execute('UPDATE commands SET result = ?, reason = ? WHERE command_id = ?',
                        (str(result), None if reason is None else str(reason), command_id))
        self.db.commit()

    def pending(self):
        """결과를 아직 못 남긴 명령 — 재기동 뒤 무엇이 뜨다 말았는지 본다."""
        rows = self.db.execute(
            'SELECT command_id, command_type, result, reason, first_at, last_at, count '
            'FROM commands WHERE result IS NULL ORDER BY first_at').fetchall()
        return [Seen(*row) for row in rows]
