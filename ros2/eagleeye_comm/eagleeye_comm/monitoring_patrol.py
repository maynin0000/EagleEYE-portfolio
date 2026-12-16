"""Operator-controlled monitoring sessions, independent of autonomous driving.

Only enabled explicitly alongside decision.risk_only. A result is persisted
before HTTP delivery; successful server acknowledgement commits session state.
Replayed command IDs resend the original result without replaying its effect.
"""
import datetime
import json
import os
import sqlite3
import threading
import time
import urllib.error
import urllib.request
import uuid


class MonitoringPatrol:
    def __init__(self, path, url, token, post=None):
        if path != ':memory:':
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.lock = threading.RLock()
        self.url = url.rstrip('/')
        self.token = token
        self.post = post or self._post
        self.db.executescript('''
            CREATE TABLE IF NOT EXISTS monitor_state (
                id INTEGER PRIMARY KEY CHECK(id=1), session_id TEXT);
            INSERT OR IGNORE INTO monitor_state VALUES (1, NULL);
            CREATE TABLE IF NOT EXISTS monitor_results (
                command_id TEXT PRIMARY KEY, kind TEXT NOT NULL,
                session_id TEXT NOT NULL, body TEXT NOT NULL,
                delivery TEXT NOT NULL DEFAULT 'pending',
                applied INTEGER NOT NULL DEFAULT 0, retry_at REAL NOT NULL DEFAULT 0);
        ''')
        self.db.commit()

    @property
    def session_id(self):
        with self.lock:
            return self.db.execute('SELECT session_id FROM monitor_state WHERE id=1').fetchone()[0]

    def receive(self, data, sent_at=None):
        command_id, session_id = data.get('command_id', ''), data.get('session_id', '')
        uuid.UUID(command_id)
        uuid.UUID(session_id)
        kind = str(data.get('command_type', ''))
        with self.lock, self.db:
            known = self.db.execute('SELECT * FROM monitor_results WHERE command_id=?', (command_id,)).fetchone()
            if known:
                if known['kind'] != kind or known['session_id'] != session_id:
                    raise ValueError('Command ID reused with different content')
                if known['delivery'] == 'reported':
                    self.db.execute("UPDATE monitor_results SET delivery='pending', retry_at=0 WHERE command_id=?", (command_id,))
                return False
            active = self.session_id
            pending = self.db.execute("SELECT 1 FROM monitor_results WHERE delivery='pending' AND applied=0").fetchone()
            reason = None
            if kind not in ('START_PATROL', 'STOP_PATROLLING'):
                reason = 'MONITORING_ONLY_UNSUPPORTED_COMMAND'
            elif pending:
                reason = 'COMMAND_IN_PROGRESS'
            elif kind == 'STOP_PATROLLING' and active != session_id:
                reason = 'SESSION_MISMATCH'
            # A new START may replace state left by a server-side force stop.
            # Only a successful server result response can commit that change.
            occurred = datetime.datetime.now(datetime.timezone.utc)
            if sent_at:
                # Command delivery follows its database insertion. Use this
                # causal lower bound when the WSL clock lags the server clock.
                sent = datetime.datetime.fromisoformat(sent_at.replace('Z', '+00:00'))
                if sent.tzinfo is None:
                    raise ValueError('Command sent_at must include timezone')
                occurred = max(occurred, sent + datetime.timedelta(milliseconds=1))
            body = {'result': 'FAILED' if reason else 'COMPLETED', 'reason': reason,
                    'occurred_at': occurred.isoformat(timespec='milliseconds')}
            self.db.execute('INSERT INTO monitor_results(command_id,kind,session_id,body) VALUES (?,?,?,?)',
                            (command_id, kind, session_id, json.dumps(body)))
            return True

    def _post(self, command_id, body):
        request = urllib.request.Request(
            f'{self.url}/api/v1/internal/vehicle-commands/{command_id}/result',
            data=json.dumps(body).encode(), method='POST',
            headers={'Content-Type': 'application/json', 'X-Internal-Token': self.token})
        with urllib.request.urlopen(request, timeout=3) as response:
            return response.status

    def flush_one(self, now=None):
        moment = time.time() if now is None else now
        with self.lock:
            row = self.db.execute("SELECT * FROM monitor_results WHERE delivery='pending' AND retry_at<=? ORDER BY rowid LIMIT 1", (moment,)).fetchone()
        if row is None:
            return None
        body = json.loads(row['body'])
        detail = ''
        try:
            status = self.post(row['command_id'], body)
        except urllib.error.HTTPError as error:
            status = error.code
            try:
                response = json.loads(error.read(4096))
                info = response.get('error') or {}
                detail = f"{info.get('code', '')}: {info.get('message', '')}"[:400]
            except (ValueError, TypeError, AttributeError):
                detail = 'Invalid error response'
        except (OSError, TimeoutError):
            status = 0
        delivered = 200 <= status < 300
        terminal = 400 <= status < 500 and status not in (408, 429)
        changed = False
        with self.lock, self.db:
            if delivered:
                if not row['applied'] and body['result'] == 'COMPLETED':
                    before = self.session_id
                    after = row['session_id'] if row['kind'] == 'START_PATROL' else None
                    self.db.execute('UPDATE monitor_state SET session_id=? WHERE id=1', (after,))
                    changed = before != after
                self.db.execute("UPDATE monitor_results SET delivery='reported', applied=1 WHERE command_id=?", (row['command_id'],))
            elif terminal:
                self.db.execute("UPDATE monitor_results SET delivery='rejected' WHERE command_id=?", (row['command_id'],))
            else:
                self.db.execute('UPDATE monitor_results SET retry_at=? WHERE command_id=?', (moment + 2, row['command_id']))
        return {'command_id': row['command_id'], 'kind': row['kind'],
                'result': body['result'], 'http_status': status,
                'detail': detail,
                'delivered': delivered, 'terminal': terminal, 'changed': changed}

    def close(self):
        with self.lock:
            self.db.close()
