import json
import threading
import uuid
import datetime
import io
import urllib.error
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from eagleeye_comm.monitoring_patrol import MonitoringPatrol


def command(kind='START_PATROL', session=None):
    return {'command_id': str(uuid.uuid4()), 'session_id': session or str(uuid.uuid4()),
            'command_type': kind}


def test_server_command_time_bounds_result_when_client_clock_is_behind():
    bodies = []
    sent = datetime.datetime.now(datetime.timezone.utc) + datetime.timedelta(seconds=90)
    patrol = MonitoringPatrol(':memory:', '', '', post=lambda cid, body: bodies.append(body) or 200)
    patrol.receive(command(), sent_at=sent.isoformat())
    patrol.flush_one()
    assert datetime.datetime.fromisoformat(bodies[0]['occurred_at']) >= sent
    patrol.close()


def test_http_validation_message_is_preserved_for_diagnosis():
    def reject(*_):
        body = json.dumps({'error': {'code': 'VALIDATION_ERROR', 'message': 'result before command'}}).encode()
        raise urllib.error.HTTPError('http://localhost/result', 422, '', {}, io.BytesIO(body))
    patrol = MonitoringPatrol(':memory:', '', '', post=reject)
    patrol.receive(command())
    result = patrol.flush_one()
    assert result['detail'] == 'VALIDATION_ERROR: result before command'
    assert patrol.session_id is None
    patrol.close()


def test_start_survives_timeout_window_until_explicit_stop():
    calls = []
    patrol = MonitoringPatrol(':memory:', '', '', post=lambda cid, body: calls.append((cid, body)) or 200)
    start = command()
    patrol.receive(start)
    assert patrol.session_id is None  # No claim of success before server acknowledgement.
    assert patrol.flush_one(now=100)['changed']
    assert patrol.session_id == start['session_id']
    for now in (131, 300, 3600, 86400):
        assert patrol.flush_one(now=now) is None
        assert patrol.session_id == start['session_id']
    patrol.receive(command('STOP_PATROLLING', start['session_id']))
    assert patrol.session_id == start['session_id']
    assert patrol.flush_one(now=86401)['changed']
    assert patrol.session_id is None
    assert [body['result'] for _, body in calls] == ['COMPLETED', 'COMPLETED']
    patrol.close()


def test_retry_keeps_occurrence_time_and_does_not_repeat_state_change():
    calls = []
    def post(cid, body):
        calls.append(body.copy())
        if len(calls) == 1:
            raise OSError('connection lost after server received request')
        return 200
    patrol = MonitoringPatrol(':memory:', '', '', post=post)
    start = command()
    patrol.receive(start)
    assert not patrol.flush_one(now=10)['delivered']
    assert patrol.session_id is None
    assert patrol.flush_one(now=11) is None
    assert patrol.flush_one(now=12)['changed']
    patrol.receive(start)
    assert not patrol.flush_one(now=13)['changed']
    assert calls[0] == calls[1] == calls[2]
    patrol.close()


def test_restart_and_old_start_replay_cannot_restart_stopped_session(tmp_path):
    db = str(tmp_path / 'state.sqlite3')
    start = command()
    patrol = MonitoringPatrol(db, '', '', post=lambda *_: 200)
    patrol.receive(start)
    patrol.flush_one()
    patrol.close()
    patrol = MonitoringPatrol(db, '', '', post=lambda *_: 200)
    assert patrol.session_id == start['session_id']
    patrol.receive(command('STOP_PATROLLING', start['session_id']))
    patrol.flush_one()
    patrol.receive(start)
    assert not patrol.flush_one()['changed']
    assert patrol.session_id is None
    patrol.close()


def test_wrong_session_stop_and_unsupported_command_do_not_end_session():
    calls = []
    patrol = MonitoringPatrol(':memory:', '', '', post=lambda cid, body: calls.append(body) or 200)
    start = command()
    patrol.receive(start)
    patrol.flush_one()
    for cmd in (command('STOP_PATROLLING'), command('RETURN_TO_PATROL', start['session_id'])):
        patrol.receive(cmd)
        assert not patrol.flush_one()['changed']
        assert patrol.session_id == start['session_id']
        assert calls[-1]['result'] == 'FAILED'
    patrol.close()


def test_permanent_http_rejection_does_not_start_session_or_retry_forever():
    patrol = MonitoringPatrol(':memory:', '', '', post=lambda *_: 409)
    patrol.receive(command())
    result = patrol.flush_one()
    assert result['terminal'] and not result['changed']
    assert patrol.session_id is None
    assert patrol.flush_one() is None
    patrol.close()


def test_restart_resumes_pending_result(tmp_path):
    db = str(tmp_path / 'state.sqlite3')
    start = command()
    patrol = MonitoringPatrol(db, '', '', post=lambda *_: 503)
    patrol.receive(start)
    patrol.flush_one(now=10)
    patrol.close()
    patrol = MonitoringPatrol(db, '', '', post=lambda *_: 200)
    assert patrol.flush_one(now=12)['changed']
    assert patrol.session_id == start['session_id']
    patrol.close()


def test_new_server_accepted_start_replaces_stale_force_stopped_session():
    patrol = MonitoringPatrol(':memory:', '', '', post=lambda *_: 200)
    patrol.receive(command())
    patrol.flush_one()
    new = command()
    patrol.receive(new)
    patrol.flush_one()
    assert patrol.session_id == new['session_id']
    patrol.close()


def test_real_http_contract_for_start_and_stop():
    requests = []
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            assert self.headers['X-Internal-Token'] == 'test-token'
            assert self.path.startswith('/api/v1/internal/vehicle-commands/')
            assert self.path.endswith('/result')
            assert set(body) == {'result', 'occurred_at', 'reason'}
            requests.append(body)
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"success":true}')

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    patrol = MonitoringPatrol(':memory:', f'http://127.0.0.1:{server.server_port}', 'test-token')
    try:
        start = command()
        patrol.receive(start)
        assert patrol.flush_one()['changed']
        patrol.receive(command('STOP_PATROLLING', start['session_id']))
        assert patrol.flush_one()['changed']
        assert patrol.session_id is None
        assert len(requests) == 2
    finally:
        patrol.close()
        server.shutdown()
        server.server_close()
        worker.join()
