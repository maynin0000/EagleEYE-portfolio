# -*- coding: utf-8 -*-
"""관제 연동 — 관제 이벤트 → 시연 동작 (S15P21A205-136 4단계).

    cd ros2/eagleeye_scenario && python -m pytest test/test_control_link.py -v

백엔드도 시뮬레이터도 필요 없다. 규칙(`LinkRules`)은 이벤트만 넣어 보고, 연결(`ControlLink`)은 가짜
socketio 와 로컬 로그인 서버로 본다. 이벤트 모양은 backend `sessionView` · `anomaly_events` 와 같다.
"""
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import control_link as cl  # noqa: E402

PV = 'PV_001'


def session(sid, status, vehicle=PV, route='ROUTE_A'):
    return {'session_id': sid, 'session_status': status, 'vehicle_code': vehicle, 'route_code': route}


def decision(sid, eid, what='DISPATCH'):
    return {'event_id': eid, 'session_id': sid, 'operator_decision': what}


# ── 규칙 ────────────────────────────────────────────────────
def test_a_session_places_patrol_when_created_and_starts_once_it_is_running():
    r = cl.LinkRules(PV)
    assert [a for a, _ in r.feed('session.updated', session('s1', 'CREATED'))] == ['place']
    assert r.feed('session.updated', session('s1', 'CREATED')) == [], '두 번 옮기지 않는다'
    assert [a for a, _ in r.feed('session.updated', session('s1', 'RUNNING'))] == ['start']
    # 같은 세션의 RUNNING 이 다시 와도(명령 결과 · 재전송) 두 번 띄우지 않는다.
    assert r.feed('session.updated', session('s1', 'RUNNING')) == []


def test_only_our_vehicle_counts():
    r = cl.LinkRules(PV)
    assert r.feed('session.updated', session('s1', 'RUNNING', vehicle='PV_002')) == []


def test_dispatch_fires_once_per_session_and_only_for_ours():
    r = cl.LinkRules(PV)
    r.feed('session.updated', session('s1', 'RUNNING'))
    assert r.feed('anomaly.updated', decision('s0', 'e0')) == [], '다른 세션의 출동이다'
    assert [a for a, _ in r.feed('anomaly.updated', decision('s1', 'e1'))] == ['dispatch']
    assert r.feed('anomaly.updated', decision('s1', 'e2')) == [], '세션당 첫 건만'
    assert r.feed('anomaly.updated', decision('s1', 'e3', 'WITHDRAW')) == []


def test_the_end_of_the_session_stops_and_a_new_one_starts_again():
    r = cl.LinkRules(PV)
    r.feed('session.updated', session('s1', 'RUNNING'))
    r.feed('anomaly.updated', decision('s1', 'e1'))
    assert [a for a, _ in r.feed('session.updated', session('s1', 'COMPLETED'))] == ['stop']
    assert [a for a, _ in r.feed('session.updated', session('s2', 'RUNNING'))] == ['start']
    assert [a for a, _ in r.feed('anomaly.updated', decision('s2', 'e9'))] == ['dispatch']


@pytest.mark.parametrize('end', ['COMPLETED', 'CANCELLED', 'FAILED'])
def test_every_end_state_stops(end):
    r = cl.LinkRules(PV)
    r.feed('session.updated', session('s1', 'RUNNING'))
    assert [a for a, _ in r.feed('session.updated', session('s1', end))] == ['stop']


def test_a_session_already_running_when_we_attach_is_left_alone():
    """켠 순간 돌던 세션에 시나리오를 얹지 않는다 — 사람이 모르는 사이 차가 뜬다."""
    r = cl.LinkRules(PV)
    r.feed('monitoring.snapshot', {'active_session': session('s1', 'RUNNING')})
    assert r.feed('session.updated', session('s1', 'RUNNING')) == []
    assert r.feed('session.updated', session('s1', 'CREATED')) == [], '돌던 차를 옮기지 않는다'
    assert r.feed('anomaly.updated', decision('s1', 'e1')) == []
    assert r.feed('session.updated', session('s1', 'COMPLETED')) == [], '우리가 띄운 것이 아니다'
    assert [a for a, _ in r.feed('session.updated', session('s2', 'RUNNING'))] == ['start']


def test_a_reconnect_snapshot_does_not_orphan_our_own_session():
    """다시 붙으면 스냅숏이 또 온다. 우리가 띄운 세션이면 그대로 따라간다."""
    r = cl.LinkRules(PV)
    r.feed('session.updated', session('s1', 'RUNNING'))
    r.feed('monitoring.snapshot', {'active_session': session('s1', 'RUNNING')})
    assert [a for a, _ in r.feed('anomaly.updated', decision('s1', 'e1'))] == ['dispatch']
    assert [a for a, _ in r.feed('session.updated', session('s1', 'COMPLETED'))] == ['stop']


# ── 연결 · 걸기 ─────────────────────────────────────────────
class FakePresets:
    def list(self):
        return [{'name': 'demo'}, {'name': 'collect'}]


class FakeCourses:
    def __init__(self, app):
        self.app = app

    def place_code(self, map_name, code):
        self.app.calls.append(('place', code))
        return {'moved': True} if code == 'ROUTE_A' else None


class FakeApp:
    def __init__(self):
        self.presets = FakePresets()
        self.config = {'mode': cfgmod.MODE_DEMO, 'map': 'R_KR_PR_Sangam_NoBuildings'}
        self.patrol_courses = FakeCourses(self)
        self.status = 'READY'
        self.calls = []
        self.logs = []

    def log(self, kind, text):
        self.logs.append((kind, text))

    def state(self):
        return {'status': self.status}

    def load_preset(self, name):
        self.calls.append(('load', name))
        self.config = {'mode': cfgmod.MODE_COLLECT if name == 'collect' else cfgmod.MODE_DEMO,
                       'map': 'R_KR_PR_Sangam_NoBuildings'}

    def start(self, place_patrol=True):
        # 관제 연동의 시작은 PATROL 을 다시 옮기지 않는다 — CREATED 때 옮겼다.
        assert place_patrol is False
        self.calls.append(('start',))
        self.status = 'RUNNING'

    def stop(self):
        self.calls.append(('stop',))
        self.status = 'READY'

    def fire_cue(self, name):
        self.calls.append(('fire', name))


class FakeClient:
    def __init__(self, **_kw):
        self.handlers, self.emitted = {}, []

    def on(self, name, fn):
        self.handlers[name] = fn

    def connect(self, *_a, **_kw):
        raise ConnectionError('시험에서는 붙지 않는다')

    def wait(self):
        pass

    def disconnect(self):
        pass

    def emit(self, name, payload):
        self.emitted.append((name, payload))


class FakeSocketio:
    Client = FakeClient


def _wait_for(pred, sec=2.0):
    end = time.time() + sec
    while time.time() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture()
def creds(monkeypatch):
    monkeypatch.setenv(cl.ENV_OPERATOR_ID, 'operator01')
    monkeypatch.setenv(cl.ENV_OPERATOR_PASSWORD, 'pw')


@pytest.fixture()
def link(creds):
    app = FakeApp()
    lk = cl.ControlLink(app, url='http://127.0.0.1:9', vehicle_code=PV)
    lk._socketio = FakeSocketio
    yield lk, app
    lk.close()


def test_it_will_not_turn_on_without_an_account(monkeypatch):
    monkeypatch.delenv(cl.ENV_OPERATOR_ID, raising=False)
    monkeypatch.delenv(cl.ENV_OPERATOR_PASSWORD, raising=False)
    lk = cl.ControlLink(FakeApp())
    lk._socketio = FakeSocketio
    with pytest.raises(cfgmod.ConfigError) as err:
        lk.configure({'enabled': True})
    assert cl.ENV_OPERATOR_ID in str(err.value)
    assert lk.view()['enabled'] is False and lk.view()['credentials'] is False


def test_it_will_not_turn_on_without_socketio(creds):
    lk = cl.ControlLink(FakeApp())
    lk._socketio = None
    with pytest.raises(cfgmod.ConfigError) as err:
        lk.configure({'enabled': True})
    assert 'python-socketio' in str(err.value)


def test_an_unknown_preset_is_refused(link):
    lk, _app = link
    with pytest.raises(cfgmod.ConfigError):
        lk.configure({'preset': 'nope'})
    assert lk.configure({'preset': 'demo'})['preset'] == 'demo'


def test_events_drive_the_app_in_order(link):
    lk, app = link
    lk.configure({'enabled': True, 'preset': 'demo'})
    lk._on_message({'type': 'monitoring.snapshot', 'data': {'active_session': None}})
    lk._on_message({'type': 'session.updated', 'data': session('s1', 'CREATED')})
    lk._on_message({'type': 'session.updated', 'data': session('s1', 'RUNNING')})
    lk._on_message(json.dumps({'type': 'anomaly.updated', 'data': decision('s1', 'e1')}))   # 문자열로 와도
    lk._on_message({'type': 'session.updated', 'data': session('s1', 'COMPLETED')})
    assert _wait_for(lambda: len(app.calls) == 5), app.calls
    assert app.calls == [('place', 'ROUTE_A'), ('load', 'demo'), ('start',), ('fire', cl.DISPATCH_SIGNAL),
                         ('stop',)]
    assert lk.view()['session']['session_status'] == 'COMPLETED'


def test_a_course_without_a_start_position_is_left_where_it_is(link):
    lk, app = link
    lk.configure({'enabled': True})
    lk._on_message({'type': 'session.updated', 'data': session('s1', 'CREATED', route='ROUTE_B')})
    assert _wait_for(lambda: any('출발 위치가 없다' in t for _k, t in app.logs)), app.logs


def test_a_collect_preset_is_never_started(link):
    lk, app = link
    lk.configure({'enabled': True, 'preset': 'collect'})
    lk._on_message({'type': 'session.updated', 'data': session('s1', 'RUNNING')})
    assert _wait_for(lambda: 'start 실패' in lk.view()['last_error']), lk.view()
    assert ('start',) not in app.calls
    assert '실제 시연' in lk.view()['last_error']


def test_a_running_scenario_is_not_restarted(link):
    lk, app = link
    app.status = 'RUNNING'
    lk.configure({'enabled': True})
    lk._on_message({'type': 'session.updated', 'data': session('s1', 'RUNNING')})
    assert _wait_for(lambda: any('이미 돈다' in t for _k, t in app.logs)), app.logs
    assert app.calls == []


@pytest.mark.parametrize('raw', ['{not json', 42, {'type': 'session.updated', 'data': [1, 2]},
                                 {'type': 'session.updated', 'data': {'session_id': ['x'], 'session_status': 'RUNNING'}}])
def test_odd_messages_never_raise_into_the_socket_thread(link, raw):
    lk, _app = link
    lk._on_message(raw)          # 예외가 나면 이 시험이 실패한다


def test_auth_messages_set_the_state(link):
    lk, _app = link
    lk.configure({'enabled': True})
    lk._on_message({'type': 'auth.ok', 'data': {'operator': {'login_id': 'operator01'}}})
    assert lk.view()['authed'] is True
    lk._on_message({'type': 'auth.error', 'data': {'message': '토큰이 만료되었거나 올바르지 않습니다.'}})
    assert lk.view()['authed'] is False and '만료' in lk.view()['last_error']


class _Login(BaseHTTPRequestHandler):
    seen = []

    def log_message(self, *_a):
        pass

    def do_POST(self):                                       # noqa: N802
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        _Login.seen.append((self.path, body))
        ok = body == {'login_id': 'operator01', 'password': 'pw'}
        out = ({'success': True, 'data': {'access_token': 'tok-123'}} if ok else
               {'success': False, 'error': {'code': 'UNAUTHORIZED', 'message': '아이디 또는 비밀번호가 올바르지 않습니다.'}})
        raw = json.dumps(out).encode()
        self.send_response(200 if ok else 401)
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)


@pytest.fixture()
def login_server():
    srv = HTTPServer(('127.0.0.1', 0), _Login)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield 'http://127.0.0.1:%d' % srv.server_port
    srv.shutdown()


def test_connecting_logs_in_and_authenticates_with_the_token(link, login_server):
    lk, _app = link
    lk.url = login_server
    lk.configure({'enabled': True})
    lk._on_connect()
    assert _Login.seen[-1] == (cl.LOGIN_PATH, {'login_id': 'operator01', 'password': 'pw'})
    assert lk._client.emitted[-1] == ('message', {'type': 'auth', 'data': {'access_token': 'tok-123'}})


def test_a_wrong_password_is_reported(link, login_server, monkeypatch):
    lk, app = link
    lk.url = login_server
    monkeypatch.setenv(cl.ENV_OPERATOR_PASSWORD, 'wrong')
    lk.configure({'enabled': True})
    lk._on_connect()
    assert '401' in lk.view()['last_error'] and '올바르지 않습니다' in lk.view()['last_error']
    assert lk._client.emitted == []
