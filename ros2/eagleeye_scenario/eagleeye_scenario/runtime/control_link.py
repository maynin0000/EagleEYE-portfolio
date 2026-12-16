# -*- coding: utf-8 -*-
"""관제 연동 — 관제 모니터링 채널을 구독해 시연 큐를 움직인다 (S15P21A205-136 4단계).

    관제(EC2) ──/ws/monitoring──▶ 여기 ──▶ 프리셋 불러오기 · 시작 · 외부 신호 · 정지

**관리 PC 가 먼저 붙는다(아웃바운드).** 백엔드가 관리 PC 의 `/api/cue/fire` 를 부르면 EC2 → 관리 PC 인바운드라
NAT 에 막힌다(명세 09 §3.9). 그래서 관제 화면과 같은 채널에 **읽기만** 하는 구독자로 붙는다 — 백엔드는 이 노드의
존재를 모르고, 관제가 죽어도 시연은 계속된다(설계 문서 §6 A안).

**모니터링 채널 하나로 전부 받는다.** 출동 확정(DISPATCH)은 차량 명령을 만들지 않아(backend
anomalyDecisions.ts) ROS 쪽 `/comm/command` 로는 알 수 없다. 세션도 같은 채널에서 받아 순서가 어긋나지 않게 한다.

    이벤트                조건                                         동작
    session.updated       우리 차 세션이 PLACE_ON(CREATED)              PATROL 을 그 경로의 출발 위치로 옮기기
    session.updated       우리 차 세션이 START_ON(RUNNING)              프리셋 불러오기 → 시작
    anomaly.updated       그 세션의 operator_decision == 'DISPATCH'     외부 신호 POLICE_DISPATCH — 세션당 첫 건만
    session.updated       그 세션이 COMPLETED · CANCELLED · FAILED      정지

- **RUNNING 에서 시작한다.** 순찰 시작 명령이 COMPLETED 로 돌아와야(comm 이 판단 상태로 확인) 세션이 RUNNING 이
  된다 — 순찰차가 서 있는데 SUSPECT 만 먼저 달리는 일이 없다. 바꾸려면 `START_ON` 하나다.
- **CREATED 에서 PATROL 을 옮긴다.** 코스 표에 그 경로 번호의 출발 위치(`start_m`)가 있을 때만이다 — 없으면 차는
  MORAI 가 둔 자리에서 출발한다(`runtime/patrol_courses.py`). 순찰 시작 명령이 같은 때 차로 가므로 옮기는 동안
  판단이 이미 출발했을 수 있다 — 그래도 서 있다 막 굴러가는 때라 튀는 폭이 작고, 판단은 옮긴 자리에서 코스를
  다시 잡는다(200c8c1). RUNNING 이 된 뒤에 옮기면 코스를 돌던 차가 튄다.
- **붙기 전에 이미 돌던 세션은 건드리지 않는다.** 연동을 켠 순간 돌던 세션에 시나리오를 얹으면 사람이 모르는
  사이 차가 스폰된다. 붙을 때 받는 스냅숏의 세션은 기억만 해 두고, 그 뒤에 새로 RUNNING 이 된 세션만 받는다.
- **기본은 꺼져 있다.** 관리 페이지 `관제 연동` 카드에서 켠다. 켜 두지 않았는데 누가 관제에서 순찰을 시작해도
  시뮬레이터에 차가 뜨지 않게 하려는 것이다. 켠 상태는 노드를 다시 띄우면 꺼진다.
- **실제 시연 모드만 시작한다.** 프리셋이 `데이터 수집` 이면 시나리오 노드가 PATROL 을 gRPC 로 몰아 순찰 스택의
  제어 노드와 싸운다. 그런 프리셋은 시작하지 않고 기록에 남긴다.

인증 — 모니터링 채널은 붙은 뒤 5초 안에 운용자 JWT 로 인증해야 한다(backend realtime/server.ts). 토큰은
`POST /api/v1/auth/login` 으로 받는다. 계정은 **환경변수로만** 준다(`EAGLEEYE_OPERATOR_ID` ·
`EAGLEEYE_OPERATOR_PASSWORD`) — 파라미터로 적으면 리포와 `ps` 에 남는다(comm 의 내부 토큰과 같은 규칙).
붙을 때마다 로그인한다. 토큰 유효기간(기본 12시간)을 따로 셀 일이 없다.

`python-socketio` 가 없어도 노드는 뜬다 — 연동만 못 켠다(comm 의 차량 채널과 같다).
"""
from __future__ import annotations

import json
import os
import queue
import threading
import time
import urllib.error
import urllib.request

from . import config as cfgmod

SOCKETIO_PATH = '/ws/monitoring'
LOGIN_PATH = '/api/v1/auth/login'
ENV_OPERATOR_ID = 'EAGLEEYE_OPERATOR_ID'
ENV_OPERATOR_PASSWORD = 'EAGLEEYE_OPERATOR_PASSWORD'

# 이 상태가 되면 PATROL 을 그 경로의 출발 위치로 옮긴다 — 순찰이 굴러가기 전이다.
PLACE_ON = 'CREATED'
# 이 상태가 되면 시나리오를 시작한다. 'CREATED' 로 바꾸면 순찰 시작 명령과 동시에 뜬다.
START_ON = 'RUNNING'
# 이 상태 중 하나가 되면 정지한다 — 세션이 끝났다.
ENDED = ('COMPLETED', 'CANCELLED', 'FAILED')
# 출동 확정이 쏘는 외부 신호. 차량 큐가 이 이름을 트리거로 쓴다(config.EXTERNAL_NAMES).
DISPATCH_SIGNAL = 'POLICE_DISPATCH'

LOGIN_TIMEOUT_SEC = 5.0


def _load_socketio():
    try:
        import socketio
    except ImportError:
        return None
    return socketio


class LinkRules:
    """관제 이벤트 → 시연 동작. 소켓도 시뮬레이터도 모른다 — 시험이 이것만 본다.

    `feed(type, data)` 는 할 일 목록 `[(동작, 데이터)]` 를 돌려준다. 동작은 'place' · 'start' · 'dispatch' · 'stop'.
    """

    def __init__(self, vehicle_code):
        self.vehicle_code = vehicle_code
        self.running = None          # 우리가 시나리오를 띄운 세션 id
        self.preexisting = None      # 붙을 때 이미 돌던 세션 id — 건드리지 않는다
        self.dispatched = set()      # 출동 신호를 이미 쏜 세션 id
        self.placed = set()          # PATROL 을 이미 옮긴 세션 id

    def _ours(self, data):
        code = (data or {}).get('vehicle_code')
        # 세션 뷰에는 차량 코드가 붙어 온다(backend sessionView). 없으면 한 대 구성이라 받는다.
        return code is None or code == self.vehicle_code

    def feed(self, kind, data):
        data = data or {}
        if kind == 'monitoring.snapshot':
            active = data.get('active_session')
            if active and self._ours(active) and active.get('session_id') != self.running:
                self.preexisting = active.get('session_id')
            return []
        if kind == 'session.updated':
            if not self._ours(data):
                return []
            sid, status = data.get('session_id'), data.get('session_status')
            if not sid:
                return []
            if status == PLACE_ON and sid != self.preexisting and sid not in self.placed:
                self.placed.add(sid)
                return [('place', data)]
            if status == START_ON and sid != self.running and sid != self.preexisting:
                self.running = sid
                return [('start', data)]
            if status in ENDED:
                if sid == self.preexisting:
                    self.preexisting = None
                if sid == self.running:
                    self.running = None
                    self.dispatched.discard(sid)
                    return [('stop', data)]
            return []
        if kind == 'anomaly.updated':
            sid = data.get('session_id')
            if (data.get('operator_decision') == 'DISPATCH' and sid and sid == self.running
                    and sid not in self.dispatched):
                self.dispatched.add(sid)
                return [('dispatch', data)]
            return []
        return []


class ControlLink:
    """관리 페이지의 관제 연동. 켜면 모니터링 채널에 붙고, 받은 이벤트를 `LinkRules` 로 동작으로 바꿔 앱에 건다.

    동작은 **일꾼 스레드 하나가 차례로** 건다 — 시작은 스폰 · 맵 확인으로 수 초가 걸리는데, 소켓 콜백에서 돌리면
    그동안 다음 이벤트(출동 확정)를 못 받는다.
    """

    def __init__(self, app, url='http://127.0.0.1:3000', vehicle_code='PV_001'):
        self.app = app
        self.url = (url or '').rstrip('/')
        self.vehicle_code = vehicle_code
        self.rules = LinkRules(vehicle_code)
        self.enabled = False
        self.preset = ''             # 세션이 시작되면 불러올 프리셋. 비우면 지금 설정 그대로
        self.connected = False
        self.authed = False
        self.last_error = ''
        self.last_event = ''         # 마지막으로 받은 이벤트 한 줄 — 화면이 보인다
        self.session = None          # 지금 따라가는 세션 {session_id, session_status, route_code}
        self._socketio = _load_socketio()
        self._client = None
        self._thread = None
        self._jobs = queue.Queue()
        self._lock = threading.RLock()
        threading.Thread(target=self._work, name='control-link-work', daemon=True).start()

    # ── 설정 ──
    @staticmethod
    def credentials():
        return os.environ.get(ENV_OPERATOR_ID, ''), os.environ.get(ENV_OPERATOR_PASSWORD, '')

    def view(self):
        login_id, password = self.credentials()
        with self._lock:
            return {
                'enabled': self.enabled,
                'available': self._socketio is not None,
                'credentials': bool(login_id and password),
                'login_id': login_id,
                'url': self.url,
                'vehicle_code': self.vehicle_code,
                'preset': self.preset,
                'connected': self.connected,
                'authed': self.authed,
                'session': self.session,
                'last_event': self.last_event,
                'last_error': self.last_error,
                'start_on': START_ON,
            }

    def configure(self, raw):
        """화면에서 온 설정 — `enabled` · `preset`. 켜기 전에 되는지 먼저 본다."""
        if 'preset' in raw:
            name = str(raw.get('preset') or '').strip()
            if name and name not in [p['name'] for p in self.app.presets.list()]:
                raise cfgmod.ConfigError('없는 프리셋이다: %s' % name)
            with self._lock:
                self.preset = name
        if 'enabled' in raw:
            on = bool(raw.get('enabled'))
            if on and not self.enabled:
                self._enable()
            elif not on and self.enabled:
                self._disable()
        return self.view()

    def _enable(self):
        if self._socketio is None:
            raise cfgmod.ConfigError('python-socketio 가 없다 — pip3 install "python-socketio[client]" 뒤 노드를 다시 띄운다')
        login_id, password = self.credentials()
        if not (login_id and password):
            raise cfgmod.ConfigError('운용자 계정이 없다 — 노드를 띄우는 셸에서 %s · %s 를 export 한다'
                                     % (ENV_OPERATOR_ID, ENV_OPERATOR_PASSWORD))
        with self._lock:
            self.enabled = True
            self.last_error = ''
            self.rules = LinkRules(self.vehicle_code)   # 켤 때마다 새로 — 지난번 세션 기억을 끌고 오지 않는다
        self._client = self._socketio.Client(reconnection=True, reconnection_delay=1,
                                             reconnection_delay_max=30, logger=False, engineio_logger=False)
        client = self._client
        client.on('connect', self._on_connect)
        client.on('disconnect', self._on_disconnect)
        client.on('message', self._on_message)
        self._thread = threading.Thread(target=self._hold, args=(client,), name='control-link', daemon=True)
        self._thread.start()
        self.app.log('info', '관제 연동 켬 — %s%s (%s)' % (self.url, SOCKETIO_PATH, self.vehicle_code))

    def _disable(self):
        with self._lock:
            self.enabled = False
            client, self._client = self._client, None
            self.connected = self.authed = False
            self.session = None
        if client is not None:
            try:
                client.disconnect()
            except Exception:                              # noqa: BLE001 — 끄는 길은 막히면 안 된다
                pass
        self.app.log('info', '관제 연동 끔 — 돌던 시나리오는 그대로 둔다')

    def close(self):
        if self.enabled:
            self._disable()

    # ── 연결 ──
    def _hold(self, client):
        """붙고 끊길 때까지 연결을 든다 — 재연결은 socketio 가 한다(comm 차량 채널 `_connect_forever` 와 같다).

        첫 연결이 실패하면 socketio 는 다시 붙지 않는다. 그래서 켜져 있는 동안 여기서 다시 시도한다.
        """
        delay = 1.0
        while self.enabled and client is self._client:
            try:
                client.connect(self.url, socketio_path=SOCKETIO_PATH, transports=['websocket'],
                               wait=True, wait_timeout=10)
                delay = 1.0
                client.wait()
            except Exception as exc:                       # noqa: BLE001
                with self._lock:
                    self.last_error = '연결 실패 — %s: %s' % (type(exc).__name__, str(exc)[:120])
            if not (self.enabled and client is self._client):
                return
            time.sleep(delay)
            delay = min(delay * 2, 30.0)

    def _on_connect(self):
        with self._lock:
            self.connected = True
            self.authed = False
        try:
            token = self._login()
        except Exception as exc:                           # noqa: BLE001
            with self._lock:
                self.last_error = '로그인 실패 — %s' % exc
            self.app.log('error', '관제 연동 — 로그인 실패: %s' % exc)
            return
        # 모니터링 채널은 JSON 한 덩어리를 message 로 받는다(관제 화면과 같은 규약).
        self._client.emit('message', {'type': 'auth', 'data': {'access_token': token}})

    def _on_disconnect(self, *_args):
        with self._lock:
            self.connected = self.authed = False

    def _login(self):
        login_id, password = self.credentials()
        body = json.dumps({'login_id': login_id, 'password': password}).encode('utf-8')
        req = urllib.request.Request(self.url + LOGIN_PATH, data=body,
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=LOGIN_TIMEOUT_SEC) as res:
                data = json.loads(res.read().decode('utf-8'))
        except urllib.error.HTTPError as exc:
            try:
                why = json.loads(exc.read().decode('utf-8')).get('error', {})
                why = why.get('message') if isinstance(why, dict) else why
            except Exception:                              # noqa: BLE001
                why = ''
            raise RuntimeError('HTTP %d %s' % (exc.code, why or ''))
        token = ((data or {}).get('data') or {}).get('access_token')
        if not token:
            raise RuntimeError('응답에 access_token 이 없다')
        return token

    # ── 받기 ──
    def _on_message(self, raw):
        """**예외를 내보내지 않는다.** socketio 수신 스레드가 죽으면 연결은 붙어 있는데 이벤트만 조용히 안 온다
        (eagleeye_comm README 의 같은 규칙). 모르는 모양의 메시지는 기록만 남기고 버린다."""
        try:
            self._receive(raw)
        except Exception as exc:                           # noqa: BLE001
            with self._lock:
                self.last_error = '받은 메시지를 못 읽었다 — %s: %s' % (type(exc).__name__, exc)

    def _receive(self, raw):
        if isinstance(raw, str):
            try:
                raw = json.loads(raw)
            except ValueError:
                return
        if not isinstance(raw, dict):
            return
        kind, data = raw.get('type'), raw.get('data') or {}
        if not isinstance(data, dict):
            return
        if kind == 'auth.ok':
            with self._lock:
                self.authed = True
                self.last_error = ''
            self.app.log('ok', '관제 연동 — 인증됨 (%s)' % ((data.get('operator') or {}).get('login_id') or '운용자'))
            return
        if kind == 'auth.error':
            with self._lock:
                self.authed = False
                self.last_error = '인증 거부 — %s' % data.get('message', '')
            self.app.log('error', '관제 연동 — 인증 거부: %s' % data.get('message', ''))
            return
        if kind == 'session.updated' and self.rules._ours(data):
            with self._lock:
                self.session = {k: data.get(k) for k in ('session_id', 'session_status', 'route_code')}
        if kind == 'monitoring.snapshot':
            active = data.get('active_session')
            with self._lock:
                self.session = ({k: active.get(k) for k in ('session_id', 'session_status', 'route_code')}
                                if active and self.rules._ours(active) else None)
        if kind in ('session.updated', 'anomaly.updated', 'monitoring.snapshot'):
            with self._lock:
                self.last_event = '%s %s' % (time.strftime('%H:%M:%S'), kind)
                actions = self.rules.feed(kind, data)
            for action in actions:
                self._jobs.put(action)

    # ── 걸기 ──
    def _work(self):
        while True:
            action, data = self._jobs.get()
            try:
                getattr(self, '_do_' + action)(data)
            except Exception as exc:                       # noqa: BLE001 — 한 건이 실패해도 다음 이벤트는 받는다
                with self._lock:
                    self.last_error = '%s 실패 — %s: %s' % (action, type(exc).__name__, exc)
                self.app.log('error', '관제 연동 — %s 실패: %s' % (action, exc))

    def _do_start(self, session):
        what = '세션 %s (%s)' % (str(session.get('session_id'))[:8], session.get('route_code') or '경로 ?')
        if self.app.state().get('status') in ('STARTING', 'RUNNING'):
            self.app.log('warn', '관제 연동 — %s 이 시작됐지만 시나리오가 이미 돈다. 그대로 둔다' % what)
            return
        preset = self.preset
        if preset:
            self.app.load_preset(preset)
        mode = self.app.config.get('mode')
        if mode != cfgmod.MODE_DEMO:
            raise cfgmod.ConfigError('운용 모드가 %s 다 — 실제 시연(%s)만 연동으로 시작한다. 데이터 수집이면 시나리오 '
                                     '노드가 PATROL 을 몰아 순찰 스택과 싸운다' % (mode, cfgmod.MODE_DEMO))
        self.app.log('info', '관제 연동 — %s 시작 → 시나리오 시작%s' % (what, ' (프리셋 %s)' % preset if preset else ''))
        # PATROL 은 옮기지 않는다 — CREATED 때 이미 출발 위치로 옮겼고(`_do_place`), 지금은 코스를 돌고 있다.
        self.app.start(place_patrol=False)

    def _do_place(self, session):
        code = session.get('route_code')
        done = self.app.patrol_courses.place_code(self.app.config['map'], code)
        if done is None:
            self.app.log('info', '관제 연동 — 순찰 경로 %s 에 출발 위치가 없다. PATROL 은 그 자리에서 출발한다'
                         % (code or '?'))

    def _do_dispatch(self, event):
        self.app.log('info', '관제 연동 — 출동 확정 (사건 %s) → %s' % (str(event.get('event_id'))[:8], DISPATCH_SIGNAL))
        self.app.fire_cue(DISPATCH_SIGNAL)

    def _do_stop(self, session):
        self.app.log('info', '관제 연동 — 세션 %s → 시나리오 정지' % session.get('session_status'))
        self.app.stop()
