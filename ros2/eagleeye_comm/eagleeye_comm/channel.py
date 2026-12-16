# -*- coding: utf-8 -*-
"""차량 채널 — 관제 백엔드로 나가는 Socket.IO 연결 하나. ROS 없이 돈다 (S15P21A205-199).

**차량 쪽은 아웃바운드 연결만 한다**(명세 09 §3.9). rosbridge 를 인터넷에 열지 않는다 —
인증 없는 WebSocket 은 명령 주입 통로가 된다. 그래서 우리가 백엔드로 붙는다.

연결 규약은 백엔드 목 클라이언트(`backend/src/dev/mockLogicClient.ts`)와 글자 그대로 같게 뒀다.
그쪽이 지금 우리 자리에 앉아 있는 참조 구현이다.

    경로      socketio_path='/ws/vehicle'   (URL 뒤에 붙는 namespace 가 아니다)
    인증      헤더 X-Internal-Token
    전송      websocket 만
    보내기    send(payload)  =  emit('message', payload)
    받기      on('message')  →  type == 'command.request'

**끊겨 있으면 보내지 않고 버린다.** 목 구현의 주석과 같은 정책이다 — 끊긴 동안 쌓아 두었다가
한꺼번에 보내면 관제 화면에 지난 위치가 줄지어 찍힌다. 상태는 다음 주기에 다시 보내면 된다.

**백엔드가 없어도 노드는 죽지 않는다.** 붙을 때까지 1 → 2 → 4 → 8 … 최대 30 초 간격으로
계속 다시 붙는다(`python-socketio` 의 지수 백오프). 붙으면 heartbeat · telemetry 가 저절로
재개된다 — 이 클래스는 연결 여부만 보고 보낼지 말지를 정한다.

`python-socketio` 가 없어도 **노드는 뜬다.** 관제 연동만 꺼지고 주행은 그대로다.
"""

from __future__ import annotations

import os
import threading

COMMAND_TYPE = 'command.request'
ERROR_TYPE = 'message.error'
SOCKETIO_PATH = '/ws/vehicle'


def _load():
    try:
        import socketio
    except ImportError:
        return None
    return socketio


class VehicleChannel:
    """백엔드와의 연결 하나. 어떤 실패도 예외로 올리지 않는다."""

    def __init__(self, url, token, on_command=None, logger=None,
                 reconnect_delay=1.0, reconnect_delay_max=30.0):
        self.url = url
        self.token = token
        self.on_command = on_command
        self.logger = logger
        self.client = None
        self.sent = 0
        self.dropped = 0            # 끊겨 있어서 버린 메시지 수 — 상태 줄이 센다
        self.received = 0
        self.reconnects = 0
        self.last_error = ''
        self._lock = threading.Lock()
        self._thread = None
        self._module = _load()
        self._reconnect = (reconnect_delay, reconnect_delay_max)

    # ── 로그 — info 와 warn 을 같은 줄에서 부르지 않는다(rclpy 로거 제약) ──
    def _info(self, msg):
        if self.logger:
            self.logger.info(msg)
        else:
            print(msg)

    def _warn(self, msg):
        if self.logger:
            self.logger.warn(msg)
        else:
            print(msg)

    @property
    def available(self):
        return self._module is not None

    @property
    def connected(self):
        return bool(self.client is not None and self.client.connected)

    def start(self):
        """연결을 건다. 실패해도 False 만 돌려준다 — 뒤에서 계속 재시도한다."""
        if self._module is None:
            self._warn('python-socketio 가 없다 — 관제 연동을 끈다 '
                       '(pip3 install "python-socketio[client]")')
            return False
        delay, delay_max = self._reconnect
        # EAGLEEYE_SIO_DEBUG=1 이면 socketio · engine.io 상세 로그를 켠다 — 서버가 왜 끊는지
        # 볼 때만 쓴다(평소에는 초당 수십 줄이라 상태 줄이 묻힌다).
        chatty = os.environ.get('EAGLEEYE_SIO_DEBUG') == '1'
        self.client = self._module.Client(reconnection=True, reconnection_delay=delay,
                                          reconnection_delay_max=delay_max, logger=chatty,
                                          engineio_logger=chatty)

        @self.client.event
        def connect():                                  # noqa: ANN202 — socketio 콜백
            self._info(f'관제 연결됨 — {self.url}{SOCKETIO_PATH}')

        @self.client.event
        def disconnect():                               # noqa: ANN202
            self._warn('관제 연결 끊김 — 다시 붙는 중')

        @self.client.on('message')
        def message(raw):                               # noqa: ANN202
            self._receive(raw)

        # **붙는 일은 다른 스레드에서 한다.** `wait=False` 여도 engine.io 의 첫 요청은 동기라,
        # 멀거나 느린 백엔드(HTTPS)면 여기서 수십 초를 잡는다. 이 함수는 노드 __init__ 에서
        # 불리므로 그동안 타이머도 구독도 만들어지지 않는다 — 2026-09-21 실측: 배포 서버로
        # 띄우자 20 초 동안 상태 줄이 한 줄도 안 나왔다.
        self._thread = threading.Thread(target=self._connect_forever, name='comm-connect',
                                        daemon=True)
        self._thread.start()
        return True

    def _connect_forever(self):
        """붙고 나서 **이 스레드가 연결을 들고 있는다.**

        `connect()` 만 부르고 스레드가 끝나면 연결이 얼마 못 간다 — 2026-09-21 실측:
        배포 서버에 붙고 11 초 뒤 끊기기를 되풀이했다. 같은 서버에 순수 클라이언트로
        `wait()` 를 잡고 있으면 30 초를 유지했다(heartbeat · telemetry 5 Hz 를 보내면서).
        `client.wait()` 가 끊길 때까지 블록하며 재연결까지 맡는 것이 socketio 의 쓰임새다.
        """
        try:
            self.client.connect(self.url, socketio_path=SOCKETIO_PATH, transports=['websocket'],
                                headers={'X-Internal-Token': self.token}, wait=True,
                                wait_timeout=10)
        except Exception as exc:                        # noqa: BLE001
            self.last_error = f'{type(exc).__name__}: {str(exc)[:80]}'
            self._warn(f'[Gateway] 백엔드 연결 실패 ({self.last_error}) — 뒤에서 다시 붙는다')
            return
        try:
            self.client.wait()                          # 끊길 때까지 — 재연결도 여기서 돈다
        except Exception as exc:                        # noqa: BLE001
            self.last_error = f'{type(exc).__name__}: {str(exc)[:80]}'

    def ensure(self):
        """끊겨 있으면 다시 붙인다. 부르는 쪽이 주기적으로 부른다.

        socketio 의 자체 재연결만 믿지 않는다 — 2026-09-21 실측에서 붙은 뒤 14 초쯤에
        **우리 쪽이 CLOSE 를 보내고**(engine.io 로그) 그대로 안 붙는 경우를 봤다. 같은 서버에
        순수 클라이언트로는 30 초를 유지했으니 노드 안에서만 나는 일인데, 원인을 못 찾은
        동안에도 관제가 비어 있으면 안 된다. 붙어 있으면 아무 일도 하지 않는다.
        """
        if self._module is None or self.connected:
            return False
        if self._thread is not None and self._thread.is_alive():
            return False                                # 붙는 중이다
        self.reconnects += 1
        self._info(f'[Gateway] 다시 붙는다 (누적 {self.reconnects}회)')
        try:
            self.client.disconnect()                    # 남은 상태를 털어낸다
        except Exception:                               # noqa: BLE001
            pass
        self._thread = threading.Thread(target=self._connect_forever, name='comm-connect',
                                        daemon=True)
        self._thread.start()
        return True

    def stop(self):
        if self.client is None:
            return
        try:
            self.client.disconnect()
        except Exception:                               # noqa: BLE001
            pass

    def send(self, payload):
        """봉투째 보낸다. 끊겨 있으면 버리고 센다."""
        if not self.connected:
            self.dropped += 1
            return False
        try:
            with self._lock:
                self.client.send(payload)
            self.sent += 1
            return True
        except Exception as exc:                        # noqa: BLE001
            self.last_error = f'{type(exc).__name__}: {str(exc)[:80]}'
            self.dropped += 1
            return False

    def _receive(self, raw):
        """백엔드가 보낸 것 — 명령만 넘긴다.

        **여기서 예외가 나가면 socketio 수신 스레드가 죽는다.** 그러면 연결은 붙어 있는데
        명령만 조용히 안 오는 상태가 된다 — 가장 찾기 어려운 고장이다.
        """
        try:
            if not isinstance(raw, dict):
                return
            kind = raw.get('type')
            if kind == ERROR_TYPE:
                self._warn(f"관제가 우리 메시지를 거절했다 — {(raw.get('data') or {}).get('code')}")
                return
            if kind != COMMAND_TYPE:
                return
            self.received += 1
            if self.on_command is not None:
                self.on_command(raw)
        except Exception as exc:                        # noqa: BLE001
            self.last_error = f'{type(exc).__name__}: {str(exc)[:80]}'
            self._warn(f'명령 처리 중 예외 ({self.last_error})')
