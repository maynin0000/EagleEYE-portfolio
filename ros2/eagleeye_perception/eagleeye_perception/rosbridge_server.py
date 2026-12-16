"""rosbridge 수신 서버 — MORAI 가 붙어서 센서 데이터를 JSON 으로 밀어 넣는다.

**왜 필요한가.** MORAI 26.R1.H3 의 ROS 2 네이티브 경로는 GPS·IMU 만 실제로
발행한다. 카메라·LiDAR·레이더는 토픽을 광고하고 DDS 엔드포인트 매칭까지
되는데 데이터가 한 건도 오지 않는다(30초 청취에서 GPS 301 · IMU 599 대
카메라·LiDAR·레이더 0). 이 셋은 센서의 Sensor Network 를 **ROS** 로 두고
rosbridge 로 받아야 한다.

**연결 방향이 거꾸로다.** 흔한 rosbridge 는 서버가 로봇 쪽에 있지만, MORAI 는
**클라이언트로 우리에게 붙는다.** 그래서 우리가 9090 을 열고 기다린다. 그리고
MORAI 의 센서 단위 브리지는 끊기면 스스로 재접속하지 않으므로, 시뮬을 재시작한
뒤에는 Sensor Properties 에서 Disconnect → Connect 를 한 번 눌러야 한다.

의존성을 늘리지 않으려고 WebSocket 핸드셰이크와 프레이밍을 직접 구현했다.
필요한 것은 텍스트 프레임 수신뿐이라 분량이 크지 않다.

프로토콜 — 접속하면 우리가 subscribe 를 보내고, 상대가 publish 를 흘린다.
    → {"op":"subscribe","topic":"/radar","type":"morai_msgs/RadarDetections"}
    ← {"op":"publish","topic":"/radar","msg":{...}}
"""

import base64
import hashlib
import json
import socket
import struct
import threading

_WS_MAGIC = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

OP_CONT = 0x0
OP_TEXT = 0x1
OP_BINARY = 0x2
OP_CLOSE = 0x8
OP_PING = 0x9
OP_PONG = 0xA


def _accept_key(client_key):
    digest = hashlib.sha1((client_key + _WS_MAGIC).encode()).digest()
    return base64.b64encode(digest).decode()


def _handshake(conn, say=None):
    """HTTP Upgrade 를 받아 101 을 돌려준다. 실패하면 False.

    실패를 조용히 삼키면 화면에는 "대기 중" 만 남아서 무엇이 잘못됐는지 알
    방법이 없다. 실제로 그 상태로 한참을 헤맸다. 실패 이유와 상대가 보낸
    첫 줄을 남긴다.
    """
    def fail(why, blob=b''):
        if say:
            head = blob[:120].decode('utf-8', 'replace').replace('\r\n', ' | ')
            say(f'핸드셰이크 실패: {why}' + (f' — 받은 것: {head!r}' if head else ''),
                warn=True)
        return False

    data = b''
    while b'\r\n\r\n' not in data:
        try:
            chunk = conn.recv(4096)
        except OSError as exc:
            return fail(f'수신 오류 {exc}', data)
        if not chunk:
            return fail('상대가 헤더 도중에 끊음', data)
        data += chunk
        if len(data) > 65536:
            return fail('헤더가 64KB 를 넘음', data)

    key = None
    for line in data.split(b'\r\n'):
        if line.lower().startswith(b'sec-websocket-key:'):
            key = line.split(b':', 1)[1].strip().decode()
            break
    if not key:
        return fail('Sec-WebSocket-Key 헤더가 없음 (WebSocket 요청이 아님)', data)

    conn.sendall(
        b'HTTP/1.1 101 Switching Protocols\r\n'
        b'Upgrade: websocket\r\n'
        b'Connection: Upgrade\r\n'
        b'Sec-WebSocket-Accept: ' + _accept_key(key).encode() + b'\r\n\r\n')
    return True


def _unmask(payload, mask):
    """마스크 4바이트를 길이만큼 늘려 큰 정수 XOR 한 번으로 벗긴다.

    RFC 6455 상 클라이언트→서버 프레임은 반드시 마스킹되므로 MORAI 가 보내는
    **모든 바이트**가 여기를 지난다. 바이트 단위 제너레이터로 돌리면
    250 ns/byte 가 나오는데, 1 MB 짜리 LiDAR 프레임 한 장에 250 ms 다.
    수신 스레드가 그동안 소켓을 안 읽으니 커널 버퍼에 쌓이고, LiDAR 가
    4.6 Hz 위로 못 올라간다. 실측에서 이 한 줄이 프로세스 CPU 의 75% 였다.

    정수 XOR 은 같은 일을 C 레벨에서 한 번에 한다 — 640 KB 기준 162 ms → 5.7 ms.
    선행 0 바이트는 to_bytes(n) 이 되살리므로 결과는 바이트 단위로 동일하다.
    """
    n = len(payload)
    if not n:
        return payload
    full = mask * (n // 4 + 1)
    return (int.from_bytes(payload, 'big')
            ^ int.from_bytes(full[:n], 'big')).to_bytes(n, 'big')


def _recv_exact(conn, n):
    buf = b''
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def _recv_frame(conn):
    """한 프레임 수신 → (opcode, payload, fin). 연결이 닫히면 (None, None, None)."""
    head = _recv_exact(conn, 2)
    if not head:
        return None, None, None
    b0, b1 = head[0], head[1]
    fin = bool(b0 & 0x80)
    opcode = b0 & 0x0F
    masked = b1 & 0x80
    length = b1 & 0x7F

    if length == 126:
        ext = _recv_exact(conn, 2)
        if not ext:
            return None, None, None
        length = struct.unpack('!H', ext)[0]
    elif length == 127:
        ext = _recv_exact(conn, 8)
        if not ext:
            return None, None, None
        length = struct.unpack('!Q', ext)[0]

    mask = _recv_exact(conn, 4) if masked else None
    if masked and mask is None:
        return None, None, None

    payload = _recv_exact(conn, length) if length else b''
    if payload is None:
        return None, None, None
    if masked:
        payload = _unmask(payload, mask)
    return opcode, payload, fin


def _send_frame(conn, payload, opcode=OP_TEXT):
    """서버 → 클라이언트는 마스킹하지 않는다."""
    n = len(payload)
    if n < 126:
        header = struct.pack('!BB', 0x80 | opcode, n)
    elif n < (1 << 16):
        header = struct.pack('!BBH', 0x80 | opcode, 126, n)
    else:
        header = struct.pack('!BBQ', 0x80 | opcode, 127, n)
    conn.sendall(header + payload)


class RosbridgeServer:
    """9090 을 열고 MORAI 가 붙기를 기다린다.

    수신한 메시지는 토픽별 콜백으로 넘긴다. 콜백은 서버 스레드에서 불리므로
    무거운 일을 하지 않는다 — 최신 값만 저장하고 제어 루프에서 쓰는 식으로 둔다.
    """

    def __init__(self, port=9090, host='0.0.0.0', logger=None):
        self.port = port
        self.host = host
        self.logger = logger
        self._subs = {}          # topic -> (msg_type, callback)
        self._thread = None
        self._sock = None
        self._stop = threading.Event()
        # **연결은 여러 개다.** MORAI 는 센서마다 소켓을 따로 연다 — 실측 6개(GPS · IMU · LiDAR ·
        # Radar · Camera + 여분). 참/거짓 하나로 들고 있으면 그중 **하나만 끊겨도 전체가 '미연결'** 이
        # 되어, 나머지 다섯이 멀쩡히 흐르는데도 "MORAI 에서 다시 누르라" 는 경고가 끝없이 나왔다
        # (2026-09-23 — 그 사이 실제 원인은 딴 데 있었는데 이 줄에 가려 보이지 않았다).
        self._links = 0
        self._links_lock = threading.Lock()

    @property
    def connected(self):
        """하나라도 붙어 있으면 연결된 것이다(위 _links 주석)."""
        return self._links > 0

    @property
    def links(self):
        return self._links

    def _say(self, msg, warn=False):
        """로그 한 줄.

        **info 와 warn 을 같은 줄에서 부르면 안 된다.** rclpy 의 로거는
        호출 위치(파일:줄:함수)로 상태를 캐시해서, 같은 자리가 심각도를 바꾸면
        `ValueError: Logger severity cannot be changed between calls.` 를 던진다.
        그 예외는 여기서 끝나지 않는다 — 이 함수는 WebSocket 처리 스레드에서
        불리므로 스레드가 통째로 죽고, MORAI 연결이 끊긴다. 증상은 "센서 하나만
        수신이 멎음" 이라 로그 예외와 연결 짓기 어렵다.

        분기를 호출 위치로 나눠 둔다. 줄이 다르면 캐시도 다르다.
        """
        if not self.logger:
            print(msg)
        elif warn:
            self.logger.warn(msg)
        else:
            self.logger.info(msg)

    def subscribe(self, topic, msg_type, callback):
        self._subs[topic] = (msg_type, callback)

    def start(self):
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        try:
            if self._sock:
                self._sock.close()
        except Exception:  # noqa: BLE001
            pass

    def _serve(self):
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._sock.bind((self.host, self.port))
            # MORAI 는 센서마다 연결을 따로 연다. 5종이면 5개, 재접속이 겹치면
            # 더 온다. 백로그가 모자라면 커널 큐에 쌓인 채 accept 되지 않는다.
            self._sock.listen(16)
            self._sock.settimeout(1.0)
        except Exception as exc:  # noqa: BLE001
            self._say(f'rosbridge 바인드 실패 :{self.port} ({exc}) — '
                      f'이전 실행이 살아 있는지 확인할 것', warn=True)
            return

        self._say(f'rosbridge 서버 대기 중 :{self.port} — '
                  f'MORAI 센서의 Disconnect → Connect 를 누를 것')

        while not self._stop.is_set():
            try:
                conn, addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError as exc:
                if not self._stop.is_set():
                    self._say(f'accept 중단 ({exc}) — 더는 접속을 못 받는다',
                              warn=True)
                break
            self._say(f'접속 수락 {addr[0]}:{addr[1]}')
            threading.Thread(target=self._handle, args=(conn, addr),
                             daemon=True).start()

    def _handle(self, conn, addr):
        try:
            if not _handshake(conn, self._say):
                conn.close()
                return
            with self._links_lock:
                self._links += 1
                count = self._links
            self._say(f'rosbridge 연결됨 {addr[0]}:{addr[1]} (연결 {count})')

            for topic, (msg_type, _cb) in self._subs.items():
                _send_frame(conn, json.dumps({
                    'op': 'subscribe', 'topic': topic, 'type': msg_type,
                }).encode())

            # MORAI 는 카메라·LiDAR·레이더처럼 큰 메시지를 WebSocket 연속 프레임
            # (opcode 0)으로 쪼개 보낸다. 조각을 모아 완결된 뒤에 파싱해야 한다.
            # 조각마다 파싱하려 들면 전부 실패해 데이터가 통째로 사라진다.
            frag_op = None
            frag_buf = bytearray()

            while not self._stop.is_set():
                opcode, payload, fin = _recv_frame(conn)
                if opcode is None or opcode == OP_CLOSE:
                    break
                if opcode == OP_PING:
                    _send_frame(conn, payload, OP_PONG)
                    continue
                if opcode == OP_PONG:
                    continue

                if opcode in (OP_TEXT, OP_BINARY):
                    if fin:
                        data = payload            # 조각나지 않은 온전한 메시지
                    else:
                        frag_op = opcode          # 첫 조각
                        frag_buf = bytearray(payload)
                        continue
                elif opcode == OP_CONT:
                    if frag_op is None:
                        continue                  # 시작 없는 연속 조각은 버린다
                    frag_buf += payload
                    if not fin:
                        continue
                    data = bytes(frag_buf)
                    frag_op = None
                    frag_buf = bytearray()
                else:
                    continue

                try:
                    obj = json.loads(data.decode('utf-8', 'replace'))
                except ValueError:
                    continue
                if obj.get('op') != 'publish':
                    continue
                topic = obj.get('topic')
                entry = self._subs.get(topic)
                if not entry:
                    continue
                try:
                    entry[1](obj.get('msg') or {})
                except Exception as exc:  # noqa: BLE001 — 콜백이 서버를 죽이지 않게
                    self._say(f'{topic} 콜백 오류: {exc}', warn=True)
        except Exception as exc:  # noqa: BLE001
            self._say(f'rosbridge 연결 오류: {exc}', warn=True)
        finally:
            with self._links_lock:
                self._links = max(0, self._links - 1)
                left = self._links
            try:
                conn.close()
            except Exception:  # noqa: BLE001
                pass
            if left:
                self._say(f'rosbridge 연결 하나 끊김 — {left}개 남았다', warn=True)
            else:
                self._say('rosbridge 연결이 모두 끊겼다 — MORAI 는 스스로 재접속하지 않는다. '
                          'Disconnect → Connect 를 다시 누를 것', warn=True)
