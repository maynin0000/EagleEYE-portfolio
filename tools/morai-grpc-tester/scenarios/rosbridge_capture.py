#!/usr/bin/env python3
"""MORAI 의 ROS(rosbridge) 출력을 받아 그대로 떨어뜨리는 수집기.

**왜 서버를 우리가 띄우는가.** MORAI 의 센서 Network Setting 을 `ROS` 로 두면
시뮬레이터가 **바깥으로** `ws://<RosBridgeIP>:<RosBridgePort>` 에 접속해서
rosbridge 프로토콜로 발행한다. 즉 MORAI 가 클라이언트고 우리가 서버다.
rosbridge 는 웹소켓 위의 JSON 이라, RFC6455 핸드셰이크와 프레임 파싱만 있으면
ROS 설치도 sudo 도 메시지 패키지도 없이 받을 수 있다.

  MORAI -> {"op":"advertise","topic":"/radar","type":"morai_msgs/RadarDetections"}
  MORAI -> {"op":"publish","topic":"/radar","msg":{...}}   (반복)

실측으로 확인된 것 (2026-09-09, Simulator_v.R1.260701.H3)
  · RADAR 를 ROS 모드로 두면 `/radar` 를 `morai_msgs/RadarDetections` 로 발행한다.
    **15.95 / 16.70 Hz** (설정은 20 Hz). 101.3 초 1,616 프레임과 68.3 초
    1,142 프레임 두 번 모두 `seq` 결손 0 이었다.
  · `detections` 는 **길이 180 고정** 배열이고, 유효한 것만 앞에서부터 채워진다.
  · detection 필드 — `detection_id` · `position{x,y,z}` · `azimuth` ·
    `rangerate` · `amplitude`. `position.x` 는 **센서 기준** 거리다
    (레이더 장착 위치가 차량 기준 x=3.6 m 이므로 차량 기준으로 쓸 땐 더해야 한다).
    `rangerate` 는 실측에서 항상 0 이었다 — 상대속도는 이 필드로 못 받는다.
  · **`amplitude > 0` 으로 유효성을 걸러야 한다.** 실측 1,142 프레임(원소
    205,560 개)에서 세 값만 나왔다 — `+0.0` 202,741 개(빈 슬롯) · `-40.0`
    1,527 개(**무효 표식**) · `+10.0` 1,292 개(실제 탐지). `-40.0` 은 파이썬에서
    참이므로 `if d["amplitude"]:` 로 거르면 무효까지 유효로 세게 된다. 실제로
    그렇게 오판해서 "전 프레임에 탐지가 있다" 고 잘못 읽었다.
  · 유효 detection 은 `x` 4.96~12.84 m · `y` -0.92~6.23 m · `azimuth` -8~41 도
    였고, 프레임당 1~6 개(중앙값 2)였다. `gt.csv` 와 시각 정렬해 최근접 detection
    을 대조한 결과 종방향 오차 중앙 **-1.16 m**(레이더는 선행차 뒷면을 맞히고
    `rel_x` 는 차량 원점 간 거리이므로 음수가 맞다) · 횡방향 중앙 **+0.12 m** 였다.
  · **접속을 되살리는 것은 GUI 의 Disconnect → Connect 뿐이다.** 시뮬레이터
    로그로 확인한 실측 —
      · 아직 한 번도 붙지 못한 동안은 약 90 초 간격으로 재시도한다
        (13:29:11 · 13:31:01 · 13:32:19 · 13:33:48).
      · 13:37 경 접속에 성공한 뒤 13:40 에 그 소켓이 죽자, **13:50 까지 10 분간
        재접속 시도가 0 회** 였다. 죽은 소켓에 `SendAsync` 만 계속 던진다
        (`This operation isn't available in: closed` 가 분당 약 1,930 줄).
      · 그 10 분 중 2.5 분은 이 수집기를 띄워 둔 상태였고 수신은 0 건이었다.
    즉 **자동 재접속에 의존하면 안 된다.** 수집기를 먼저 띄우고 Connect 를 누르는
    순서가 유일하게 믿을 수 있는 방법이다.
  · 리스너를 20 초 늦게 띄웠다가 "MORAI 가 접속조차 안 한다" 고 잘못 판정한 적이
    있다. 시도 시각은 시뮬레이터 로그의 `WebSocket.connect` 로 확인할 수 있다.
  · **차량 단위 브리지와 센서 단위 브리지는 별개다.** 같은 9090 에 붙지만 서로
    다른 접속이고 동작도 다르다.
      · 차량 단위 — `/ego_1/tf`(`tf2_msgs/TFMessage`) · `/ego_1/SyncModeInfo` ·
        `/ego_1/IntscnTL_topic` · `/ego_1/ReplayInfo_topic`. **스스로 재접속한다**
        (한 시나리오에서 접속 10 건).
      · 센서 단위 — `/radar`. **스스로 재접속하지 않는다.**
    실측에서 레이더가 `commType 3`(ROS) 인 채로 시나리오를 돌렸는데 `/ego_1/*` 만
    올라오고 `/radar` 는 광고되지 않았다. `Simulation/Start` 가 차량과 센서를
    다시 만들기 때문에, **센서를 붙인 뒤에** Connect 를 눌러야 한다. 그 전에
    누른 것은 무효다.

기록 형식은 UDP 캡처와 같은 시계를 쓴다 — `t_ns` 는 host epoch 나노초이므로
`gt.csv` 의 `t_sim_us * 1000` 으로 직접 정렬할 수 있다.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import socket
import struct
import sys
import threading
import time
from collections import Counter
from pathlib import Path

GUID = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _handshake(c: socket.socket):
    """RFC6455 업그레이드. 웹소켓이 아니면 ('NOT_WS', 요청줄) 을 준다."""
    buf = b""
    c.settimeout(5.0)
    while b"\r\n\r\n" not in buf:
        d = c.recv(4096)
        if not d:
            return None
        buf += d
        if len(buf) > 65536:
            return None
    head = buf.split(b"\r\n\r\n", 1)[0].decode("latin1")
    key = None
    for line in head.split("\r\n")[1:]:
        k, _, v = line.partition(":")
        if k.strip().lower() == "sec-websocket-key":
            key = v.strip().encode()
    if key is None:
        return ("NOT_WS", head.split("\r\n")[0][:200])
    acc = base64.b64encode(hashlib.sha1(key + GUID).digest()).decode()
    c.sendall(b"HTTP/1.1 101 Switching Protocols\r\n"
              b"Upgrade: websocket\r\nConnection: Upgrade\r\n"
              b"Sec-WebSocket-Accept: " + acc.encode() + b"\r\n\r\n")
    return ("WS", head.split("\r\n")[0][:200])


def _frames(c: socket.socket, stop: threading.Event):
    """텍스트 메시지를 하나씩 내놓는다. 조각난 프레임은 합치고 ping 에는 pong 한다."""
    buf = b""
    acc = bytearray()

    def need(n: int) -> bytes:
        nonlocal buf
        while len(buf) < n:
            if stop.is_set():
                raise ConnectionError("stop")
            # 조용한 구간의 타임아웃은 **여기서** 흘려보낸다. 밖에서 잡고
            # 제너레이터를 다시 만들면 `buf` 에 남은 프레임 조각이 사라져
            # 그 뒤 파싱이 전부 어긋난다. 실측으로 밟은 함정이다.
            try:
                d = c.recv(65536)
            except socket.timeout:
                continue
            if not d:
                raise ConnectionError("eof")
            buf += d
        out, buf = buf[:n], buf[n:]
        return out

    while not stop.is_set():
        b0, b1 = need(2)
        fin, op = b0 & 0x80, b0 & 0x0F
        masked, ln = b1 & 0x80, b1 & 0x7F
        if ln == 126:
            ln = struct.unpack("!H", need(2))[0]
        elif ln == 127:
            ln = struct.unpack("!Q", need(8))[0]
        mask = need(4) if masked else b""
        data = bytearray(need(ln)) if ln else bytearray()
        if masked:
            for i in range(len(data)):
                data[i] ^= mask[i & 3]
        if op == 0x8:                                  # close
            return
        if op == 0x9:                                  # ping -> pong
            c.sendall(b"\x8a" + bytes([len(data)]) + bytes(data))
            continue
        if op == 0xA:                                  # pong
            continue
        acc += data
        if fin:
            yield bytes(acc)
            acc = bytearray()


def _safe(topic: str) -> str:
    """'/radar/scan' -> 'radar-scan'. 파일명으로 쓸 수 있게."""
    keep = "-_"
    s = "".join(ch if (ch.isalnum() or ch in keep) else "-"
                for ch in topic.strip("/"))
    return s.strip("-") or "topic"


class RosBridgeCapture:
    """rosbridge 서버를 띄워 `publish` 를 토픽별 jsonl 로 떨어뜨린다.

    `UdpCapture` 와 같은 모양으로 쓴다 — 생성하면 바로 백그라운드에서 돌고,
    `counts` 로 진행을 보고, `close()` 로 끝낸다. 실패해도 예외를 올리지 않고
    `errors` 에 쌓는다. **센서 수집이 시나리오를 멈추게 하지 않는다**는
    `UdpCapture` 의 원칙을 그대로 따른다.
    """

    def __init__(self, out: Path, port: int = 9090, bind: str = "0.0.0.0",
                 topics: list | None = None):
        self.out = Path(out)
        self.port = int(port)
        self.bind = bind
        self.want = set(topics or [])          # 비어 있으면 전부 받는다
        self.counts: Counter = Counter()
        self.skipped: Counter = Counter()      # --topic 필터로 버린 것
        self.advertised: dict = {}             # 토픽 -> 메시지 타입
        self.errors: list = []
        self.n_conn = 0
        self.first_ns: dict = {}
        self.last_ns: dict = {}
        self.stop = threading.Event()
        self._lock = threading.Lock()
        self._files: dict = {}
        self.srv = None
        self.threads: list = []

        self.out.mkdir(parents=True, exist_ok=True)
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((self.bind, self.port))
            srv.listen(4)
            srv.settimeout(0.4)
        except OSError as exc:
            self.errors.append(
                f"rosbridge 서버 {self.bind}:{self.port} 바인드 실패: {exc} — "
                f"다른 프로세스가 쓰고 있거나 포트가 막혀 있다")
            return
        self.srv = srv
        t = threading.Thread(target=self._accept, daemon=True)
        t.start()
        self.threads.append(t)

    # ────────────────────────────────────────────────────── 내부
    def _sink(self, topic: str):
        fh = self._files.get(topic)
        if fh is None:
            fh = (self.out / f"{_safe(topic)}.jsonl").open(
                "w", encoding="utf-8", newline="\n")
            self._files[topic] = fh
        return fh

    def _accept(self) -> None:
        while not self.stop.is_set():
            try:
                c, a = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.n_conn += 1
            t = threading.Thread(target=self._serve, args=(c, a), daemon=True)
            t.start()
            self.threads.append(t)

    def _serve(self, c: socket.socket, a) -> None:
        try:
            hs = _handshake(c)
            if hs is None:
                self.errors.append(f"{a[0]}:{a[1]} 핸드셰이크 전에 끊겼다")
                return
            kind, detail = hs
            if kind == "NOT_WS":
                self.errors.append(f"{a[0]}:{a[1]} 웹소켓이 아니다: {detail}")
                return
            c.settimeout(1.0)                  # 타임아웃은 _frames 안에서 흘린다
            for raw in _frames(c, self.stop):
                self._on_message(raw)
        except (ConnectionError, OSError):
            pass
        finally:
            try:
                c.close()
            except OSError:
                pass

    def _on_message(self, raw: bytes) -> None:
        try:
            m = json.loads(raw)
        except Exception:
            self.counts["<비 JSON>"] += 1
            return
        op = m.get("op")
        topic = m.get("topic")
        if op == "advertise" and topic:
            self.advertised[topic] = m.get("type") or ""
            return
        if op != "publish" or not topic:
            return
        if self.want and topic not in self.want:
            # 버린 것도 세어 둔다. 실측 — `--rosbridge-topic /radar` 로 걸러 놓고
            # 정작 온 것은 차량 단위의 `/ego_1/*` 였는데, 버린 개수를 안 세니
            # 요약이 "수신 0건" 으로만 보여 원인을 가리켰다.
            self.skipped[topic] += 1
            return
        ns = time.time_ns()
        rec = {"t_ns": ns, "topic": topic, "msg": m.get("msg")}
        with self._lock:
            if self.stop.is_set():
                return
            try:
                self._sink(topic).write(json.dumps(rec, ensure_ascii=False) + "\n")
            except (OSError, ValueError) as exc:
                self.errors.append(f"{topic} 기록 실패: {exc}")
                return
            self.counts[topic] += 1
            self.first_ns.setdefault(topic, ns)
            self.last_ns[topic] = ns

    # ────────────────────────────────────────────────────── 공개
    def rate(self, topic: str) -> float:
        """host 시각 기준 실측 Hz. 프레임이 2개 미만이면 0."""
        n = self.counts.get(topic, 0)
        t0, t1 = self.first_ns.get(topic), self.last_ns.get(topic)
        if n < 2 or not t0 or not t1 or t1 <= t0:
            return 0.0
        return (n - 1) / ((t1 - t0) / 1e9)

    def summary(self) -> dict:
        return {
            "port": self.port,
            "bind": self.bind,
            "connections": self.n_conn,
            "advertised": dict(self.advertised),
            "counts": dict(self.counts),
            "rate_hz": {t: round(self.rate(t), 2) for t in self.counts},
            # 필터로 버린 토픽. 수신 0건일 때 여기가 비어 있지 않으면 필터가
            # 원인이고, 여기까지 비어 있으면 그 토픽이 아예 오지 않은 것이다.
            "skipped": dict(self.skipped),
            "errors": list(self.errors),
        }

    def close(self) -> None:
        self.stop.set()
        if self.srv is not None:
            try:
                self.srv.close()
            except OSError:
                pass
        for t in self.threads:
            t.join(timeout=1.5)
        with self._lock:
            for fh in self._files.values():
                try:
                    fh.close()
                except OSError:
                    pass
            self._files.clear()


# ────────────────────────────────────────────────────────── 단독 실행
def main() -> int:
    p = argparse.ArgumentParser(
        description="MORAI ROS(rosbridge) 출력 수집기. 센서 Network Setting 을 "
                    "ROS 로 두고 ROS Bridge Port 를 --port 와 맞출 것.")
    p.add_argument("--out", type=Path, required=True, help="jsonl 을 떨어뜨릴 디렉터리")
    p.add_argument("--port", type=int, default=9090,
                   help="수신 포트 (MORAI 의 ROS Bridge Port)")
    p.add_argument("--bind", default="0.0.0.0", help="바인드 주소")
    p.add_argument("--topic", action="append", default=[],
                   help="받을 토픽. 여러 번 줄 수 있고, 안 주면 전부 받는다")
    p.add_argument("--duration", type=float, default=0.0,
                   help="초. 0 이면 Ctrl+C 까지 계속 받는다")
    args = p.parse_args()

    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")

    cap = RosBridgeCapture(args.out, args.port, args.bind, args.topic)
    if cap.srv is None:
        for e in cap.errors:
            print(f"실패: {e}", file=sys.stderr)
        return 1

    print(f"rosbridge 수집 {args.bind}:{args.port} -> {args.out}")
    print("  이제 MORAI Sensor Properties 에서 Disconnect -> Connect 를 누를 것.")
    print("  MORAI 는 소켓이 한 번 죽으면 스스로 재접속하지 않는다(실측 10분간 0회).")
    end = (time.time() + args.duration) if args.duration > 0 else None
    last = -1
    try:
        while end is None or time.time() < end:
            time.sleep(1.0)
            n = sum(cap.counts.values())
            if n != last:
                last = n
                got = " · ".join(f"{t} {c}개 {cap.rate(t):.2f}Hz"
                                 for t, c in sorted(cap.counts.items()))
                print(f"  연결 {cap.n_conn}건 · {got or '수신 없음'}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cap.close()

    s = cap.summary()
    print(json.dumps(s, ensure_ascii=False, indent=1))
    if not s["counts"]:
        print("\n*** 수신 0건 ***", file=sys.stderr)
        if s["skipped"]:
            print("  --topic 필터가 원인이다. 실제로 온 것은 아래다 — 필터를 "
                  "맞추거나 --topic 을 빼고 다시 받을 것:", file=sys.stderr)
            for t, n in sorted(s["skipped"].items(), key=lambda kv: -kv[1]):
                print(f"    {t}  {n}건", file=sys.stderr)
        elif s["advertised"]:
            print(f"  접속은 {s['connections']}건 있었지만 원하는 토픽이 오지 "
                  f"않았다. 광고된 토픽은 아래뿐이다:", file=sys.stderr)
            for t, ty in sorted(s["advertised"].items()):
                print(f"    {t}  ({ty})", file=sys.stderr)
            print("  `/ego_1/...` 만 보이면 그것은 **차량 단위** ROS 브리지다. "
                  "센서 단위 브리지는 따로이고, 스스로 재접속하지 않는다 — "
                  "Sensor Properties 에서 Disconnect -> Connect 를 누를 것.",
                  file=sys.stderr)
        else:
            print("  확인할 것 — 센서 Network Setting 이 ROS 인가 / ROS Bridge "
                  f"Port 가 {args.port} 인가 / Connect 상태인가", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
