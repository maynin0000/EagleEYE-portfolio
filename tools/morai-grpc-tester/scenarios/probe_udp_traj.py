#!/usr/bin/env python3
"""UDP TrajectoryTrackingCmd 가 이 빌드에서 먹히는지 확인하는 진단 스크립트.

    python scenarios/probe_udp_traj.py --target 127.0.0.1:7789 --ego 0

이미 실행 중인 시뮬레이터에 붙어서, 차량 한 대에 UDP 로 궤적을 밀어 넣고
**실제로 그 궤적을 따라가는지**를 gRPC 상태 폴링으로 잰다. 시뮬을 시작하거나
차량을 만들지 않으며, 끝나면 원래 위치로 되돌린다.

답을 얻으려는 질문은 넷이다.

  1. 어느 포트로, 어느 좌표계로 보내야 먹히는가
     Network Settings 의 host/destination 중 어느 쪽이 SIM 의 수신 포트인지
     문서에 없다. 좌표계도 문서는 'ENU 전역좌표' 라고만 하고, 그게 gRPC
     ``ActorState.transform.location`` 과 같은 값인지는 말하지 않는다.
     그래서 (포트 후보 × 좌표계 변형) 을 전수로 밀어 본다.
  2. Automode 가 필요한가
     문서는 Automode(0x02) 를 '네트워크를 통한 Ego 제어' 라고만 하고, 지령이
     그 모드를 **요구하는지** 는 명시하지 않는다.
  3. 얼마나 잘 따라가는가 — 직선 / 곡선 / 정지구간
     문서상 구간 간격 0.1 m 미만은 정지 구간으로 처리된다. 그게 사실이면
     신호 준수의 정지 수단으로 쓸 수 있다.
  4. gRPC 와 병행할 수 있는가
     UDP 로 주행하는 중에도 상태 폴링과 이상주행 변조(SetVehiclePathOffset)가
     먹는지, 그리고 ControlVehicle 을 같이 밀면 실제로 충돌하는지.

이 빌드는 문서대로 동작하지 않은 전례가 많다(LONG_CMD_TYPE_SPEED 무시,
SetVelocity 무반응, velocity 단위가 km/h). 그래서 추정하지 않고 재고 넘어간다.
"""
from __future__ import annotations

import argparse
import math
import socket
import struct
import sys
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))
sys.path.insert(0, str(BASE / "scenarios"))

from follow_drunk import (ACTOR, SIMULATOR, Sim, SimError, clamp, info,  # noqa: E402
                          speed_kph, step, warn)

HEADER_NAME = b"TrajectoryTrackingCmd"          # 21 byte, 패딩 없이 딱 맞는다
MAX_POINTS = 30                                  # 문서: 최대 30점 / 531 byte
STOP_SPACING = 0.05                              # m — 문서상 0.1 m 미만은 정지구간


# ────────────────────────────────────────────────────────── 패킷
def pack_traj(points: list[tuple[float, float, float, float]],
              seq: int, sec: int, nsec: int) -> bytes:
    """TrajectoryTrackingCmd 패킷 한 장.

        0      start_indicator   '#'
        1-21   header_name       "TrajectoryTrackingCmd"
        22     doller_indicator  '$'
        23-26  data_length       int32 — 아래 payload 의 바이트 수
        27-38  aux_data          0x00 × 12
        ── 여기까지 39 byte 가 MORAI 공통 헤더다. 이후가 payload ──
        39-42  timestamp_sec     int32
        43-46  timestamp_nanosec int32
        47     sequence          0-255
        48     trajectory_count  0-30
        49-    trajectories      점당 16 byte (x, y, z, 도달시간)
        끝     tail              0x0D 0x0A

    문서의 '최대 531 byte / data 최대 490 byte' 와 맞춰 보면 data_length 는
    총 길이가 아니라 payload 길이 = 10 + 16 × 점수 다. 30점일 때 490 이다.
    """
    if len(points) > MAX_POINTS:
        raise ValueError(f"궤적은 최대 {MAX_POINTS}점이다 (받은 값 {len(points)})")
    body = struct.pack("<ii", sec, nsec) + bytes([seq & 0xFF, len(points)])
    for x, y, z, t in points:
        body += struct.pack("<ffff", x, y, z, t)
    return (b"#" + HEADER_NAME + b"$" + struct.pack("<i", len(body)) + b"\x00" * 12
            + body + b"\x0d\x0a")


def nobody_listening(host: str, port: int) -> bool:
    """그 포트에 듣는 쪽이 없다고 **단정할 수 있는가**.

    윈도우는 루프백에서 ICMP port unreachable 을 돌려주지 않는다(직접 확인:
    connect 한 소켓으로 닫힌 루프백 포트에 20장을 쏴도 오류가 없다). 그래서
    send 만으로는 알 수 없고, 대신 그 포트를 직접 바인드해 본다. 바인드가
    되면 듣는 쪽이 없는 것이다. 원격 시뮬레이터는 판단할 수 없어 False.
    """
    if host not in ("127.0.0.1", "localhost", "::1"):
        return False
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.bind((host, port))
        return True
    except OSError:
        return False
    finally:
        probe.close()


class Sender:
    """UDP 소켓 하나.

    주소를 ``connect`` 해 둔다. 윈도우는 연결되지 않은 UDP 소켓에는 ICMP
    port unreachable 을 전달하지 않으므로, sendto 만 쓰면 '듣는 쪽이 없다'
    를 영원히 알 수 없다. 보낼 곳이 하나뿐이니 connect 가 맞다.
    """

    def __init__(self, host: str, port: int):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.connect(self.addr)
        self.seq = 0
        self.sent = 0
        self.refused = 0

    def send(self, points, sec: int, nsec: int) -> None:
        pkt = pack_traj(points, self.seq, sec, nsec)
        self.seq = (self.seq + 1) & 0xFF
        try:
            self.sock.send(pkt)
            self.sent += 1
        except OSError:
            # WSAECONNRESET — 직전 패킷에 ICMP port unreachable 이 돌아왔다.
            self.refused += 1

    def close(self) -> None:
        self.sock.close()


# ────────────────────────────────────────────────────────── 좌표계 변형
FRAMES = {
    "asis":   ("gRPC location 그대로", lambda x, y, z: (x, y, z)),
    "flipy":  ("y 반전 — 좌수/우수계 차이", lambda x, y, z: (x, -y, z)),
    "swapxy": ("x/y 교환 — ENU 축 순서 차이", lambda x, y, z: (y, x, z)),
}


# ────────────────────────────────────────────────────────── 기준선
class RefLine:
    """시작 자세에서 뻗어 나가는 기준 경로. 호길이 s(m) 로 매개화한다.

    매 틱 차량을 이 선에 투영해 '앞으로 30점' 을 다시 뽑아 보낸다. 실제
    사용 형태(rolling horizon)와 같고, 선이 고정이라 추종 오차를 그대로
    잴 수 있다.
    """

    def __init__(self, home: dict, lateral: float = 0.0, ramp: float = 30.0,
                 wave_amp: float = 0.0, wave_len: float = 40.0):
        loc, rot = home["location"], home["rotation"]
        self.ox, self.oy, self.oz = loc["x"], loc["y"], loc["z"]
        self.yaw = math.radians(rot["z"])
        self.cs, self.sn = math.cos(self.yaw), math.sin(self.yaw)
        self.lateral, self.ramp = lateral, max(1e-6, ramp)
        self.wave_amp, self.wave_len = wave_amp, max(1e-6, wave_len)

    def offset(self, s: float) -> float:
        """s 지점의 횡편차(m). 좌측이 양수."""
        off = self.lateral * 0.5 * (1.0 - math.cos(math.pi * clamp(s / self.ramp, 0.0, 1.0)))
        if self.wave_amp:
            off += self.wave_amp * math.sin(2.0 * math.pi * s / self.wave_len)
        return off

    def at(self, s: float) -> tuple[float, float, float]:
        off = self.offset(s)
        return (self.ox + s * self.cs - off * self.sn,
                self.oy + s * self.sn + off * self.cs,
                self.oz)

    def project(self, loc: dict) -> tuple[float, float]:
        """차량 위치를 기준선에 투영 — (진행 호길이 s, 횡오차). 좌측이 양수."""
        dx, dy = loc["x"] - self.ox, loc["y"] - self.oy
        s = dx * self.cs + dy * self.sn
        lat = -dx * self.sn + dy * self.cs
        return s, lat - self.offset(s)

    def horizon(self, s0: float, count: int, spacing: float,
                speed: float) -> list[tuple[float, float, float, float]]:
        """s0 앞쪽으로 count 점. 도달시간은 구간길이/속도의 누적값이다."""
        v = max(0.5, speed / 3.6)
        pts, prev, t = [], self.at(s0), 0.0
        for i in range(1, count + 1):
            p = self.at(s0 + spacing * i)
            t += max(0.01, math.dist(p[:2], prev[:2]) / v)   # 문서: 구간 최소 0.01 s
            pts.append((p[0], p[1], p[2], t))
            prev = p
        return pts

    def stop_zone(self, s0: float, count: int) -> list[tuple[float, float, float, float]]:
        """0.1 m 미만 간격으로 뭉친 궤적 — 문서상 정지 구간."""
        pts, t = [], 0.0
        for i in range(1, count + 1):
            p = self.at(s0 + STOP_SPACING * i)
            t += 0.5
            pts.append((p[0], p[1], p[2], t))
        return pts


# ────────────────────────────────────────────────────────── 진단
class Probe:
    def __init__(self, sim: Sim, args):
        self.sim = sim
        self.args = args
        self.home: dict | None = None
        self.ports: list[int] = []
        self.rows: list[tuple[str, float, float, float, bool]] = []
        self.frame = "" if args.frame == "auto" else args.frame
        self.frame_ok = False              # 1단계가 조합을 **실측으로** 확정했는가
        self.port = args.udp_port or 0
        self.mode = args.control_mode
        self.ts0 = 0.0                     # 시뮬 타임스탬프(초) 기준값
        self.last: dict = {"v_at_brake": None, "v_end": 0.0}   # 마지막 run() 의 부가 측정

    @property
    def moved_any(self) -> bool:
        """지금까지 한 번이라도 궤적을 따라 움직였는가.

        움직인 적이 없으면 3·4단계의 판정은 전부 무의미하다 — 안 움직이는
        차는 정지구간에서도 '멈춰' 있고 제동에도 '반응' 한 것처럼 보인다.
        """
        return any(r[4] for r in self.rows)

    # ------------------------------------------------------------ 조회
    def actor(self) -> dict:
        return self.sim.actor(self.args.ego)

    def state(self) -> dict:
        st = self.sim.states().get(self.args.ego)
        if st is None:
            raise SimError(f"차량 '{self.args.ego}' 를 찾을 수 없다")
        return st

    def report_state(self, tag: str) -> None:
        s = self.state()
        vs = s.get("vehicle_state") or {}
        mode = self.sim.soft(ACTOR + "GetVehicleControlMode", self.actor()) or {}
        link = ((vs.get("current_link_info") or {}).get("id") or {}).get("value", "?")
        info(f"{tag} 제어모드 {mode.get('mode', '?')} · 기어 {vs.get('gear_mode', '?')} · "
             f"속도 {speed_kph(s):.1f} km/h · steer {vs.get('steer', 0):.3f} · "
             f"링크 {link} · 신호 {vs.get('tl_color', '-')}")

    def discover(self) -> None:
        """네트워크 설정을 덤프하고 UDP 포트 후보를 모은다.

        MORAI 문서(24.R2 UDP 통신 환경 구성)는 **Host IP = 시뮬레이터가 도는
        머신, Destination IP = 내 코드가 도는 머신** 이라고 한다. 그러면
        User→SIM 지령은 Host Port 로 가야 한다. 실제로 MORAI 의 UDP 예제
        config 도 수신용 Object Info 를 Destination 7505 로 두고 있어 규약이
        맞아떨어진다. 그래서 Host 를 먼저 시험하되, 이 빌드가 문서와 다를
        수 있으니 Destination 도 후보로 남긴다.
        """
        net = self.sim.soft(ACTOR + "GetVehicleNetworkSetting", self.actor())
        if net is None:
            warn("GetVehicleNetworkSetting 이 거부됐다. --udp-port 를 직접 줄 것")
            return
        comm = net.get("comm_type", "?")
        items = net.get("items") or []
        info(f"comm_type {comm} · 등록 프로토콜 {len(items)}개")
        if comm != "NETWORK_COMM_TYPE_UDP":
            warn(f"이 차량의 통신 방식이 UDP 가 아니다({comm}). 시뮬레이터 GUI 의 "
                 "Network Settings 에서 Ego Network 를 UDP 로 바꾸거나 --set-network 를 줄 것")
        host: list[int] = []
        dest: list[int] = []
        for it in items:
            fields = it.get("items") or []
            if fields:
                shown = " ".join(
                    f"{v.get('type', '?').replace('NETWORK_ITEM_TYPE_', '')}={v.get('value', '')}"
                    for v in fields[:6])
                info(f"    - {it.get('protocol', '?')}  {shown}")
            for v in fields:
                bucket = {"NETWORK_ITEM_TYPE_HOST_PORT": host,
                          "NETWORK_ITEM_TYPE_DESTINATION_PORT": dest}.get(v.get("type"))
                if bucket is None:
                    continue
                try:
                    port = int(v.get("value") or 0)
                except ValueError:
                    continue
                if 0 < port < 65536 and port not in bucket:
                    bucket.append(port)
        self.ports = host + [p for p in dest if p not in host]
        info(f"포트 후보: {', '.join(map(str, self.ports)) or '(없음 — --udp-port 로 직접 줄 것)'}"
             + (f"  (host {', '.join(map(str, host))} 를 먼저 시험한다)" if host else ""))

    def set_network(self) -> None:
        """차량을 UDP 로 돌린다. 기존 등록을 통째로 덮어쓴다."""
        step("차량 네트워크를 UDP 로 설정")
        warn("SetVehicleNetwork 는 기존 프로토콜 등록(ROS 등)을 전부 갈아치운다. "
             "ROS 브리지를 함께 쓰는 중이면 중단할 것")
        ip = [{"type": "NETWORK_ITEM_TYPE_HOST_IP", "value": self.args.udp_host},
              {"type": "NETWORK_ITEM_TYPE_HOST_PORT",
               "value": str(self.args.udp_port or 7601)},
              {"type": "NETWORK_ITEM_TYPE_DESTINATION_IP", "value": self.args.udp_host},
              {"type": "NETWORK_ITEM_TYPE_DESTINATION_PORT",
               "value": str(self.args.udp_recv_port)}]
        self.sim.soft(ACTOR + "SetVehicleNetwork", {
            "actor_info": self.actor(),
            "enabled": True,
            "comm_type": "NETWORK_COMM_TYPE_UDP",
            "frame_rate": int(self.args.rate),
            "protocol_settings": {
                "comm_type": "NETWORK_COMM_TYPE_UDP",
                "items": [{"protocol": "PUBSUB_TYPE_MoraiCmdController", "items": ip},
                          {"protocol": "PUBSUB_TYPE_MoraiInfoPublisher", "items": ip}],
            },
            "ip_settings": [{"connect_type": "NETWORK_CONNECT_TYPE_EGO", "items": ip}],
        })
        self.discover()

    def sim_clock(self) -> None:
        """UDP 타임스탬프의 기준값을 잡는다.

        문서는 '시뮬레이터 시작 기준' 이라고만 한다. Simulator/GetTimestamp 의
        단위도 나와 있지 않아서 값의 크기로 추정한다.
        """
        if self.args.ts_mode != "auto":
            info(f"타임스탬프: {self.args.ts_mode}")
            return
        res = self.sim.soft(SIMULATOR + "GetTimestamp")
        raw = float((res or {}).get("value") or 0.0)
        if raw <= 0:
            self.args.ts_mode = "elapsed"
            warn("GetTimestamp 를 못 읽었다. 경과시간(elapsed)으로 대체한다")
            return
        unit, div = (("ns", 1e9) if raw > 1e15 else ("us", 1e6) if raw > 1e12 else
                     ("ms", 1e3) if raw > 1e10 else ("s", 1.0))
        self.ts0 = raw / div - time.monotonic()
        info(f"시뮬 타임스탬프 {raw:.0f} → {unit} 로 보고 {raw / div:.1f} s 로 환산")

    def stamp(self) -> tuple[int, int]:
        t = {"zero": 0.0,
             "elapsed": time.monotonic() - START,
             "auto": self.ts0 + time.monotonic()}[self.args.ts_mode]
        return int(t), int((t % 1.0) * 1e9)

    # ------------------------------------------------------------ 시행
    def reset(self) -> None:
        if self.home is None or self.args.no_reset:
            return
        self.sim.soft(ACTOR + "SetVelocity", {"actor_info": self.actor(), "velocity": 0.0})
        self.sim.soft(ACTOR + "SetTransform",
                      {"actor_info": self.actor(), "transform": self.home})
        time.sleep(0.6)

    def prepare(self, mode: str) -> None:
        if mode != "none":
            self.sim.soft(ACTOR + "SetVehicleControlMode",
                          {"actor_info": self.actor(), "mode": mode})
        for rpc in ("SetPause", "SetPhysics"):
            self.sim.soft(ACTOR + rpc,
                          {"actor_info": self.actor(), "enable": rpc == "SetPhysics"})
        self.sim.soft(ACTOR + "SetVehicleGear",
                      {"actor_info": self.actor(), "gear": "GEAR_MODE_D"})

    def run(self, label: str, port: int, frame: str, mode: str, *,
            line: RefLine | None = None, seconds: float | None = None,
            stop_at: float = -1.0, brake_after: float = -1.0,
            hooks=None) -> tuple[float, float, float]:
        """궤적을 밀어 넣고 (최고속도, 전방 이동량, 최대 횡오차) 를 잰다.

        ``stop_at`` 이 0 이상이면 그 호길이를 넘는 순간부터 정지구간 궤적으로
        바꿔 보낸다. ``brake_after`` 가 0 이상이면 그 시각부터 매 틱 UDP 궤적과
        **함께** ControlVehicle(brake=1) 을 보낸다 — 두 지령을 동시에 밀어 넣는
        상황을 그대로 재현하려는 것이므로, 훅으로 잠깐 끼워 넣는 것과 다르다.
        ``hooks`` 는 (경과초, 함수) 목록으로, 주행 중 gRPC 를 끼워 넣어 볼 때 쓴다.

        브레이크 시점 전후의 속도는 ``self.last`` 에 남긴다.
        """
        self.reset()
        self.prepare(mode)
        home = self.home or self.state()["transform"]
        line = line or RefLine(home)
        conv = FRAMES[frame][1]
        sender = Sender(self.args.udp_host, port)
        seconds = self.args.seconds if seconds is None else seconds
        period = 1.0 / self.args.rate
        t_start = time.time()
        deadline = t_start + seconds
        pending = list(hooks or [])
        best_v = ahead = worst_lat = v_now = 0.0
        stopping = False
        self.last = {"v_at_brake": None, "v_end": 0.0}
        try:
            while time.time() < deadline:
                t0 = time.perf_counter()
                try:
                    st = self.state()
                except SimError:
                    st = None
                if st is not None:
                    s, lat = line.project(st["transform"]["location"])
                    v_now = speed_kph(st)
                    best_v = max(best_v, v_now)
                    ahead = max(ahead, s)
                    if s > 1.0:            # 출발 전 정지 상태는 추종 오차로 세지 않는다
                        worst_lat = max(worst_lat, abs(lat))
                    if 0.0 <= stop_at <= s:
                        stopping = True
                    pts = (line.stop_zone(s, 5) if stopping else
                           line.horizon(s, self.args.points, self.args.spacing,
                                        self.args.speed))
                else:
                    pts = line.horizon(ahead, self.args.points, self.args.spacing,
                                       self.args.speed)
                sec, nsec = self.stamp()
                sender.send([(*conv(x, y, z), t) for x, y, z, t in pts], sec, nsec)

                elapsed = time.time() - t_start
                if 0.0 <= brake_after <= elapsed:
                    if self.last["v_at_brake"] is None:
                        self.last["v_at_brake"] = v_now
                    self.sim.soft(ACTOR + "ControlVehicle", {
                        "actor_info": self.actor(),
                        "long_cmd_type": "LONG_CMD_TYPE_THROTTLE",
                        "throttle": 0.0, "brake": 1.0, "steer": 0.0}, timeout=period * 2)
                while pending and elapsed >= pending[0][0]:
                    pending.pop(0)[1](st)
                time.sleep(max(0.0, period - (time.perf_counter() - t0)))
        finally:
            sender.close()

        self.last["v_end"] = v_now
        moved = ahead > self.args.threshold
        if sender.refused:
            info(f"    (ICMP port unreachable {sender.refused}회 — "
                 f"{port} 포트에 듣는 쪽이 없다)")
        self.rows.append((label, best_v, ahead, worst_lat, moved))
        print(f"    {'주행' if moved else '정지'}  {best_v:6.1f} km/h  "
              f"전진 {ahead:6.1f} m  횡오차 {worst_lat:5.2f} m   {label}", flush=True)
        return best_v, ahead, worst_lat

    # ------------------------------------------------------------ 단계
    def stage_frame(self) -> bool:
        step("1단계 — 포트와 좌표계 찾기 (제어 모드는 건드리지 않음)")
        ports = [self.args.udp_port] if self.args.udp_port else self.ports
        if not ports:
            warn("시험할 포트가 없다. --udp-port 로 직접 줄 것")
            return False
        frames = list(FRAMES) if self.args.frame == "auto" else [self.args.frame]
        live = [p for p in ports if not nobody_listening(self.args.udp_host, p)]
        for dead in [p for p in ports if p not in live]:
            info(f"port {dead} — 듣는 쪽이 없다(직접 바인드해 확인). 건너뛴다")
        if not live:
            warn("후보 포트 전부에 듣는 쪽이 없다. GUI Network Settings 의 포트를 확인할 것")
            return False
        for port in live:
            for fr in frames:
                _, ahead, lat = self.run(f"port={port} frame={fr} — {FRAMES[fr][0]}",
                                         port, fr, self.mode)
                if ahead > self.args.threshold and lat < self.args.lat_tol:
                    self.port, self.frame, self.frame_ok = port, fr, True
                    info(f"→ port {port} · frame {fr} 로 확정. 이후 단계는 이 조합을 쓴다")
                    return True
        warn("어떤 (포트 × 좌표계) 조합에서도 궤적을 따라가지 않았다")
        return False

    def stage_mode(self) -> bool:
        step("2단계 — Automode 가 필요한지 (좌표계는 1단계 결과)")
        if not (self.port and self.frame):
            self.port = self.port or (self.args.udp_port or (self.ports or [0])[0])
            self.frame = self.frame or "asis"
            info(f"1단계에서 확정된 조합이 없어 port {self.port} · frame {self.frame} "
                 "로 진행한다")
        if not self.port:
            warn("포트가 없다. 이 단계는 건너뛴다")
            return False
        if nobody_listening(self.args.udp_host, self.port):
            warn(f"port {self.port} 에 듣는 쪽이 없다. 모드를 바꿔도 의미가 없어 건너뛴다")
            return False
        hit = False
        for mode in ("none", "VEHICLE_CONTROL_AUTO_MODE",
                     "VEHICLE_CONTROL_AUTO_MODE_LATERAL",
                     "VEHICLE_CONTROL_AUTO_MODE_LONGITUDINAL",
                     "VEHICLE_CONTROL_CRUISE_MODE"):
            _, ahead, _ = self.run(f"mode={mode.replace('VEHICLE_CONTROL_', '')}",
                                   self.port, self.frame, mode)
            if ahead > self.args.threshold:
                hit = True
                if self.mode == "none" and mode != "none":
                    self.mode = mode      # 모드 없이 안 먹었으면 먹힌 모드를 이후 단계에 물려준다
        return hit

    def stage_track(self) -> bool:
        step("3단계 — 추종 품질: 직선 / 곡선 / 정지구간")
        if not self.port:
            warn("포트가 확정되지 않았다. 이 단계는 건너뛴다")
            return False
        if not self.moved_any:
            warn("아직 한 번도 궤적을 따라가지 않았다. 추종 품질을 잴 수 없어 건너뛴다")
            return False
        home = self.home or self.state()["transform"]
        frame = self.frame or "asis"
        for label, line in (
            ("직선", RefLine(home)),
            (f"차로변경형 — 횡 {self.args.lateral:+.1f} m / {self.args.ramp:.0f} m",
             RefLine(home, lateral=self.args.lateral, ramp=self.args.ramp)),
            (f"사행형 — 진폭 {self.args.wave:.1f} m / 주기 {self.args.wave_len:.0f} m",
             RefLine(home, wave_amp=self.args.wave, wave_len=self.args.wave_len)),
        ):
            self.run(label, self.port, frame, self.mode, line=line)

        stop_at = self.args.stop_at
        _, ahead, _ = self.run(f"정지구간 — {STOP_SPACING} m 간격, {stop_at:.0f} m 지점부터",
                               self.port, frame, self.mode, line=RefLine(home),
                               stop_at=stop_at, seconds=self.args.seconds + 4.0)
        if ahead <= self.args.threshold:
            warn(f"정지구간 시행에서 차가 출발하지 않았다(전진 {ahead:.1f} m). 판정 불가")
        else:
            halted = ahead < stop_at + self.args.stop_tol
            info(f"→ 정지구간: {'멈췄다' if halted else '지나쳤다'} "
                 f"(지시 {stop_at:.0f} m, 실제 {ahead:.1f} m). "
                 + ("신호 정지에 쓸 수 있다" if halted else "별도 제동 수단이 필요하다"))
        return True

    def stage_grpc(self) -> bool:
        """UDP 로 굴러가는 중에 gRPC 가 살아 있는지, 그리고 실제로 충돌하는지."""
        step("4단계 — gRPC 병행 가능한지")
        if not self.port:
            warn("포트가 확정되지 않았다. 이 단계는 건너뛴다")
            return False
        if not self.moved_any:
            warn("아직 한 번도 궤적을 따라가지 않았다. 병행 여부를 잴 수 없어 건너뛴다")
            return False
        home = self.home or self.state()["transform"]
        frame = self.frame or "asis"
        secs = max(self.args.seconds, 5.0)      # 훅이 다 발화할 만큼은 돌려야 한다
        polls = {"n": 0, "fail": 0}

        def poll(_st) -> None:
            t0 = time.perf_counter()
            res = self.sim.soft(ACTOR + "GetVehicleNetworkSetting", self.actor())
            polls["n"] += 1
            polls["fail"] += res is None
            info(f"    gRPC 호출 {(time.perf_counter() - t0) * 1000:.0f} ms "
                 f"{'실패' if res is None else '정상'}")

        info("(a) 주행 중 gRPC 조회")
        self.run("주행 중 gRPC 조회", self.port, frame, self.mode,
                 line=RefLine(home), seconds=secs,
                 hooks=[(secs * f, poll) for f in (0.3, 0.5, 0.7)])
        info(f"→ gRPC {polls['n']}회 중 실패 {polls['fail']}회. "
             + ("전송 계층은 서로 간섭하지 않는다" if not polls["fail"]
                else "간섭이 의심된다"))

        info(f"(b) 주행 중 SetVehiclePathOffset {self.args.offset:+.1f} m")
        marks: list[float] = []

        def push_offset(_st) -> None:
            self.sim.soft(ACTOR + "SetVehiclePathOffset", {
                "actor_info": self.actor(), "value": self.args.offset,
                "lat_bias_mode": "PATH_OFFSET_TYPE_FIX"})

        def note_lat(st) -> None:
            if st is not None:
                marks.append(RefLine(home).project(st["transform"]["location"])[1])

        _, ahead, lat = self.run("PathOffset 주입", self.port, frame, self.mode,
                             line=RefLine(home), seconds=secs,
                             hooks=[(secs * 0.2, push_offset), (secs * 0.6, note_lat),
                                    (secs * 0.9, note_lat)])
        self.sim.soft(ACTOR + "SetVehiclePathOffset", {
            "actor_info": self.actor(), "value": 0.0,
            "lat_bias_mode": "PATH_OFFSET_TYPE_FIX"})
        verdict = ("판정 불가 — 이 시행에서 차가 출발하지 않았다"
                   if ahead <= self.args.threshold else
                   "변조가 UDP 주행에도 먹는다"
                   if abs(lat) > max(0.3, abs(self.args.offset) * 0.5) else
                   "변조가 UDP 주행에는 안 먹는다")
        info(f"→ 횡오차 최대 {lat:.2f} m, 주입 후 관측 "
             f"{', '.join(f'{m:+.2f}' for m in marks) or '-'}. {verdict}")

        info("(c) 주행 중 ControlVehicle 을 같이 밀면")
        self.run("ControlVehicle(brake=1) 동시 송신", self.port, frame, self.mode,
                 line=RefLine(home), seconds=secs, brake_after=secs * 0.5)
        before, after = self.last["v_at_brake"], self.last["v_end"]
        if before is None:
            warn("제동 구간에 들어가지 못했다. --seconds 를 늘려 볼 것")
        elif before < 1.0:
            warn(f"제동 시작 시점에 이미 정지 상태였다({before:.1f} km/h). 판정 불가")
        else:
            info(f"→ 제동 시작 {before:.1f} km/h → 종료 시 {after:.1f} km/h. "
                 + ("ControlVehicle 이 궤적 추종을 가로챈다 — 같은 차량에 둘을 동시에 "
                    "보내지 말 것" if after < max(1.0, before * 0.6) else
                    "ControlVehicle 이 무시된다 — UDP 주행 중에는 안전하다"))
        return True


# ────────────────────────────────────────────────────────── 실행
START = time.monotonic()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="UDP TrajectoryTrackingCmd 진단 (실행 중인 시뮬레이터에 붙는다)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--target", default="127.0.0.1:7789", help="gRPC 주소")
    p.add_argument("--ego", default="0", help="시험할 차량 ID")
    p.add_argument("--client-key", default="eagleeye", help="actor_info.client_key")

    p.add_argument("--udp-host", default="127.0.0.1", help="궤적을 보낼 대상 IP")
    p.add_argument("--udp-port", type=int, default=0,
                   help="궤적을 보낼 포트. 0 이면 네트워크 설정의 후보를 전수 시험")
    p.add_argument("--udp-recv-port", type=int, default=7505,
                   help="--set-network 로 등록할 SIM→User 포트")
    p.add_argument("--set-network", action="store_true",
                   help="차량 네트워크를 UDP 로 설정한다 (기존 등록을 덮어쓴다)")
    p.add_argument("--frame", default="auto", choices=["auto", *FRAMES],
                   help="궤적 좌표계. auto 면 1단계에서 찾는다")
    p.add_argument("--ts-mode", default="auto", choices=["auto", "elapsed", "zero"],
                   help="패킷 타임스탬프를 무엇으로 채울지")

    p.add_argument("--control-mode", default="none",
                   help="1·3·4단계에서 걸어 둘 제어 모드 (none 이면 건드리지 않음)")
    p.add_argument("--speed", type=float, default=30.0,
                   help="궤적 도달시간을 정하는 목표 속도(km/h)")
    p.add_argument("--points", type=int, default=MAX_POINTS,
                   help=f"한 패킷에 담을 궤적 점 수 (최대 {MAX_POINTS})")
    p.add_argument("--spacing", type=float, default=5.0,
                   help="궤적 점 간격(m). 차량 길이보다 짧으면 안 된다")
    p.add_argument("--seconds", type=float, default=6.0, help="한 조합을 밀어 넣는 시간(초)")
    p.add_argument("--rate", type=float, default=20.0, help="궤적 송신 주기(Hz)")

    p.add_argument("--lateral", type=float, default=3.0, help="차로변경형 시험의 횡이동(m)")
    p.add_argument("--ramp", type=float, default=30.0, help="그 횡이동을 걸쳐 낼 거리(m)")
    p.add_argument("--wave", type=float, default=1.0, help="사행형 시험의 진폭(m)")
    p.add_argument("--wave-len", type=float, default=40.0, help="사행형 시험의 주기(m)")
    p.add_argument("--offset", type=float, default=1.0,
                   help="4단계에서 주입할 SetVehiclePathOffset 값(m)")
    p.add_argument("--stop-at", type=float, default=25.0,
                   help="정지구간 시험에서 멈추라고 지시할 지점(m)")
    p.add_argument("--stop-tol", type=float, default=8.0,
                   help="그 지점을 이만큼 안에서 멈추면 '멈췄다' 로 본다(m)")

    p.add_argument("--threshold", type=float, default=3.0, help="주행했다고 볼 전진 거리(m)")
    p.add_argument("--lat-tol", type=float, default=1.5, help="추종했다고 볼 횡오차 한계(m)")
    p.add_argument("--stage", default="all",
                   choices=["all", "info", "frame", "mode", "track", "grpc"],
                   help="특정 단계만 실행. info 는 연결·상태·네트워크 설정만 찍고 끝낸다")
    p.add_argument("--no-reset", action="store_true", help="시행마다 위치를 되돌리지 않는다")
    p.add_argument("--timeout", type=float, default=15.0, help="gRPC 타임아웃(초)")
    return p


def main() -> int:
    args = build_parser().parse_args()
    if args.points > MAX_POINTS:
        print(f"--points 는 최대 {MAX_POINTS} 다", file=sys.stderr)
        return 2
    if args.spacing < 0.1:
        print("--spacing 이 0.1 m 미만이면 정지 구간으로 처리된다", file=sys.stderr)
        return 2
    if args.spacing < 4.5:
        warn(f"--spacing {args.spacing} m 는 차량 길이보다 짧다. 문서상 권장되지 않는다")

    sim = Sim(args.target, args.client_key, args.timeout)
    probe = Probe(sim, args)
    try:
        step("연결 · 현재 상태 · 네트워크 설정")
        if not sim.conn.ping(args.target, timeout=10.0):
            raise SimError(f"{args.target} 에 붙을 수 없다")
        info(f"시뮬레이터 {sim.call(SIMULATOR + 'GetSimulatorVersion').get('value')}")
        probe.home = probe.state()["transform"]
        loc = probe.home["location"]
        info(f"차량 '{args.ego}' 위치 ({loc['x']:.1f}, {loc['y']:.1f}, {loc['z']:.1f}) "
             f"heading {probe.home['rotation']['z']:.1f}°")
        probe.report_state("시작 —")
        if args.set_network:
            probe.set_network()
        else:
            probe.discover()
        probe.sim_clock()
        info(f"패킷 {len(pack_traj([(0.0, 0.0, 0.0, 0.0)] * args.points, 0, 0, 0))} byte "
             f"({args.points}점) · 송신 {args.rate:.0f} Hz → "
             f"{args.udp_host}:{args.udp_port or '(후보 전수)'}")

        if args.stage == "info":
            info("네트워크 설정만 확인했다. comm_type 이 UDP 이고 포트 후보가 "
                 "GUI 화면과 같으면 --stage frame 으로 넘어갈 것")
            return 0

        if args.stage in ("all", "frame"):
            probe.stage_frame()
        if args.stage == "mode":
            probe.stage_mode()
        elif args.stage == "all":
            if probe.frame_ok:
                info("1단계가 모드를 건드리지 않고 통과했다 — 2단계는 건너뛴다 "
                     "(--stage mode 로 따로 볼 수 있다)")
            else:
                probe.stage_mode()
        if args.stage in ("all", "track"):
            probe.stage_track()
        if args.stage in ("all", "grpc"):
            probe.stage_grpc()

        step("결과")
        wins = [r for r in probe.rows if r[4]]
        if wins:
            info("궤적을 따라간 조합 (전진 거리 순):")
            for label, v, ahead, lat, _ in sorted(wins, key=lambda r: -r[2]):
                info(f"   {ahead:6.1f} m  {v:5.1f} km/h  횡오차 {lat:4.2f} m   {label}")
            info(f"→ 확정: port {probe.port} · frame {probe.frame or '?'} · mode {probe.mode}")
            info("   follow_drunk.py 로 옮길 때는 이 차량에 대한 ControlVehicle 호출을 "
                 "빼고, 궤적 점은 Map/GetMGeo 의 링크 waypoint 에서 뽑을 것")
        else:
            warn("어떤 조합에서도 궤적을 따라가지 않았다.")
            info("확인할 것:")
            info("  · GUI Network Settings 의 Ego Network 가 UDP 인가 (위 comm_type 줄)")
            info("  · 그 화면에 적힌 포트가 위 '포트 후보' 와 같은가")
            info("  · TrajectoryTrackingCmd 를 받는 프로토콜이 등록되어 있는가")
            info("  · 방화벽이 UDP 를 막고 있지 않은가 "
                 "(원격 시뮬이면 '듣는 쪽 없음' 판정이 안 된다)")
            info("  · 2단계에서 Automode 를 걸었을 때도 안 되는가")
        probe.report_state("종료 —")
    except KeyboardInterrupt:
        print("\n    중단됨")
    except SimError as exc:
        print(f"\n실패: {exc}", file=sys.stderr)
        return 1
    finally:
        try:
            probe.reset()
        except Exception:
            pass
        sim.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
