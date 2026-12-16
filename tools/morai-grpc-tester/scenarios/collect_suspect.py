#!/usr/bin/env python3
"""PATROL 관점의 SUSPECT 데이터 수집 시나리오 — Jira S15P21A205-47.

    python scenarios/collect_suspect.py --target 127.0.0.1:7789

R_KR_PG_KIAPI 에서 순찰차(PATROL)와 대상 차량(SUSPECT) 두 대를 MGeo 차로 중심선에
따라 굴리면서, **SUSPECT 의 실제 차량 상태(GT)** 와 **PATROL 센서가 볼 장면** 을
같은 시각에 함께 남긴다. AI 팀이 이 둘의 오차를 정량화하는 데 쓴다.

주행 시나리오 (약 45초 · 468 m · 직진 42 km/h)
    ① (666.38, -1021.31) 스폰, 2차선 도로 우측 차선. SUSPECT 는 10 m 앞
    ② (566.39, -910.75)  SUSPECT 좌측 차선으로 변경 → PATROL 이 뒤이어 변경
    ③ (422.47, -756.86)  도로를 따라 좌회전 (최소 반경 10 m — 18 km/h 로 통과한다)
    ④ (413.97, -814.47)  두 대 정차 후 종료

기준선은 `mgeo_path.py` 가 MGeo 링크 좌표에서 만든다. `follow_drunk.py` 의 직선
기준선과 달리 곡선·좌회전 구간에서도 도로를 벗어나지 않는다.

**센서 원본은 gRPC 로 나오지 않는다.** `Sensor/GetSensorData` 의 응답에는
`ground_truth` 필드밖에 없고, 그 GROUNDTRUTH 센서마저 이 빌드에서는 화각·거리를
지정할 수 없어(`SetSensorSetting` 거부) 빈 목록만 준다. 그래서 붙이지 않는다.
센서 원본은 네 센서를 UDP(`--capture`)로, 레이더를 rosbridge(`--rosbridge-port`)로
받는다. GT(`gt.csv`) · MGeo · 카메라 파라미터는 `--capture none` 이어도 항상 확보된다.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import queue
import socket
import struct
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mgeo_path as M  # noqa: E402
import rosbridge_capture as RB  # noqa: E402
import simlib as S  # noqa: E402
from simlib import ACTOR, ENV, SENSOR, SIM, SIMULATOR, SimError, clamp  # noqa: E402

BASE = Path(__file__).resolve().parent.parent
HERE = Path(__file__).resolve().parent

# sensor_revise.json 의 리스트 이름 → (센서 타입 enum, 설정 블록 키)
SENSOR_LISTS = [
    ("cameraList", "SENSOR_TYPE_CAMERA", "cc"),
    ("Lidar3DList", "SENSOR_TYPE_LIDAR3D", "lc"),
    ("Lidar2DList", "SENSOR_TYPE_LIDAR2D", "lc"),
    ("GPSList", "SENSOR_TYPE_GPS", "gc"),
    ("IMUList", "SENSOR_TYPE_IMU", "ic"),
    ("RadarList", "SENSOR_TYPE_RADAR", "rc"),
    ("UltrasonicList", "SENSOR_TYPE_ULTRASONIC", "uc"),
]

STAGES = ("STRAIGHT_R", "LANE_CHANGE", "STRAIGHT_L", "LEFT_TURN", "FINAL", "STOPPED")


# ────────────────────────────────────────────────────────── 센서 구성
def load_sensor_config(path: Path) -> tuple[list, dict]:
    """sensor_revise.json → AddSensor 용 목록과 카메라 파라미터.

    `pos` / `rot` 이 문자열로 들어 있어(MORAI GUI 내보내기 형식) float 로 바꾼다.
    `rot` 은 (roll, pitch, yaw) 이고 gRPC Transform.rotation 의 (x, y, z) 에 그
    순서로 들어간다.
    """
    if not path.exists():
        raise SimError(f"센서 구성 파일이 없다: {path}")
    cfg = json.loads(path.read_text(encoding="utf-8"))
    out, cam = [], {}
    for key, stype, block in SENSOR_LISTS:
        for item in cfg.get(key) or []:
            pos = item.get("pos") or {}
            rot = item.get("rot") or {}
            conf = item.get(block) or {}
            out.append({
                "type": stype,
                "unique_id": item.get("m_SensorUniqueID"),
                "name": conf.get("sensorName") or stype,
                "period": conf.get("sensorPeriod"),
                "location": {"x": float(pos.get("x", 0.0)), "y": float(pos.get("y", 0.0)),
                             "z": float(pos.get("z", 0.0))},
                "rotation": {"x": float(rot.get("roll", 0.0)), "y": float(rot.get("pitch", 0.0)),
                             "z": float(rot.get("yaw", 0.0))},
                "udp": conf.get("udpConfig") or {},
                "ros2": conf.get("ros2NativeConfig") or {},
            })
            if stype == "SENSOR_TYPE_CAMERA" and not cam:
                f = float(conf.get("focalLengthpixel") or 0.0)
                pp = conf.get("principalPoint") or {}
                cam = {
                    "width": int(conf.get("cameraResWidth") or 0),
                    "height": int(conf.get("cameraResHeight") or 0),
                    "fov_deg": float(conf.get("cameraFOV") or 0.0),
                    "focal_length_px": f,
                    "focal_length_mm": float(conf.get("focalLengthmm") or 0.0),
                    "sensor_size_mm": conf.get("sensorSize") or {},
                    "principal_point": [float(pp.get("x", 0.0)), float(pp.get("y", 0.0))],
                    "K": [[f, 0.0, float(pp.get("x", 0.0))],
                          [0.0, f, float(pp.get("y", 0.0))],
                          [0.0, 0.0, 1.0]],
                    "D": list(conf.get("lensDistortion") or []),
                    "jpeg_quality": conf.get("compressedRatio"),
                    "extrinsic_from_vehicle": {
                        "location": {"x": float(pos.get("x", 0.0)),
                                     "y": float(pos.get("y", 0.0)),
                                     "z": float(pos.get("z", 0.0))},
                        "rotation_rpy_deg": [float(rot.get("roll", 0.0)),
                                             float(rot.get("pitch", 0.0)),
                                             float(rot.get("yaw", 0.0))],
                    },
                }
    return out, cam


# ────────────────────────────────────────────────────────── UDP 원본 수집
class UdpCapture:
    """센서 UDP 포트를 그대로 받아 길이 접두 바이너리로 떨어뜨린다.

    패킷을 해석하지 않는다. MORAI 의 카메라/LiDAR/RADAR UDP 규격은 센서마다
    다르고 빌드에 따라 바뀌므로, 여기서는 **원본을 잃지 않는 것**만 책임진다.
    `<uint32 길이><uint64 수신시각_ns><payload>` 를 이어 쓴다.
    """

    def __init__(self, sensors: list, out: Path, bind_ip: str = "0.0.0.0"):
        self.out = out
        self.threads: list[threading.Thread] = []
        self.stop = threading.Event()
        self.counts: dict[str, int] = {}
        self.errors: list[str] = []
        out.mkdir(parents=True, exist_ok=True)
        seen = set()
        for sn in sensors:
            port = (sn["udp"] or {}).get("destinationPort")
            host = (sn["udp"] or {}).get("hostPort")
            if port and host and int(port) == int(host):
                # 실측 — RADAR 가 이 상태였고 패킷이 하나도 오지 않았다.
                # hostPort 는 시뮬레이터가 **자기 송신 소켓으로 잡는** 포트다
                # (netstat 으로 Simulator.exe 가 점유한 것을 확인했다).
                # destinationPort 가 같으면 자기 자신에게 보내는 셈이라 이쪽
                # 바인드로는 아무것도 받을 수 없다. 센서 구성에서 두 포트를
                # 다르게 지정해야 한다 — 스크립트에서 고칠 수 있는 문제가 아니다.
                self.errors.append(
                    f"{sn['name']}({sn['type'].replace('SENSOR_TYPE_', '')}) "
                    f"destinationPort 와 hostPort 가 모두 {port} 다. 시뮬레이터가 "
                    f"{port} 를 점유하므로 수신은 0 이 된다 — MORAI 센서 설정에서 "
                    f"destinationPort 를 다른 값으로 바꿀 것")
            if not port or port in seen:
                if port:
                    self.errors.append(
                        f"{sn['name']}({sn['type']}) 포트 {port} 중복 — 건너뜀")
                continue
            seen.add(port)
            tag = f"{sn['type'].replace('SENSOR_TYPE_', '').lower()}-{sn['unique_id']}"
            # 0 으로 미리 넣어 둔다. 이렇게 해야 **한 패킷도 못 받은 센서**가
            # 요약에서 사라지지 않는다. 레이더를 ROS 모드로 두면 UDP 로는
            # 아무것도 오지 않고 파일도 만들지 않으므로, 요약에 줄이 없으면
            # 왜 없는지 알 길이 없다.
            self.counts[tag] = 0
            self.threads.append(threading.Thread(
                target=self._pump, args=(tag, bind_ip, int(port)), daemon=True))
        for t in self.threads:
            t.start()

    def _pump(self, tag: str, ip: str, port: int) -> None:
        try:
            sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sk.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
            sk.settimeout(0.5)
            sk.bind((ip, port))
        except OSError as exc:
            self.errors.append(f"{tag} 포트 {port} 바인드 실패: {exc}")
            return
        n = 0
        fh = None
        try:
            while not self.stop.is_set():
                try:
                    data = sk.recv(65535)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if fh is None:
                    # 파일은 **첫 패킷이 올 때** 만든다. 레이더처럼 ROS 모드로
                    # 둔 센서는 UDP 로 아무것도 보내지 않는데, 그때 0 바이트
                    # `radar-5.bin` 이 남으면 같은 디렉터리의 `radar.jsonl` 과
                    # 헷갈린다. 받은 것이 없으면 파일도 없는 것이 맞다.
                    fh = (self.out / f"{tag}.bin").open("wb")
                fh.write(struct.pack("<IQ", len(data), time.time_ns()) + data)
                n += 1
                self.counts[tag] = n
        finally:
            if fh is not None:
                fh.close()
            sk.close()

    def close(self) -> None:
        self.stop.set()
        for t in self.threads:
            t.join(timeout=1.5)


# ────────────────────────────────────────────────────────── 파일 저장 수집
class SaveWorker:
    """`SaveSensorData` 를 별도 스레드에서 던진다.

    이 RPC 는 **응답을 돌려주지 않는다.** 실측 — 120초를 기다려도 무응답이었지만
    파일은 즉시 생겼고, 데드라인을 0.3초로 끊어도 PNG 가 온전히 나왔다. 그래서
    ``DEADLINE_EXCEEDED`` 를 실패로 보지 않는다. 대신 한 번에 데드라인만큼
    붙잡히므로 5 Hz 수집 루프에서 직접 부르면 루프가 밀린다 — 그래서 스레드로 뺀다.

    같은 빌드에서 **파일이 생기는 센서는 카메라뿐**이었다
    (``<file_dir>/CAMERA_4/<이름>_Intensity.png``). LiDAR·RADAR·GPS·IMU 는 아무것도
    남지 않는다. 그래서 기본 수집 방식은 ``--capture udp`` 다.
    """

    def __init__(self, target: str, client_key: str, out: Path, deadline: float = 0.4):
        self.out = out
        self.deadline = deadline
        self.q: "queue.Queue[str | None]" = queue.Queue(maxsize=8)
        self.sent = self.dropped = 0
        self.sim = S.Sim(target, client_key, deadline)
        out.mkdir(parents=True, exist_ok=True)
        self.thread = threading.Thread(target=self._pump, daemon=True)
        self.thread.start()

    def _pump(self) -> None:
        while True:
            name = self.q.get()
            if name is None:
                return
            try:
                self.sim.call(SENSOR + "SaveSensorData", {
                    "is_custom_file_name": True,
                    "custom_file_name": name,
                    "file_dir": str(self.out),
                }, timeout=self.deadline)
            except SimError:
                pass                      # 무응답이 정상이다. 파일은 이미 쓰였다
            self.sent += 1

    def submit(self, name: str) -> None:
        try:
            self.q.put_nowait(name)
        except queue.Full:
            self.dropped += 1             # 저장이 밀렸다. 주행을 멈추지는 않는다

    def close(self) -> None:
        try:
            self.q.put_nowait(None)
        except queue.Full:
            pass
        self.thread.join(timeout=max(2.0, self.deadline * 3))
        self.sim.close()

    def files(self) -> int:
        return sum(1 for p in self.out.rglob("*") if p.is_file())


# ────────────────────────────────────────────────────────── 기록
class Recorder:
    HEAD = [
        "t", "t_sim_us", "tick", "stage",
        # PATROL (자차)
        "pat_x", "pat_y", "pat_z", "pat_roll", "pat_pitch", "pat_yaw",
        "pat_vx", "pat_vy", "pat_speed_kph", "pat_ax", "pat_ay", "pat_yaw_rate",
        "pat_throttle", "pat_brake", "pat_steer", "pat_s", "pat_cte",
        # SUSPECT (GT)
        "sus_x", "sus_y", "sus_z", "sus_roll", "sus_pitch", "sus_yaw",
        "sus_vx", "sus_vy", "sus_speed_kph", "sus_ax", "sus_ay", "sus_yaw_rate",
        "sus_s", "sus_cte", "sus_bbox_len", "sus_bbox_width", "sus_bbox_height",
        # PATROL 기준 상대량 — 센서 측정값과 직접 비교할 기준값이다
        "rel_x", "rel_y", "rel_range", "rel_speed_kph", "rel_heading_deg",
    ]

    def __init__(self, out: Path | None):
        self.dir = out
        self.rows = 0
        self.events: list[dict] = []
        self._csv = self._fh = None
        if out:
            out.mkdir(parents=True, exist_ok=True)
            self._fh = (out / "gt.csv").open("w", newline="", encoding="utf-8")
            self._csv = csv.writer(self._fh)
            self._csv.writerow(self.HEAD)

    def sample(self, row: list) -> None:
        if self._csv:
            self._csv.writerow(row)
            self.rows += 1

    def event(self, t: float, name: str, **fields) -> None:
        rec = {"t": round(t, 3), "event": name, **fields}
        self.events.append(rec)
        S.clear_line()
        print(f"    · {name} @ {t:5.1f}s "
              f"{' '.join(f'{k}={v}' for k, v in fields.items())}", flush=True)

    def close(self) -> None:
        if self._fh:
            self._fh.close()
        if self.dir:
            (self.dir / "events.jsonl").write_text(
                "".join(json.dumps(e, ensure_ascii=False) + "\n" for e in self.events),
                encoding="utf-8")


# ────────────────────────────────────────────────────────── 주행 주체
class Runner:
    """경로 하나를 추종하는 차량 한 대."""

    def __init__(self, vid: str, label: str, drive: dict, args, spec: dict,
                 vmax_kph: float | None = None):
        self.vid, self.label = vid, label
        self.path = drive["path"]
        self.marks = drive
        # 제어 목표는 출발 램프를 넣지 않는다(launch=False). 넣으면 s=0 에서 목표가
        # 0 이 되어 출발하지 못한다. v_launch 는 소요 시간 추정에만 쓴다.
        #
        # vmax 는 차량마다 다르다. SUSPECT 는 --speed 로 정속 주행하지만, PATROL 의
        # 실제 목표는 간격 유지에서 나오므로 프로파일은 '코너·정차가 허용하는
        # 상한' 역할만 해야 한다. PATROL 에 --speed 를 상한으로 주면 선행차와 같은
        # 속도로 잠겨 **벌어진 간격을 영원히 좁히지 못한다** — 실측에서 23 m 에서
        # 굳었다. 그래서 PATROL 은 --max-speed 를 상한으로 쓴다.
        # 횡가속 허용치도 같은 이유로 순찰차만 키운다. 코너를 빠져나올 때
        # 선행차는 이미 완만한 구간에 있고 순찰차는 아직 굽은 구간에 있어,
        # 자기 위치의 곡률 한계(3.0 m/s^2 → 22 km/h)가 선행차의 속도(34 km/h)를
        # 막는다. 추격차가 대상차보다 코너를 세게 도는 것은 의도한 설정이다.
        vmax = args.speed if vmax_kph is None else vmax_kph
        a_lat_cap = args.a_lat if vmax_kph is None else args.a_lat_pat
        self.v = M.speed_profile(self.path, vmax, a_lat_cap, args.a_acc,
                                 args.a_dec, args.min_speed, launch=False)
        # v_track 은 상한을 항상 --speed 로 둔다. 두 대가 같은 v(s) 곡선을 타면
        # 호길이로 10 m 떨어진 상태가 코너에서도 그대로 유지된다. 순찰차의 v 는
        # --max-speed 상한이라 '한계' 로만 쓰고, 앞먹임은 이쪽을 쓴다.
        self.v_track = (self.v if vmax_kph is None else
                        M.speed_profile(self.path, args.speed, args.a_lat, args.a_acc,
                                        args.a_dec, args.min_speed, launch=False))
        self.v_launch = M.speed_profile(self.path, args.speed, args.a_lat, args.a_acc,
                                        args.a_dec, args.min_speed, launch=True)
        self.loop = S.SpeedLoop(args.rate, args.kp_speed, args.ki_speed)
        self.spec = spec
        self.s = 0.0
        self.cte = 0.0
        self.stage = STAGES[0]
        self.stopped = False
        # 좌회전 구간을 곡률로 정한다. 링크 id 로 판정하면 경로가 바뀔 때마다
        # 손봐야 하지만, 곡률은 경로가 무엇이든 그대로 성립한다.
        big = [i for i, k in enumerate(self.path.curvature)
               if k > 0.02 and self.path.s[i] > drive["s_lc_end"] + 5.0]
        self.turn_in = self.path.s[big[0]] if big else drive["s_turn"]
        self.turn_out = self.path.s[big[-1]] if big else drive["s_turn"] + 50.0

    def init_s(self, x: float, y: float) -> None:
        self.s = self.path.project(x, y)[0]

    def target_speed_kph(self) -> float:
        return self.v[self.path.index_at(self.s)] * 3.6

    def track_speed_kph(self, preview: float = 0.0) -> float:
        """자기 위치의 기준 속도. 간격 유지의 앞먹임으로 쓴다.

        `preview` 를 주면 **s+preview 지점의** 기준 속도를 준다. 이유는 기하다.
        두 대가 각자 자기 위치의 v(s) 를 그대로 타면 유지되는 것은 거리가 아니라
        **시간 간격** 이다. 궤적이 서로 시간 이동 관계이므로 호길이 차이는
        ∫v dt 로 줄어든다 — 42 → 20 km/h 로 절반 이하로 감속하는 좌회전 진입에서
        10 m 는 5 m 쪽으로 수축한다(실측 6.5 m). 뒤차의 감속이 늦은 것이 아니라
        v(s) 추종 자체가 등시간 추종이다. 거리 10 m 를 지키려면 뒤차가 **선행차의
        속도** 를 내야 하고, 그것이 곧 preview(=목표 간격) 만큼 앞의 v(s) 다.

        `s_sus` 를 직접 쓰면 안 된다. 간격이 벌어진 상태에서는 더 앞쪽(더 느린)
        속도를 참조해 더 감속하고, 그래서 더 벌어지는 양의 되먹임이 된다 — 실측
        17 m. 고정 이동량이라 그 되먹임이 없다. 곡률 한계는 아래 `target_speed_kph`
        상한이 잡는다(자기 위치가 선행차보다 더 굽은 구간에서는 벌어지는 게 맞다).
        """
        if preview <= 0.0:
            return self.v_track[self.path.index_at(self.s)] * 3.6
        return self.v_track[self.path.index_at(
            min(self.s + preview, self.path.length))] * 3.6

    def stage_at(self, s: float) -> str:
        if self.stopped:
            return "STOPPED"
        if s < self.marks["s_lc_start"]:
            return "STRAIGHT_R"
        if s < self.marks["s_lc_end"]:
            return "LANE_CHANGE"
        if s < self.turn_in:
            return "STRAIGHT_L"
        if s <= self.turn_out:
            return "LEFT_TURN"
        return "FINAL"

    def update(self, state: dict, args) -> tuple[float, float]:
        """상태를 받아 (호길이 s, 횡편차) 갱신 후 반환."""
        x, y = S.xy_of(state)
        self.s, self.cte = self.path.project(x, y, hint_s=self.s, window=args.track_window)
        return self.s, self.cte

    def steer(self, state: dict, args) -> float:
        x, y = S.xy_of(state)
        v_mps = S.speed_kph(state) / 3.6
        ld = clamp(args.ld_base + args.ld_gain * v_mps, args.ld_min, args.ld_max)
        target = self.path.point_at(min(self.s + ld, self.path.length))
        st = S.pure_pursuit(x, y, S.yaw_of(state), target,
                            self.spec["wheel_base"], self.spec["max_steer"])
        # 정지 상태에서 조향만 최대로 꺾이는 제자리 타각을 막는다
        return st * clamp(v_mps / 1.5, 0.0, 1.0)


# ────────────────────────────────────────────────────────── 단계
def phase_probe(sim: S.Sim, args) -> None:
    S.step("연결 확인 · 맵과 차량 모델 조회")
    version = S.wait_ready(sim, args.connect_timeout)
    S.clear_line()
    S.info(f"시뮬레이터 버전 : {version}")

    maps = sim.call(SIMULATOR + "GetAvailableMaps").get("values") or []
    if args.map not in maps:
        S.warn(f"'{args.map}' 가 맵 목록에 없다. 그대로 시도한다. "
               f"사용 가능: {', '.join(maps[:8])}")
    else:
        S.info(f"맵 : {args.map}")

    # Ego 로 띄울 수 있는 모델과 스폰할 수 있는 모델이 **다르다**. 실측 결과
    # 2021_Hyundai_GV70(_Sensor) 는 ego_vehicle 에만 있고 surround_vehicle 에는
    # 없어서, SUSPECT 모델로 주면 SpawnVehicle 이 NOT_FOUND_OPTION_NAME 으로 거부한다.
    avail = sim.soft(SIMULATOR + "GetAvailableObject", {"vehicle": True}) or {}
    egos = avail.get("ego_vehicle") or []
    surround = avail.get("surround_vehicle") or []
    if egos and args.model not in egos:
        S.warn(f"PATROL 모델 '{args.model}' 가 ego_vehicle 목록에 없다. 그대로 시도한다. "
               f"사용 가능: {', '.join(egos[:8])}")
    else:
        S.info(f"PATROL 차량 모델 : {args.model}")

    sus_model = args.suspect_model or args.model
    if surround and sus_model not in surround:
        S.warn(f"SUSPECT 모델 '{sus_model}' 가 surround_vehicle 목록에 없다 — "
               f"SpawnVehicle 이 거부할 것이다")
        S.info(f"  --suspect-model 로 다음 중 하나를 줄 것: {', '.join(surround[:8])}")
    else:
        S.info(f"SUSPECT 차량 모델 : {sus_model}")

    path = sim.soft(SIMULATOR + "GetDataPath") or {}
    if path.get("value"):
        S.info(f"시뮬레이터 데이터 경로 : {path['value']}")


def phase_start(sim: S.Sim, args, route: dict) -> None:
    pos = args.patrol_pos or route["spec"]["spawn"]["pos"]
    rot = args.patrol_rot or route["spec"]["spawn"]["rot"]
    S.step(f"시뮬레이션 시작 — PATROL 생성  [{args.map}]")
    S.info(f"스폰 위치 ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})  "
           f"자세 roll {rot[0]:+.3f}° pitch {rot[1]:+.3f}° yaw {rot[2]:.3f}°")
    S.info(f"맵 로딩은 오래 걸린다. 최대 {args.start_timeout:.0f}초까지 기다린다.")
    body = {
        "map_and_vehicle": {"map_name": args.map, "ego_vehicle_model": args.model},
        "ego_setting": {"ego_id": args.patrol, "label": "PATROL", "client_key": sim.key},
        "ego_transform": {"location": S.vec3(pos), "rotation": S.vec3(rot)},
        "mode": {"type": "SYNC_MODE_TYPE_UNSPECIFIED", "tick_period": 0},
        "simulation_settings": {"morai_scenario_filename": "",
                                "sensor_setting_filename": args.sensor_setting_name},
        "client_key": sim.key,
    }
    if args.sensor_setting_name:
        S.info(f"센서 구성 파일 지정 : '{args.sensor_setting_name}'")
    try:
        sim.call(SIM + "Start", body, timeout=args.start_timeout)
    except SimError as exc:
        # 로딩이 길어 응답만 늦는 경우가 있다. 차량이 실제로 뜨는지로 판정한다.
        if "DEADLINE_EXCEEDED" not in str(exc):
            raise
        S.warn("Start 응답이 늦다. 로딩이 진행 중일 수 있으니 차량 등장 여부로 판정한다")


def phase_sensors(sim: S.Sim, args, sensors: list) -> list:
    """PATROL 에 센서를 붙인다. 구성 파일이 먹었으면 부착을 건너뛴다.

    `AddSensor` 는 **타입과 부착 위치만** 받는다. 해상도·화각·포트·토픽은 넣을 수
    없으므로, 그 값들이 필요하면 시뮬레이터가 센서 구성 파일을 로드해야 한다
    (`--sensor-setting-name` 또는 `--load-sensor-file`). 그래서 순서는
    ① 구성 파일이 이미 적용됐는지 확인 → ② 아니면 위치만이라도 AddSensor 다.
    """
    S.step("PATROL 센서 부착")
    added: list = []
    got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.patrol)) or {}
    have = got.get("values") or []
    if have:
        S.info(f"이미 센서 {len(have)}개가 붙어 있다 (구성 파일이 적용된 것으로 본다)")
        want = {s["type"] for s in sensors}
        missing = want - {v.get("sensor_type") for v in have}
        if missing:
            S.warn("구성 파일에 있는데 붙어 있지 않은 센서: " + ", ".join(sorted(missing)))
    else:
        if args.load_sensor_file:
            S.info(f"LoadSensorFile('{args.load_sensor_file}') 시도")
            sim.soft(SENSOR + "LoadSensorFile", {"value": args.load_sensor_file})
            got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.patrol)) or {}
            have = got.get("values") or []
        if not have:
            for sn in sensors:
                ok = sim.soft(SENSOR + "AddSensor", {
                    "vehicle_id": sim.actor(args.patrol),
                    "sensor_type": sn["type"],
                    "transform": {"location": sn["location"], "rotation": sn["rotation"]},
                })
                mark = "부착" if ok is not None else "실패"
                if ok is not None:
                    added.append(sn["type"])
                S.info(f"  {sn['type'].replace('SENSOR_TYPE_', ''):11s} "
                       f"({sn['location']['x']:.3f}, {sn['location']['y']:.3f}, "
                       f"{sn['location']['z']:.3f})  {mark}")
            got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.patrol)) or {}
            have = got.get("values") or []

    # GROUNDTRUTH 센서는 붙이지 않는다. 이 빌드에서는 `SetSensorSetting` 이
    # 거부돼(CONE·CYLINDER × filter 유무 4가지 모두 `Unknown error`) 화각·거리를
    # 넣을 수 없고, 그러면 `GetSensorData` 가 빈 목록만 준다. 즉 얻을 것이 없다.
    # SUSPECT 의 정답은 `GetAllActorsState` 로 받는 `gt.csv` 가 정본이다.

    # 우리가 붙인 것만 정리 단계에서 뗀다. --no-start 로 남의 세션에 붙었을 때
    # 상대 차량의 센서 구성을 바꿔 놓고 나가지 않기 위한 것이다.
    args._added_sensors = [v for v in have if v.get("sensor_type") in added]

    S.info(f"부착 확인 : 센서 {len(have)}개")
    for v in have:
        S.info(f"  id={((v.get('sensor_id') or {}).get('value'))!r} "
               f"type={v.get('sensor_type')}")

    if args.capture in ("save", "both"):
        # 실측(26.R1 계열)에서 이 RPC 는 UNIMPLEMENTED 다. 그런데 없어도
        # SaveSensorData 는 카메라 PNG 를 쓴다. 그래서 한 번만 시도하고 넘어간다.
        first = next(((v.get("sensor_id") or {}).get("value") for v in have
                      if (v.get("sensor_id") or {}).get("value")), None)
        if first is None:
            S.warn("센서 id 를 못 읽어 캡처 모드를 건드리지 않는다")
        else:
            try:
                sim.call(SENSOR + "SetSensorCaptureMode",
                         {"sensor_id": {"value": first},
                          "is_sensor_capture_mode_on": True})
                for v in have[1:]:
                    sid = (v.get("sensor_id") or {}).get("value")
                    if sid:
                        sim.soft(SENSOR + "SetSensorCaptureMode",
                                 {"sensor_id": {"value": sid},
                                  "is_sensor_capture_mode_on": True})
                S.info("센서 캡처 모드 ON")
            except SimError as exc:
                S.info(f"캡처 모드 설정을 건너뛴다 ({exc.args[0].split(']')[0]}]) — "
                       f"이 빌드에서는 없어도 SaveSensorData 가 동작한다")
    return have


def phase_spawn(sim: S.Sim, args, drive_sus: dict) -> tuple[dict, dict]:
    patrol = S.wait_for(sim, args.patrol, "PATROL", limit=args.start_timeout)
    px, py = S.xy_of(patrol)
    pz = ((patrol.get("transform") or {}).get("location") or {}).get("z", 0.0)
    S.info(f"PATROL 위치 ({px:.2f}, {py:.2f})  heading {S.yaw_of(patrol):.2f}°")

    path = drive_sus["path"]
    s0, lat0 = path.project(px, py)
    S.info(f"기준선 대비 s={s0:.2f} m · 횡편차 {lat0:+.2f} m")
    if abs(lat0) > 2.0:
        S.warn("스폰 지점이 기준선에서 2 m 넘게 떨어져 있다. 경로 파일과 맵이 맞는지 확인할 것")

    s_sus = min(s0 + args.gap, path.length)
    sx, sy = path.point_at(s_sus)
    syaw = path.heading_at(s_sus)
    S.step(f"SUSPECT 스폰 — 기준선 상 PATROL 앞 {args.gap:.0f} m")
    S.info(f"위치 ({sx:.2f}, {sy:.2f})  heading {syaw:.2f}°")

    # 스폰이 거부되는 두 가지를 미리 막는다. 실측에서 둘 다 겪었다.
    #   · 같은 id 가 남아 있으면 'Unknown error'
    #   · 스폰 지점에 다른 액터가 있으면 'NOT_CREATE_OBJECT'
    # 앞 실행을 --keep 으로 끝내면 Simulation/Start 가 그 액터를 지우지 않아서
    # 다음 실행이 그대로 막힌다.
    long = max(args.timeout, 30.0)
    blockers = []
    for vid, st in sim.states().items():
        if vid == args.patrol:
            continue
        if vid == args.suspect or math.dist(S.xy_of(st), (sx, sy)) < args.spawn_clear:
            blockers.append(vid)
    if blockers:
        S.warn(f"스폰을 막는 액터 {', '.join(blockers)} — 지우고 다시 스폰한다")
        for vid in blockers:
            sim.soft(ACTOR + "DestroyActor", sim.actor(vid), timeout=long)
        time.sleep(1.0)
        left = [v for v in blockers if v in sim.states()]
        if left:
            S.warn(f"{', '.join(left)} 를 지우지 못했다. 다른 client_key 로 만든 "
                   f"액터일 수 있다 — 테스터 UI 의 DestroyAllActors 로 지울 것")
    sim.call(ACTOR + "SpawnVehicle", {
        "spawn_info": {
            "actor_info": sim.actor(args.suspect),
            "transform": {"location": {"x": sx, "y": sy, "z": pz},
                          "rotation": {"x": 0.0, "y": 0.0, "z": syaw}},
            "model_name": args.suspect_model or args.model,
            "label": "SUSPECT",
            "is_multi_object_one_mode": False,
            "color": {"r": 200, "g": 40, "b": 40, "a": 255},
        },
        "velocity": 0.0,
        "pause": False,
        # true = 외부에서 제어하는 두 번째 Ego, false = 시뮬레이터가 모는 NPC
        "multi_ego": True,
    }, timeout=max(args.timeout, 60.0))

    suspect = S.wait_for(sim, args.suspect, "SUSPECT", limit=max(args.timeout * 2, 60.0))
    ahead, lat = S.relative(patrol, suspect)
    S.info(f"스폰 확인 — 종방향 {ahead:+.2f} m · 횡방향 {lat:+.2f} m")
    if ahead < args.gap * 0.5 or abs(lat) > abs(ahead):
        S.warn("의도한 위치와 다르다. 화면에서 SUSPECT 가 앞에 생겼는지 확인할 것")
    return patrol, suspect


def phase_setup(sim: S.Sim, args) -> None:
    S.step("제어 모드 · 기어 · 물리 설정")
    # VEHICLE_CONTROL_AUTO_MODE 는 MORAI 내장 자율주행이다. 그 모드에서는 우리가 보낸
    # ControlVehicle 이 무시되므로, 직접 조종할 때는 모드를 건드리지 않는 것이 맞다.
    S.info("제어 모드 : 건드리지 않음 (ControlVehicle 로 직접 조종)")
    for vid in (args.patrol, args.suspect):
        S.activate(sim, vid, ai=False)
    S.info("두 대 모두 : 일시정지 해제 · 물리 켬 · 내장 AI 끔 · 기어 D")

    if args.night:
        S.step("야간 조건 설정")
        sim.soft(ENV + "SetTime", {"hour": 22, "data_only": False, "instantly": True})
        S.info("22:00 · 즉시 적용")


def phase_verify(sim: S.Sim, args) -> bool:
    S.step("두 차량이 ControlVehicle 에 반응하는지 확인")
    ok0 = S.verify_one(sim, args.patrol, "PATROL", args.rate, args.verify_timeout)
    ok1 = S.verify_one(sim, args.suspect, "SUSPECT", args.rate, args.verify_timeout)
    if ok0 and ok1:
        return True
    dead = [v for v, ok in ((args.patrol, ok0), (args.suspect, ok1)) if not ok]
    S.warn("반응하지 않는 차량: " + ", ".join(dead))
    S.info("원인을 찾으려면 다른 터미널에서 (시뮬을 켜 둔 채로):")
    for vid in dead:
        S.info(f"    python scenarios/probe_control.py --target {args.target} --ego {vid}")
    return False


# ────────────────────────────────────────────────────────── 주행 · 수집
def phase_run(sim: S.Sim, args, rec: Recorder, pat: Runner, sus: Runner,
              sensor_infos: list, saver: "SaveWorker | None") -> dict:
    S.step(f"주행 시작 — {pat.path.length:.0f} m · 제어 {args.rate:.0f} Hz · "
           f"수집 {args.sample_hz:.0f} Hz")
    S.info(f"SUSPECT 차선변경 s={sus.marks['s_lc_start']:.0f}→{sus.marks['s_lc_end']:.0f} m · "
           f"PATROL s={pat.marks['s_lc_start']:.0f}→{pat.marks['s_lc_end']:.0f} m")
    S.info(f"좌회전 구간 s={sus.turn_in:.0f}~{sus.turn_out:.0f} m · "
           f"목표 정차 s={sus.path.length:.0f} m")
    S.info(f"예상 소요 {M.profile_duration(sus.path, sus.v_launch):.1f}초. Ctrl+C 로 중단해도 정리는 실행된다.")

    period = 1.0 / args.rate
    n_sample = max(1, int(round(args.rate / args.sample_hz)))
    n_save = max(1, int(round(args.rate / max(args.save_hz, 0.01))))
    t0 = time.perf_counter()
    tick = misses = saved = slow = 0
    stop_since = sus_stop_t = None
    stats = {"samples": 0, "saved": 0, "duration": 0.0, "max_cte": 0.0,
             "max_gap_err": 0.0, "slow_ticks": 0}

    while True:
        loop_start = time.perf_counter()
        t = loop_start - t0
        if t > args.max_duration:
            S.warn(f"안전 상한 {args.max_duration:.0f}초를 넘겼다. 중단한다")
            break

        try:
            states = sim.states(timeout=period * 2)
        except SimError:
            misses += 1
            if misses > args.rate * 5:
                raise SimError("상태 조회가 5초 넘게 연속 실패했다")
            time.sleep(period)
            continue
        misses = 0

        sp, ss = states.get(args.patrol), states.get(args.suspect)
        if not sp or not ss:
            S.warn("차량이 목록에서 사라졌다. 중단한다")
            break

        for r, st in ((pat, sp), (sus, ss)):
            r.update(st, args)
        stats["max_cte"] = max(stats["max_cte"], abs(sus.cte), abs(pat.cte))

        v_pat, v_sus = S.speed_kph(sp), S.speed_kph(ss)
        gap, lat = S.relative(sp, ss)
        # 간격 제어는 **경로 호길이 차이** 로 한다. rel_x(자차 heading 에 투영한
        # 거리)는 곡선에서 실제 추종거리와 어긋난다 — 정차점이 곡선상이라 실측에서
        # 4 m 차이가 났고, 그만큼 순찰차가 더 파고들었다. 두 경로는 길이가 같고
        # 차선변경 램프 밖에서는 같은 기하이므로 s 를 그대로 비교할 수 있다.
        # rel_x / rel_y 는 센서 좌표계 값이라 gt.csv 에는 그대로 남긴다.
        gap_s = sus.s - pat.s
        if not sus.stopped:
            stats["max_gap_err"] = max(stats["max_gap_err"], abs(gap_s - args.gap))

        # ── 스테이지 전이 기록
        for r, name in ((sus, "SUSPECT"), (pat, "PATROL")):
            new = r.stage_at(r.s)
            if new != r.stage:
                rec.event(t, f"{name}_{new}", s=round(r.s, 1),
                          kph=round(S.speed_kph(ss if r is sus else sp), 1))
                r.stage = new

        # ── SUSPECT : 경로 추종 + 프로파일 속도
        near_end = sus.s >= sus.path.length - args.stop_tol
        if near_end and v_sus < 1.0:
            sus.stopped = True
        tgt_sus = 0.0 if near_end else sus.target_speed_kph()
        sim.soft(ACTOR + "ControlVehicle", {
            "actor_info": sim.actor(args.suspect),
            "steer": round(sus.steer(ss, args), 4),
            **S.throttle_cmd(sus.loop, tgt_sus, v_sus),
        }, timeout=period)

        # ── PATROL : 경로 추종 + 간격 유지
        #
        # 앞먹임은 **자기 위치의 기준 속도** 다. 두 대가 같은 v(s) 곡선을 타므로
        # 호길이로 10 m 떨어진 상태가 직진에서도 코너에서도 유지된다.
        #
        # 여기까지 두 번 틀렸다. ① 실측 속도(v_sus)로 잡으니 출발 순간 선행차가
        # 0 km/h 라 순찰차 목표도 0 이 되어 간격이 20 m 이상 벌어졌다. ② 선행차의
        # 지령 속도(tgt_sus)로 잡으니 출발은 해결됐지만, 코너에서는 선행차가 있는
        # **앞쪽** 위치에 맞는 속도를 따라가 과하게 감속해 간격이 17 m 로 벌어졌다.
        # 결국 각자 자기 위치의 속도를 타는 것이 맞다.
        #
        # 여기에 간격 오차(비례)와 접근 속도(미분)를 더한다. 미분항이 없으면
        # 벌어진 간격을 좁힐 때 과하게 붙었다 떨어지는 진동이 남는다.
# ③ 자기 위치의 값만 보니 좌회전 진입에서 간격이 6.5 m 로 좁아졌다.
        # v(s) 를 각자 타는 것은 **등시간** 추종이라 감속하면 거리가 줄어든다.
        # 거리를 지키려면 목표 간격만큼 앞의 v(s) — 즉 선행차의 속도 — 를 낸다.
        # (`s_sus` 를 직접 참조하면 벌어질수록 더 감속하는 되먹임이 된다.)
        tgt_pat = (pat.track_speed_kph(args.preview)
                   + args.kp_gap * (gap_s - args.gap) * 3.6
                   - args.kd_gap * (v_pat - v_sus))
        # 곡률·정차 한계는 절대 넘지 않는다 (pat.v 는 --max-speed 상한 프로파일)
        tgt_pat = clamp(min(tgt_pat, pat.target_speed_kph()), 0.0, args.max_speed)
        if gap_s < args.gap * 0.35:          # 너무 붙으면 확실히 뗀다
            tgt_pat = 0.0
        elif sus.stopped and gap_s < args.gap:
            # 선행차가 정차점에서 멈췄다. 목표 간격에서 제동을 시작한다. 0.8×
            # 에서 시작하면 관성으로 5 m 까지 파고들었다(실측).
            tgt_pat = 0.0
        elif v_sus < 1.0 and gap_s < args.gap * 0.6:
            # 선행차가 지령을 받고도 못 나가는 경우다. 앞먹임만 믿으면 들이받는다.
            # 스폰 간격이 목표보다 살짝 짧게 잡힐 수 있으므로(실측 9.99 m) 여기서
            # 0.8× 을 쓰면 출발 자체가 막힌다. 그래서 0.6× 로 둔다.
            tgt_pat = 0.0
        # 선행차가 멈췄다고 순찰차 목표를 0 으로 누르지 않는다. 그러면 그 자리에
        # 서 버려서, 선행차가 감속하는 마지막 구간에 벌어진 간격이 그대로 남는다
        # (실측 18~19 m). 위 식의 간격항이 남아 있으므로 목표 간격까지 천천히
        # 붙은 뒤 바로 위 조건에 걸려 선다.
        cmd_pat = S.throttle_cmd(pat.loop, tgt_pat, v_pat)
        sim.soft(ACTOR + "ControlVehicle", {
            "actor_info": sim.actor(args.patrol),
            "steer": round(pat.steer(sp, args), 4),
            **cmd_pat,
        }, timeout=period)

        # ── 수집 (5 Hz)
        if tick % n_sample == 0:
            ts = sim.soft(SIMULATOR + "GetTimestamp", timeout=period) or {}
            rec.sample(_row(t, ts.get("value"), tick, sus.stage, sp, ss, pat, sus,
                            gap, lat, v_pat, v_sus))
            stats["samples"] += 1
            if saver and tick % n_save == 0:
                saver.submit(f"{saved:05d}")
                saved += 1
                stats["saved"] = saved

        if tick % 5 == 0:
            print(f"\r    t={t:6.1f}s  {sus.stage:11s} s={sus.s:6.1f}m  간격 {gap:5.1f}m  "
                  f"PATROL {v_pat:5.1f}→{tgt_pat:5.1f}  SUSPECT {v_sus:5.1f}→{tgt_sus:5.1f} km/h  "
                  f"cte {sus.cte:+.2f}m   ", end="", flush=True)

        if sus.stopped:
            # 순찰차가 목표 간격까지 붙어 멈춘 뒤부터 유지시간을 센다. 선행차가
            # 서는 순간 바로 끝내면 마지막 구간에서 벌어진 간격이 그대로 기록에
            # 남는다. 붙지 못해도 --max-duration 이 받아 준다.
            sus_stop_t = sus_stop_t or t
            close = v_pat < 1.0 and gap_s <= args.gap + args.stop_gap_tol
            # 접근에 쓸 시간을 제한한다. 코너에서 간격이 크게 벌어진 채로
            # 끝나면 4 km/h 대로 기어들어와 실측에서 32초가 더 걸렸다.
            if t - sus_stop_t >= args.stop_approach and not close:
                S.warn(f"순찰차가 {args.stop_approach:.0f}초 안에 목표 간격까지 "
                       f"붙지 못했다 (간격 {gap_s:.1f} m). 그대로 종료한다")
                stats["duration"] = t
                break
            if close:
                stop_since = stop_since or t
                if t - stop_since >= args.stop_hold:
                    stats["duration"] = t
                    break
            else:
                stop_since = None

        # 경로에서 이 정도 벗어나면 이미 도로 밖이고 데이터도 못 쓴다. 실측에서
        # SaveSensorData 가 gRPC 를 붙잡아 제어 루프가 굶었을 때 55 m 까지 벌어졌다.
        if max(abs(sus.cte), abs(pat.cte)) > args.max_cte:
            raise SimError(
                f"경로 횡편차가 {args.max_cte:.1f} m 를 넘었다 "
                f"(SUSPECT {sus.cte:+.1f} · PATROL {pat.cte:+.1f}). 중단한다. "
                f"제어 루프가 밀렸는지(--capture save) 확인할 것")

        tick += 1
        # 루프가 목표 주기를 못 지키면 추종이 무너진다. 조용히 넘어가면 원인을
        # 못 찾으므로 한 번 알린다.
        spent = time.perf_counter() - loop_start
        if spent > period * 1.5:
            slow += 1
            if slow == int(args.rate):
                S.warn(f"제어 루프가 목표 {args.rate:.0f} Hz 를 못 지키고 있다 "
                       f"(최근 주기 {spent * 1000:.0f} ms). gRPC 가 붐비는지 확인할 것")
        stats["slow_ticks"] = slow
        time.sleep(max(0.0, period - spent))

    print()
    stats["duration"] = stats["duration"] or (time.perf_counter() - t0)
    if not sus.stopped:
        S.warn(f"정차점에 도달하지 못한 채 끝났다 (SUSPECT s={sus.s:.1f} / "
               f"{sus.path.length:.1f} m)")

    # 확실히 세운다
    for _ in range(int(args.rate)):
        for vid in (args.suspect, args.patrol):
            sim.soft(ACTOR + "ControlVehicle", {
                "actor_info": sim.actor(vid),
                "long_cmd_type": "LONG_CMD_TYPE_THROTTLE",
                "throttle": 0.0, "brake": 1.0, "steer": 0.0,
            }, timeout=period * 2)
        time.sleep(period)
    return stats


def _row(t, t_sim, tick, stage, sp, ss, pat, sus, gap, lat, v_pat, v_sus) -> list:
    def blk(st):
        loc = (st.get("transform") or {}).get("location") or {}
        rot = (st.get("transform") or {}).get("rotation") or {}
        vel = st.get("global_velocity") or st.get("velocity") or {}
        acc = st.get("acceleration") or {}
        ang = st.get("angular_velocity") or {}
        return (loc.get("x", 0.0), loc.get("y", 0.0), loc.get("z", 0.0),
                rot.get("x", 0.0), rot.get("y", 0.0), rot.get("z", 0.0),
                vel.get("x", 0.0), vel.get("y", 0.0),
                acc.get("x", 0.0), acc.get("y", 0.0), ang.get("z", 0.0))

    p = blk(sp)
    s = blk(ss)
    vs = (ss.get("vehicle_state") or {})
    vp = (sp.get("vehicle_state") or {})
    ext = ((ss.get("bounding_box") or {}).get("extent") or {})
    dh = (s[5] - p[5] + 180.0) % 360.0 - 180.0
    return [
        f"{t:.3f}", t_sim if t_sim is not None else "", tick, stage,
        f"{p[0]:.3f}", f"{p[1]:.3f}", f"{p[2]:.3f}",
        f"{p[3]:.3f}", f"{p[4]:.3f}", f"{p[5]:.3f}",
        f"{p[6]:.3f}", f"{p[7]:.3f}", f"{v_pat:.3f}",
        f"{p[8]:.3f}", f"{p[9]:.3f}", f"{p[10]:.4f}",
        f"{vp.get('throttle', 0.0):.3f}", f"{vp.get('brake', 0.0):.3f}",
        f"{vp.get('steer', 0.0):.4f}", f"{pat.s:.3f}", f"{pat.cte:.3f}",
        f"{s[0]:.3f}", f"{s[1]:.3f}", f"{s[2]:.3f}",
        f"{s[3]:.3f}", f"{s[4]:.3f}", f"{s[5]:.3f}",
        f"{s[6]:.3f}", f"{s[7]:.3f}", f"{v_sus:.3f}",
        f"{s[8]:.3f}", f"{s[9]:.3f}", f"{s[10]:.4f}",
        f"{sus.s:.3f}", f"{sus.cte:.3f}",
        # extent 는 반치수이고 축이 (폭, 길이, 높이) 순이다. 실측 — G80 의
        # y*2=4.995 가 GetVehicleSpec 의 length 4.995 와 일치했고, x*2=2.138 은
        # width 1.91 보다 크다(사이드미러 포함). 정확한 제원은 meta.json 에 둔다.
        f"{ext.get('y', 0.0) * 2:.3f}", f"{ext.get('x', 0.0) * 2:.3f}",
        f"{ext.get('z', 0.0) * 2:.3f}",
        f"{gap:.3f}", f"{lat:.3f}", f"{math.hypot(gap, lat):.3f}",
        f"{v_sus - v_pat:.3f}", f"{dh:.3f}",
    ]


def phase_cleanup(sim: S.Sim, args) -> None:
    S.step("정리")
    if args.keep:
        S.info("--keep 이므로 차량과 시뮬레이션을 남긴다")
        return
    long = max(args.timeout, 60.0)
    mine = getattr(args, "_added_sensors", None) or []
    if mine and args.no_start:
        # 이미 돌던 세션에 붙었던 경우다. 우리가 추가한 센서만 떼어 원래 구성으로
        # 되돌린다. Simulation/Stop 을 부르는 경우에는 Ego 와 함께 사라진다.
        for v in mine:
            sim.soft(SENSOR + "RemoveSensor", v, timeout=long)
        S.info(f"이 스크립트가 붙인 센서 {len(mine)}개 제거")
    sim.soft(ACTOR + "DestroyAllActors", {"value": sim.key}, timeout=long)
    S.info(f"client_key='{sim.key}' 로 만든 액터 제거")
    if not args.no_start:
        sim.soft(SIM + "Stop", {"value": sim.key}, timeout=long)
        S.info("시뮬레이션 종료")


# ────────────────────────────────────────────────────────── 메타데이터
def write_meta(out: Path, args, route: dict, pat: Runner, sus: Runner,
               sensors: list, cam: dict, sensor_infos: list, stats: dict | None,
               ros_summary: dict | None = None) -> None:
    (out / "meta.json").write_text(json.dumps({
        "scenario": "collect_suspect",
        "jira": "S15P21A205-47",
        "generated": datetime.now().isoformat(timespec="seconds"),
        "target": args.target,
        "map": args.map,
        "vehicle_model": {"patrol": args.model, "suspect": args.suspect_model or args.model},
        "client_key": args.client_key,
        "ego_ids": {"patrol": args.patrol, "suspect": args.suspect},
        "night": args.night,
        "route": {
            "file": route.get("file"),
            "name": route["spec"]["name"],
            "waypoints": route["spec"]["waypoints"],
            "lane_width": route["lane_width"],
            "length_suspect": round(sus.path.length, 3),
            "length_patrol": round(pat.path.length, 3),
            "marks_suspect": {k: round(v, 3) for k, v in sus.marks.items() if k != "path"},
            "marks_patrol": {k: round(v, 3) for k, v in pat.marks.items() if k != "path"},
            "turn_section": [round(sus.turn_in, 3), round(sus.turn_out, 3)],
        },
        "control": {
            "rate_hz": args.rate, "sample_hz": args.sample_hz,
            "speed_kph": args.speed, "max_speed_kph": args.max_speed,
            "min_speed_kph": args.min_speed,
            "a_lat": args.a_lat, "a_lat_patrol": args.a_lat_pat,
            "a_acc": args.a_acc, "a_dec": args.a_dec,
            "gap_m": args.gap, "lc_length_m": args.lc_length,
            "patrol_lc_shift_m": args.patrol_lc_shift,
            "final_offset_m": args.final_offset,
            "lookahead": [args.ld_base, args.ld_gain, args.ld_min, args.ld_max],
            "kp_gap": args.kp_gap, "kd_gap": args.kd_gap,
            "preview_m": args.preview,
            "kp_speed": args.kp_speed, "ki_speed": args.ki_speed,
            "wheel_base": pat.spec["wheel_base"], "max_steer_rad": pat.spec["max_steer"],
        },
        # GetVehicleSpec 의 값이 정본이다. gt.csv 의 sus_bbox_* 는 bounding_box
        # 유래이고, 실측에서 폭이 사이드미러를 포함해 제원보다 0.25 m 컸다.
        "vehicle_spec": getattr(args, "_specs", {}),
        "sensors": {
            "config_file": str(args.sensor_file),
            "declared": sensors,
            "attached": sensor_infos,
            "capture_mode": args.capture,
            # ROS 모드로 둔 센서는 UDP 로 아무것도 보내지 않는다. 어느 센서를 어느
            # 전송으로 받았는지는 이 항목과 위 declared 의 commType 을 함께 봐야 한다.
            "rosbridge": ros_summary,
        },
        "result": stats,
        "units": {
            "position": "m (MGeo 로컬 = 시뮬레이터 좌표)",
            "rotation": "deg (roll, pitch, yaw) · yaw 는 atan2(dy,dx) · 좌회전이 증가",
            "velocity": "km/h (MORAI 규약. m/s 로 환산하지 말 것)",
            "acceleration": "m/s^2",
            "yaw_rate": "rad/s",
            "rel_x": "PATROL 기준 종방향 거리 (앞이 양수)",
            "rel_y": "PATROL 기준 횡방향 거리 (좌측이 양수)",
            # 두 시계의 관계를 실측했다. Simulator/GetTimestamp 는 ns 가 아니라
            # **epoch 마이크로초** 이고, UDP 캡처 헤더의 host 시각(epoch ns)과
            # 같은 시계다(첫 샘플 기준 0.035 s 차이 = 루프 시작 시차). 그래서
            # gt.csv 의 t_sim_us × 1000 으로 UDP 패킷과 직접 정렬할 수 있다.
            "t": "s (스크립트 주행 시작 기준 경과. perf_counter)",
            "t_sim_us": "us (epoch. Simulator/GetTimestamp 원본값)",
            # 수집 경로가 달라도 sensor_capture/ 한 곳에 모은다. 확장자로 구분한다.
            "sensor_capture/<타입>-<센서id>.bin":
                "UDP 원본. <uint32 payload_len><uint64 host_epoch_ns><payload> 반복",
            # rosbridge 는 UDP 캡처와 **같은 시계** 다. t_sim_us * 1000 으로 정렬한다.
            "sensor_capture/<토픽>.jsonl":
                "rosbridge. 한 줄당 {t_ns: host epoch ns, topic, msg}",
        },
    }, ensure_ascii=False, indent=1), encoding="utf-8")

    (out / "sensors.json").write_text(
        args.sensor_file.read_text(encoding="utf-8"), encoding="utf-8")
    if cam:
        (out / "camera_info.json").write_text(
            json.dumps(cam, ensure_ascii=False, indent=1), encoding="utf-8")
    (out / "route.json").write_text(json.dumps({
        "name": route["spec"]["name"],
        "map": route["spec"]["map"],
        "waypoints": route["spec"]["waypoints"],
        "spacing": sus.path.spacing,
        "suspect": {"marks": {k: round(v, 3) for k, v in sus.marks.items() if k != "path"},
                    "points": sus.path.as_list(),
                    "target_speed_mps": [round(v, 3) for v in sus.v]},
        "patrol": {"marks": {k: round(v, 3) for k, v in pat.marks.items() if k != "path"},
                   "points": pat.path.as_list(),
                   "target_speed_mps": [round(v, 3) for v in pat.v]},
    }, ensure_ascii=False), encoding="utf-8")


# ────────────────────────────────────────────────────────── 진입점
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="MORAI SIM — PATROL 관점 SUSPECT 데이터 수집 시나리오 (S15P21A205-47)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    g = p.add_argument_group("접속 대상")
    g.add_argument("--target", default="127.0.0.1:7789", help="시뮬레이터 gRPC 주소")
    g.add_argument("--map", default="R_KR_PG_KIAPI", help="맵 이름")
    g.add_argument("--model", default="2021_Hyundai_GV70_Sensor", help="PATROL 차량 모델")
    g.add_argument("--suspect-model", default="2021_Hyundai_G80",
                   help="SUSPECT 차량 모델. **GetAvailableObject 의 surround_vehicle "
                        "목록에서 골라야 한다** — GV70 계열은 ego 전용이라 스폰이 거부된다")
    g.add_argument("--client-key", default="eagleeye-47",
                   help="이 스크립트가 만든 액터를 구분하는 키. 팀원과 겹치지 않게 둘 것")
    g.add_argument("--patrol", default="0", help="PATROL(순찰차) ID")
    g.add_argument("--suspect", default="1", help="SUSPECT(대상 차량) ID")

    g = p.add_argument_group("경로")
    g.add_argument("--route", type=Path, default=HERE / "routes" / "kiapi_lc_left.json",
                   help="기준선 파일. 없으면 --mgeo-dir 에서 생성한다")
    g.add_argument("--mgeo-dir", type=Path, default=M.DEFAULT_MGEO,
                   help="MGeoData 디렉터리 (경로 파일이 없을 때만 필요)")
    g.add_argument("--patrol-pos", type=S.triple, default=None,
                   metavar="X,Y,Z", help="PATROL 스폰 위치(m). 생략하면 경로 파일의 값")
    g.add_argument("--patrol-rot", type=S.triple, default=None,
                   metavar="ROLL,PITCH,YAW", help="PATROL 스폰 자세(deg)")
    g.add_argument("--gap", type=float, default=10.0,
                   help="SUSPECT 선행 간격(m). 스폰 간격이자 유지 목표다")
    g.add_argument("--lc-length", type=float, default=40.0,
                   help="차선변경 램프 길이(m). 55 km/h 에서 40 m 면 약 2.6초")
    g.add_argument("--patrol-lc-shift", type=float, default=35.0,
                   help="PATROL 이 SUSPECT 보다 늦게 변경할 거리(m). "
                        "55 km/h 에서 35 m 면 약 2.3초 뒤다")
    g.add_argument("--final-offset", type=float, default=0.0,
                   help="좌회전 이후 구간 횡오프셋(m). 지정 정차점은 대향 차선 "
                        "중심선 위이므로, 진출 차선으로 달리려면 -3.17")

    g = p.add_argument_group("주행")
    g.add_argument("--speed", type=float, default=42.0,
                   help="직진 목표 속도(km/h). 링크 제한은 60 이다")
    g.add_argument("--max-speed", type=float, default=80.0, help="PATROL 속도 상한(km/h)")
    g.add_argument("--preview", type=float, default=None,
                   help="PATROL 앞먹임 예견거리(m). 이 거리 안의 기준 속도 최솟값을 "
                        "목표로 삼아 코너·정차 감속을 미리 시작한다. "
                        "기본값은 --gap 과 같다(선행차가 있는 거리)")
    g.add_argument("--min-speed", type=float, default=15.0,
                   help="곡률 감속의 하한(km/h). 코너에서 기어가는 것을 막는다")
    g.add_argument("--a-lat-pat", type=float, default=None,
                   help="PATROL 상한 프로파일의 횡가속(m/s^2). 기본값은 "
                        "--a-lat 의 1.4배 — 코너 탈출에서 벌어지는 간격을 줄인다")
    g.add_argument("--a-lat", type=float, default=3.0, help="허용 횡가속(m/s²)")
    g.add_argument("--a-acc", type=float, default=2.5, help="프로파일 가속 한계(m/s²)")
    g.add_argument("--a-dec", type=float, default=3.5, help="프로파일 감속 한계(m/s²)")
    g.add_argument("--rate", type=float, default=20.0, help="제어 주기(Hz)")
    g.add_argument("--ld-base", type=float, default=4.0, help="look-ahead 기본값(m)")
    g.add_argument("--ld-gain", type=float, default=0.55, help="look-ahead 속도 계수(s)")
    g.add_argument("--ld-min", type=float, default=5.0, help="look-ahead 하한(m)")
    g.add_argument("--ld-max", type=float, default=18.0, help="look-ahead 상한(m)")
    g.add_argument("--kp-gap", type=float, default=0.30,
                   help="간격 오차(m) → 속도 게인(1/s). 목표 간격이 10 m 라 "
                        "follow_drunk 의 0.06(목표 40 m)보다 크게 잡는다. 수렴 "
                        "시상수가 1/kp 라 0.12 는 8초로 너무 느렸다 — 좌회전에서 "
                        "벌어진 간격이 정차까지 남았다. 키우면 진동이 커진다")
    g.add_argument("--kd-gap", type=float, default=0.8,
                   help="접근 속도(km/h) → 속도 게인. 벌어진 간격을 좁힐 때 "
                        "과하게 붙는 것을 막는 감쇠항이다")
    g.add_argument("--kp-speed", type=float, default=0.25, help="속도 오차(m/s) → throttle")
    g.add_argument("--ki-speed", type=float, default=0.08, help="속도 오차 적분 게인")
    g.add_argument("--track-window", type=float, default=30.0,
                   help="경로 투영 탐색 창(m). 경로가 스스로 근접할 때 s 가 뒤로 "
                        "점프하는 것을 막는다")
    g.add_argument("--stop-tol", type=float, default=1.5, help="정차점 도달 허용 오차(m)")
    g.add_argument("--stop-hold", type=float, default=3.0,
                   help="두 대가 정차한 뒤 유지 시간(초)")
    g.add_argument("--stop-approach", type=float, default=8.0,
                   help="선행차가 멈춘 뒤 순찰차가 목표 간격까지 붙는 데 허용할 "
                        "시간(초). 넘기면 그대로 종료한다")
    g.add_argument("--stop-gap-tol", type=float, default=2.5,
                   help="정차 완료로 볼 간격 오차(m). 순찰차가 목표 간격 +이 값 "
                        "안에 들어와 멈추면 시나리오를 끝낸다")
    g.add_argument("--max-duration", type=float, default=120.0, help="안전 상한(초)")

    g = p.add_argument_group("센서 · 수집")
    g.add_argument("--sensor-file", type=Path,
                   default=HERE / "sensors" / "sensor_revise.json",
                   help="센서 구성 JSON (MORAI GUI 내보내기 형식)")
    g.add_argument("--sensor-setting-name", default="",
                   help="Simulation/Start 의 sensor_setting_filename. 시뮬레이터가 "
                        "인식하는 센서 구성 파일 이름을 넣으면 해상도·포트까지 그대로 적용된다")
    g.add_argument("--load-sensor-file", default="",
                   help="Sensor/LoadSensorFile 로 불러올 구성 파일 이름")
    g.add_argument("--sample-hz", type=float, default=5.0, help="데이터 추출 주기(Hz)")
    g.add_argument("--capture", default="udp",
                   choices=["udp", "save", "both", "none"],
                   help="센서 원본 수집 방식. udp=센서 UDP 포트 원본 덤프(실측에서 "
                        "카메라·LiDAR·GPS·IMU 수신 확인), save=SaveSensorData(실측에서 "
                        "카메라 PNG 만 생성), both=둘 다, none=gt.csv 만")
    g.add_argument("--save-hz", type=float, default=1.0,
                   help="SaveSensorData 호출 주기(Hz). **수집 주기와 따로 둔다** — "
                        "이 호출이 gRPC 를 붙잡아 제어 루프를 굶긴다(아래 경고)")
    g.add_argument("--max-cte", type=float, default=5.0,
                   help="경로 횡편차가 이 값을 넘으면 중단한다(m). 도로를 벗어난 "
                        "주행으로 데이터를 만들지 않기 위한 것이다")
    g.add_argument("--save-deadline", type=float, default=0.4,
                   help="SaveSensorData 데드라인(초). 이 RPC 는 응답하지 않으므로 "
                        "짧게 끊는다 — 0.3초로도 파일은 온전히 나온다")
    g.add_argument("--udp-bind", default="0.0.0.0", help="--capture udp 의 바인드 주소")
    # rosbridge 는 --capture 와 독립이다. 센서를 ROS 모드로 두면 그 센서는 UDP 로
    # 아무것도 보내지 않으므로, 레이더만 ROS 로 두고 나머지 넷은 --capture udp 로
    # 받는 조합이 정상 운용이다. 실측 근거는 rosbridge_capture.py 머리말에 있다.
    g.add_argument("--rosbridge-port", type=int, default=9090,
                   help="MORAI 의 ROS(rosbridge) 출력을 받을 포트. 센서 Network "
                        "Setting 의 ROS Bridge Port 와 맞출 것. **MORAI 가 접속하는 "
                        "쪽이고 우리가 서버다.** 레이더를 안 받으려면 0 을 줄 것")
    g.add_argument("--rosbridge-bind", default="0.0.0.0", help="rosbridge 바인드 주소")
    # `action="append"` 는 기본값 리스트에 **덧붙는다**. 그래서 nargs 를 쓴다 —
    # 이쪽은 준 값이 기본값을 대체하고, 도움말에도 기본값이 그대로 보인다.
    g.add_argument("--rosbridge-topic", nargs="+", default=["/radar"],
                   metavar="TOPIC",
                   help="받을 토픽. 여러 개를 이어서 줄 수 있다. "
                        "'-' 하나만 주면 필터 없이 오는 것을 전부 받는다")
    g.add_argument("--rosbridge-wait", type=float, default=60.0,
                   help="센서 부착 뒤 Connect 를 누를 시간(초). 이 시간 안에 "
                        "--rosbridge-topic 이 광고되면 바로 주행을 시작한다. "
                        "0 이면 기다리지 않는다")

    g = p.add_argument_group("동작 방식")
    g.add_argument("--night", action="store_true", help="야간(22시) 조건으로 설정")
    g.add_argument("--dry-run", action="store_true",
                   help="시뮬레이터에 붙지 않고 경로·속도 프로파일만 확인한다")
    g.add_argument("--no-verify", action="store_true",
                   help="주행 전 ControlVehicle 반응 확인을 건너뛴다")
    g.add_argument("--verify-timeout", type=float, default=8.0,
                   help="ControlVehicle 반응을 지켜보는 시간(초)")
    g.add_argument("--no-start", action="store_true", help="이미 실행 중인 시뮬에 붙는다")
    g.add_argument("--no-reset", action="store_true",
                   help="시작 전 DestroyAllActors(client_key) 를 건너뛴다")
    g.add_argument("--spawn-clear", type=float, default=5.0,
                   help="SUSPECT 스폰 지점에서 이 거리 안의 액터를 치운다(m)")
    g.add_argument("--keep", action="store_true", help="종료 시 차량·시뮬을 정리하지 않는다")
    g.add_argument("--no-log", action="store_true", help="기록을 남기지 않는다")
    g.add_argument("--out", type=Path, default=None, help="기록 디렉터리 (기본 runs/<시각>-collect)")
    g.add_argument("--timeout", type=float, default=30.0, help="기본 RPC 타임아웃(초)")
    g.add_argument("--connect-timeout", type=float, default=180.0,
                   help="시뮬레이터가 gRPC 에 응답하기 시작할 때까지(초)")
    g.add_argument("--start-timeout", type=float, default=600.0,
                   help="맵 로딩과 PATROL 등장을 기다리는 시간(초)")
    return p


def prepare_route(args) -> dict:
    """경로 파일을 읽거나, 없으면 MGeo 에서 만들어 저장한다."""
    if args.route.exists():
        route = M.load_route(args.route)
        S.info(f"경로 파일 {args.route.name} — 우측 {route['right'].length:.1f} m · "
               f"좌측 {route['left'].length:.1f} m")
    else:
        S.warn(f"{args.route} 가 없다. MGeo 에서 생성한다")
        route = M.build_route(args.mgeo_dir, M.KIAPI_LC_LEFT)
        M.dump_route(route, args.route, args.mgeo_dir)
        route["file"] = str(args.route)
        S.info(f"생성 후 저장 : {args.route}")
    if route["spec"]["map"] != args.map:
        S.warn(f"경로 파일의 맵({route['spec']['map']})과 --map({args.map})이 다르다")
    return route


def main() -> int:
    args = build_parser().parse_args()
    spacing = 0.5
    if args.a_lat_pat is None:
        args.a_lat_pat = args.a_lat * 1.4
    if args.preview is None:
        # 예견거리의 기준은 '선행차가 얼마나 앞에 있는가' 다 = 목표 간격.
        args.preview = args.gap
    # 레이더는 이 빌드에서 ROS 로만 오므로(README 의 rosbridge 절) 기본으로 받는다.
    # `-` 하나만 준 경우는 필터를 아예 끄겠다는 뜻으로 본다.
    if args.rosbridge_topic == ["-"]:
        args.rosbridge_topic = []

    print(f"대상 {args.target} · 맵 {args.map} · client_key '{args.client_key}'")
    S.step("경로 준비")
    route = prepare_route(args)
    drive_sus = M.splice_lane_change(route, 0.0, args.lc_length, args.final_offset, spacing)
    drive_pat = M.splice_lane_change(route, args.patrol_lc_shift, args.lc_length,
                                     args.final_offset, spacing)
    S.info(f"SUSPECT 경로 {drive_sus['path'].length:.1f} m · "
           f"PATROL 경로 {drive_pat['path'].length:.1f} m")

    sensors, cam = load_sensor_config(args.sensor_file)
    S.info(f"센서 구성 {args.sensor_file.name} — "
           + ", ".join(s["type"].replace("SENSOR_TYPE_", "") for s in sensors))
    if cam:
        S.info(f"카메라 {cam['width']}×{cam['height']} · FOV {cam['fov_deg']:.0f}° · "
               f"f {cam['focal_length_px']:.0f} px")

    if args.dry_run:
        spec = {"wheel_base": 2.875, "max_steer": 0.6}
        sus = Runner(args.suspect, "SUSPECT", drive_sus, args, spec)
        pat = Runner(args.patrol, "PATROL", drive_pat, args, spec,
                     vmax_kph=args.max_speed)
        S.step("점검 (--dry-run · 시뮬레이터에 붙지 않는다)")
        for r, name in ((sus, "SUSPECT"), (pat, "PATROL")):
            S.info(f"{name}: 차선변경 {r.marks['s_lc_start']:.1f}→{r.marks['s_lc_end']:.1f} m · "
                   f"좌회전 {r.turn_in:.1f}~{r.turn_out:.1f} m · 정차 {r.path.length:.1f} m")
            S.info(f"        예상 소요 {M.profile_duration(r.path, r.v_launch):.1f} s · "
                   f"코너 최저 {min(r.v_launch[10:-10]) * 3.6:.1f} km/h · "
                   f"최대 곡률 {max(r.path.curvature):.4f} /m")
        print()
        print(M.preview(route, drive_sus))
        return 0

    out = None
    if not args.no_log:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        out = args.out or (BASE / "runs" / f"{stamp}-collect")
    cap_dir = (out / "sensor_capture") if out else None
    if cap_dir and args.capture != "none":
        cap_dir.mkdir(parents=True, exist_ok=True)

    sim = S.Sim(args.target, args.client_key, args.timeout)
    rec = Recorder(out)
    udp = saver = ros = None
    # rosbridge 는 **가장 먼저** 띄운다. MORAI 는 소켓이 한 번 죽으면 스스로
    # 재접속하지 않는다(실측 10분간 0회 — rosbridge_capture.py 머리말). 주행이
    # 시작된 뒤에 띄우면 앞부분이 통째로 비므로, 센서 부착·검증·스폰 단계가
    # 사용자가 Disconnect → Connect 를 누를 시간을 벌어 주도록 여기서 띄운다.
    if cap_dir and args.rosbridge_port:
        ros = RB.RosBridgeCapture(cap_dir, args.rosbridge_port,
                                  args.rosbridge_bind, args.rosbridge_topic)
        if ros.srv is None:
            for e in ros.errors:
                S.warn(e)
            ros = None
        else:
            S.info(f"rosbridge 수집 {args.rosbridge_bind}:{args.rosbridge_port} "
                   f"→ {cap_dir}")
            S.info("  센서 브리지 Connect 는 센서 부착이 끝난 뒤에 안내한다 "
                   "(Simulation/Start 가 센서를 다시 만들어 그 전 것은 무효다)")
    dirty = False
    stats = None
    code = 0
    pat = sus = None
    sensor_infos: list = []
    try:
        phase_probe(sim, args)
        if not args.no_reset:
            # 앞 실행을 --keep 으로 끝냈거나 중간에 죽었으면 우리 키로 만든 액터가
            # 남아 있다. 그대로 두면 스폰이 막히므로 먼저 지운다.
            sim.soft(ACTOR + "DestroyAllActors", {"value": sim.key},
                     timeout=max(args.timeout, 30.0))
        if not args.no_start:
            phase_start(sim, args, route)
            dirty = True
        # 센서는 PATROL 이 실제로 존재한 뒤에 붙인다. 스폰 전에 AddSensor 를 보내면
        # 대상 액터가 없어 조용히 실패한다.
        phase_spawn(sim, args, drive_sus)
        dirty = True
        sensor_infos = phase_sensors(sim, args, sensors)
        phase_setup(sim, args)

        spec = S.vehicle_spec(sim, args.patrol)
        S.info(f"차량 제원 — 축거 {spec['wheel_base']:.3f} m · "
               f"최대조향 {math.degrees(spec['max_steer']):.1f}°")
        args._specs = {
            "patrol": sim.soft(ACTOR + "GetVehicleSpec", sim.actor(args.patrol)),
            "suspect": sim.soft(ACTOR + "GetVehicleSpec", sim.actor(args.suspect)),
        }
        sus_spec = args._specs.get("suspect") or {}
        if sus_spec:
            S.info(f"SUSPECT 제원 — 길이 {sus_spec.get('length', 0):.3f} m · "
                   f"폭 {sus_spec.get('width', 0):.3f} m · "
                   f"높이 {sus_spec.get('height', 0):.3f} m")
        sus = Runner(args.suspect, "SUSPECT", drive_sus, args, spec)
        pat = Runner(args.patrol, "PATROL", drive_pat, args, spec,
                     vmax_kph=args.max_speed)

        if not args.no_verify:
            phase_verify(sim, args)

        states = sim.states()
        for r, vid in ((pat, args.patrol), (sus, args.suspect)):
            st = states.get(vid)
            if st:
                r.init_s(*S.xy_of(st))
        S.info(f"초기 호길이 — PATROL s={pat.s:.2f} m · SUSPECT s={sus.s:.2f} m")

        # 센서 브리지 Connect 는 **여기서** 안내한다. Simulation/Start 와 센서
        # 부착이 모두 끝난 시점이라, 이제 누른 Connect 는 주행 끝까지 유지된다.
        if ros:
            want = args.rosbridge_topic or ["<모든 토픽>"]
            S.step("rosbridge 센서 브리지 연결")
            S.warn(f"MORAI Sensor Properties 에서 해당 센서의 "
                   f"Disconnect → Connect 를 지금 누를 것 — 기다리는 토픽 "
                   f"{', '.join(want)}")
            S.info("  차량 단위 브리지(/ego_1/*)는 스스로 붙지만 센서 단위는 "
                   "붙지 않는다. 이 한 번의 조작이 필요하다")
            if args.rosbridge_wait > 0:
                deadline = time.time() + args.rosbridge_wait
                target = set(args.rosbridge_topic or [])
                while time.time() < deadline:
                    seen = set(ros.advertised)
                    if (target and target <= seen) or (not target and ros.counts):
                        break
                    time.sleep(0.5)
                got = sorted(ros.advertised)
                if (target and target <= set(got)) or (not target and ros.counts):
                    S.info(f"  연결됨 — 광고된 토픽 {', '.join(got)}")
                else:
                    S.warn(f"{args.rosbridge_wait:.0f}초 안에 오지 않았다. "
                           f"광고된 토픽: {', '.join(got) or '(없음)'} — "
                           f"주행은 그대로 진행한다")

        if args.capture in ("udp", "both") and cap_dir:
            udp = UdpCapture(sensors, cap_dir, args.udp_bind)
            S.info(f"UDP 원본 수집 {len(udp.threads)}개 포트 → {cap_dir}")
            for e in udp.errors:
                S.warn(e)
        if args.capture in ("save", "both") and cap_dir:
            # 실측 — MORAI 의 gRPC 는 요청을 직렬화한다. SaveSensorData 가 한 번에
            # 0.4초를 붙잡으면 제어 루프가 20 Hz → 9 Hz 로 떨어지고, 추종이 무너져
            # 횡편차가 55 m 까지 벌어졌다. 저장이 필요하면 --save-hz 를 낮게 둘 것.
            S.warn("--capture save 는 gRPC 를 붙잡아 제어 루프를 굶긴다. "
                   f"--save-hz {args.save_hz:.1f} 로 제한하지만, 추종 품질이 "
                   f"떨어지면 --capture udp 로 돌릴 것")
            saver = SaveWorker(args.target, args.client_key, cap_dir,
                               args.save_deadline)
            S.info(f"SaveSensorData 수집 (데드라인 {args.save_deadline:.1f}s) "
                   f"→ {cap_dir}  (MORAI 가 CAMERA_4/ 하위를 직접 만든다)")

        stats = phase_run(sim, args, rec, pat, sus, sensor_infos, saver)
    except KeyboardInterrupt:
        print("\n    중단 요청됨")
    except SimError as exc:
        print(f"\n실패: {exc}", file=sys.stderr)
        code = 1
    finally:
        if udp:
            udp.close()
            for tag, n in sorted(udp.counts.items()):
                S.info(f"UDP {tag}: {n} 패킷")
            for tag, n in sorted(udp.counts.items()):
                if n:
                    continue
                # 그 센서를 rosbridge 로 받았다면 UDP 0 은 당연한 결과다.
                # 파일을 아예 만들지 않으므로, 왜 없는지를 여기서 말해 준다.
                S.warn(f"UDP {tag} 는 0 패킷이라 {tag}.bin 을 만들지 않았다 — "
                       + ("이 센서를 ROS 로 받고 있어서다(정상)"
                          if (ros and ros.counts) else
                          "센서가 UDP 모드가 아니거나 그 전송이 죽어 있어서다"))
        ros_summary = None
        if ros:
            ros.close()
            ros_summary = ros.summary()
            if ros_summary["counts"]:
                for t, n in sorted(ros_summary["counts"].items()):
                    S.info(f"rosbridge {t}: {n} 프레임 · {ros.rate(t):.2f} Hz · "
                           f"{ros_summary['advertised'].get(t) or '타입 미광고'}")
            elif ros_summary["skipped"]:
                S.warn(f"rosbridge 수신 0건 — --rosbridge-topic 필터가 원인이다. "
                       f"실제로 온 것: " + " · ".join(
                           f"{t} {n}건" for t, n in
                           sorted(ros_summary["skipped"].items(),
                                  key=lambda kv: -kv[1])))
            elif ros_summary["advertised"]:
                S.warn(f"rosbridge 수신 0건 (접속 {ros_summary['connections']}건). "
                       f"광고된 토픽은 " + ", ".join(sorted(ros_summary["advertised"]))
                       + " 뿐이다")
                S.info("  /ego_1/* 만 보이면 차량 단위 브리지다. 센서 단위는 "
                       "별개이고 스스로 붙지 않는다 — 센서 부착 뒤에 "
                       "Disconnect → Connect 를 눌러야 한다(--rosbridge-wait)")
            else:
                S.warn(f"rosbridge 수신 0건 (접속 {ros_summary['connections']}건) — "
                       f"센서 Network Setting 이 ROS 인지 · ROS Bridge Port 가 "
                       f"{args.rosbridge_port} 인지 · Connect 상태인지 확인할 것")
            for e in ros_summary["errors"]:
                S.warn(e)
        if saver:
            saver.close()
            stats = stats or {}
            stats["saved_files"] = saver.files()
            S.info(f"SaveSensorData {saver.sent}회 요청 · 파일 {saver.files()}개"
                   + (f" · 큐 넘침 {saver.dropped}회" if saver.dropped else ""))
        rec.close()
        if out and pat and sus:
            try:
                write_meta(out, args, route, pat, sus, sensors, cam, sensor_infos,
                           stats, ros_summary)
                M.dump_mgeo_subset(args.mgeo_dir, route["spec"], out / "mgeo")
            except Exception as exc:
                S.warn(f"메타데이터 기록 중 오류: {exc}")
        try:
            if dirty:
                phase_cleanup(sim, args)
        except Exception as exc:                       # 정리 실패로 종료 코드를 바꾸지 않는다
            S.warn(f"정리 중 오류: {exc}")
        sim.close()

    if out:
        print(f"\n기록 : {out}")
        print(f"  gt.csv {rec.rows}행 · events.jsonl {len(rec.events)}건")
        if stats:
            print(f"  소요 {stats['duration']:.1f}s · 샘플 {stats['samples']}개 · "
                  f"센서저장 {stats['saved']}회")
            print(f"  최대 횡편차 {stats['max_cte']:.2f} m · "
                  f"최대 간격오차 {stats['max_gap_err']:.1f} m")
            if stats.get("slow_ticks"):
                print(f"  ! 목표 주기를 놓친 틱 {stats['slow_ticks']}회 — "
                      f"추종 품질이 떨어졌을 수 있다")
    return code


if __name__ == "__main__":
    sys.exit(main())
