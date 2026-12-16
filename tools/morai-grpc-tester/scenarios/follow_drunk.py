#!/usr/bin/env python3
"""Ego 2대 추종 시나리오 — 시작부터 정리까지 한 번에 실행한다.

    python scenarios/follow_drunk.py --target 127.0.0.1:7789

  Ego-0 (순찰차)      : Ego-1 을 목표 간격으로 추종. 카메라 부착.
  Ego-1 (이상주행 차량): 시드 고정 음주 거동 모델로 사행 + 급감속 재현.

같은 폴더의 테스터가 쓰는 client.py / catalog.py 를 그대로 재사용하므로
추가 의존성이 없다. Ctrl+C 로 끊어도 스폰한 차량과 시뮬레이션을 정리한다.

거동 모델 파라미터(반응 지연 · 과보정 게인 · 드리프트)는 실측 없이 정한
1차값이다. 첫 실행 후 --severity 별로 조정하는 것을 전제로 한다.
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import random
import sys
import time
from datetime import datetime
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))

import catalog as catalog_mod  # noqa: E402
import client as client_mod  # noqa: E402

for _stream in (sys.stdout, sys.stderr):          # 윈도우 콘솔에서 한글이 깨지지 않게
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8", errors="replace")

DESC = BASE / "descriptors" / "morai.desc"

ACTOR = "morai_sim_api.actor.Actor/"
SIM = "morai_sim_api.simulation.Simulation/"
SIMULATOR = "morai_sim_api.simualtor.Simulator/"   # MORAI 원본 오타 그대로다
SENSOR = "morai_sim_api.sensor.Sensor/"


class SimError(RuntimeError):
    pass


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def triple(text: str) -> tuple[float, float, float]:
    """'a,b,c' 를 세 실수로. 빈 문자열은 (0,0,0) — 맵 기본 시작점을 뜻한다."""
    if not (text or "").strip():
        return (0.0, 0.0, 0.0)
    parts = [p for p in text.replace("(", " ").replace(")", " ").replace(",", " ").split() if p]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError(f"'x,y,z' 형식이어야 한다: {text!r}")
    try:
        return tuple(float(p) for p in parts)          # type: ignore[return-value]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"숫자가 아니다: {text!r}") from exc


def vec3(t: tuple[float, float, float]) -> dict:
    """Transform 의 location/rotation 필드 형태로. rotation 은 (roll, pitch, yaw) 순이다."""
    return {"x": t[0], "y": t[1], "z": t[2]}


# ────────────────────────────────────────────────────────── 거동 모델
class DrunkModel:
    """반응 지연 + 과보정 + 저주파 드리프트. 출력은 차로 중심 대비 횡편차(m).

    §3.10-(3): 깨끗한 사인파를 쓰지 않는다. 흔들림 자체가 아니라 '늦게 알아채고
    과하게 되돌리는' 지연 피드백이 만드는 리밋 사이클이 거동의 본질이다.
    severity 0 은 정상 주행이므로 같은 생성기로 오탐 검증용 궤적도 만든다.

    아래 값으로 180초를 돌렸을 때의 횡편차 (최대 / rms):
        severity 0  0.14 / 0.05 m      2  0.68 / 0.25 m
        severity 1  0.41 / 0.15 m      3  1.20 / 0.41 m
    사행 주기는 8~9초대이고 포화 구간이 없다. max_offset 은 동작점이 아니라
    안전 한계로만 걸리게 두었다 — 클리핑되면 사각파가 되어 §3.10-(3)-a 의
    '주파수 분석 한 번에 탐지되는 궤적' 문제가 그대로 재발한다.
    """

    def __init__(self, severity: int, seed: int, rate: float):
        s = clamp(severity, 0, 3)
        self.rng = random.Random(seed)
        self.dt = 1.0 / rate
        self.reaction_delay = 0.4 + 0.35 * s          # s  — 차로 이탈 인지 지연
        self.gain = 0.35 + 0.15 * s                   #    — 과보정 게인
        self.sigma = 0.012 + 0.030 * s                # m  — 드리프트 잡음
        self.max_offset = 0.35 + 0.55 * s             # m  — 편차 한계(안전 클램프)
        self.brake_rate = 0.030 * s                   # 회/초 — 이유 없는 급감속
        self.damping = 1.6
        self.max_rate = 1.2                           # m/s — 횡속도 포화

        depth = max(1, int(round(self.reaction_delay * rate)))
        self.buf = collections.deque([0.0] * depth, maxlen=depth)
        self.offset = 0.0
        self.lat_v = 0.0
        self.drift = 0.0

    def step(self) -> float:
        delayed = self.buf[0]                          # reaction_delay 초 전의 편차
        self.buf.append(self.offset)

        steer = -self.gain * delayed                   # 늦게, 과하게 되돌린다
        self.drift = 0.92 * self.drift + self.rng.gauss(0.0, self.sigma)
        self.lat_v = clamp(
            self.lat_v + (steer - self.damping * self.lat_v) * self.dt,
            -self.max_rate, self.max_rate,
        )
        self.offset = clamp(
            self.offset + (self.lat_v + self.drift) * self.dt,
            -self.max_offset, self.max_offset,
        )
        return self.offset

    def brake_event(self) -> bool:
        return self.rng.random() < self.brake_rate * self.dt


# ────────────────────────────────────────────────────────── gRPC 래퍼
class SpeedLoop:
    """목표 속도(km/h) → throttle / brake.

    이 시뮬레이터 빌드는 ``LONG_CMD_TYPE_SPEED`` 와 ``ACCELERATION`` 을 무시하고
    ``THROTTLE`` 만 받는다(scenarios/README.md 참고). 그래서 속도 제어를 이쪽에서
    닫아 준다. 오차는 m/s 로 다루고, 포화 중에는 적분을 멈춰 와인드업을 막는다.
    """

    def __init__(self, rate: float, kp: float, ki: float):
        self.dt = 1.0 / rate
        self.kp, self.ki = kp, ki
        self.integral = 0.0

    def step(self, target_kph: float, current_kph: float) -> dict:
        if target_kph <= 0.1:                       # 정지 요구
            self.integral = 0.0
            # 굴러가고 있을 때만 세게 잡는다. 이미 멈춘 차에 brake 1.0 을 계속
            # 밀어 넣으면 브레이크등이 켜진 채로 남는다.
            return {"throttle": 0.0, "brake": 0.6 if current_kph > 1.0 else 0.0}
        err = (target_kph - current_kph) / 3.6      # m/s
        if abs(self.kp * err + self.ki * self.integral) < 1.0:
            self.integral += err * self.dt
        u = clamp(self.kp * err + self.ki * self.integral, -1.0, 1.0)
        if u >= 0.0:
            return {"throttle": round(u, 3), "brake": 0.0}
        return {"throttle": 0.0, "brake": round(-u, 3)}


def long_cmd(args, loop: SpeedLoop, target_kph: float, current_kph: float) -> dict:
    """ControlVehicle 의 종방향 부분. 기본은 THROTTLE 폐루프다."""
    if args.long_cmd == "speed":
        return {"long_cmd_type": "LONG_CMD_TYPE_SPEED", "velocity": round(target_kph, 2)}
    if args.long_cmd == "accel":
        return {"long_cmd_type": "LONG_CMD_TYPE_ACCELERATION",
                "acceleration": round(clamp((target_kph - current_kph) / 3.6, -3.0, 3.0), 3)}
    return {"long_cmd_type": "LONG_CMD_TYPE_THROTTLE",
            **loop.step(target_kph, current_kph)}


class Sim:
    def __init__(self, target: str, client_key: str, timeout: float):
        self.cat = catalog_mod.load_descriptor_set(DESC)
        self.conn = client_mod.Connection()
        self.target = target
        self.key = client_key
        self.timeout = timeout

    def call(self, method: str, payload: dict | None = None, timeout: float | None = None) -> dict:
        out = client_mod.invoke(
            self.conn, self.cat, self.target, method, payload or {},
            timeout=timeout or self.timeout,
        )
        if not out.get("ok"):
            raise SimError(f"{method} [{out.get('code')}] {out.get('error')}")
        res = out["responses"][0]
        status = res.get("status")
        if status is not None and status != "STATUS_CODE_SUCCESS":
            why = res.get("description") or res.get("custom_message") or status
            raise SimError(f"{method} 거부됨: {why}")
        return res

    def soft(self, method: str, payload: dict | None = None, timeout: float | None = None):
        """실패해도 시나리오를 중단시키지 않는 호출."""
        try:
            return self.call(method, payload, timeout)
        except SimError as exc:
            warn(str(exc))
            return None

    def actor(self, vid: str) -> dict:
        return {"id": {"value": vid}, "object_type": "OBJECT_TYPE_VEHICLE",
                "client_key": self.key}

    def states(self, timeout: float | None = None) -> dict:
        res = self.call(ACTOR + "GetAllActorsState",
                        {"client_key": self.key, "vehicle": True}, timeout)
        return {s["actor_info"]["id"]["value"]: s for s in res.get("states") or []}

    def close(self):
        self.conn.close()


# ────────────────────────────────────────────────────────── 출력
STEP = 0


def step(msg: str) -> None:
    global STEP
    STEP += 1
    print(f"\n[{STEP}] {msg}", flush=True)


def info(msg: str) -> None:
    print(f"    {msg}", flush=True)


def warn(msg: str) -> None:
    print(f"    ! {msg}", flush=True)


# ────────────────────────────────────────────────────────── 기하
def relative(ego: dict, other: dict) -> tuple[float, float]:
    """ego 기준 (종방향 거리, 횡방향 편차) — 둘 다 m. 좌측이 양수다."""
    a, b = ego["transform"], other["transform"]
    dx = b["location"]["x"] - a["location"]["x"]
    dy = b["location"]["y"] - a["location"]["y"]
    yaw = math.radians(a["rotation"]["z"])
    return (dx * math.cos(yaw) + dy * math.sin(yaw),
            -dx * math.sin(yaw) + dy * math.cos(yaw))


def speed_kph(state: dict) -> float:
    """차량 속력(km/h).

    MORAI 의 ``ActorState.velocity`` / ``global_velocity`` 는 **이미 km/h** 다.
    m/s 로 보고 3.6 을 곱하면 실제보다 3.6배 크게 읽혀, 속도 폐루프가 목표의
    1/3.6 에서 수렴해 버린다(40 km/h 를 시키면 11 km/h 로 달린다). 기록된 주행
    로그에서 총이동거리/총시간으로 검증한 값이다 — 실측 비율 3.59~3.61.
    """
    v = state.get("global_velocity") or state.get("velocity") or {}
    return math.hypot(v.get("x", 0.0), v.get("y", 0.0))


# ────────────────────────────────────────────────────────── 단계별 진행
def wait_ready(sim: Sim, limit: float) -> str:
    """시뮬레이터가 gRPC 에 응답하기 시작할 때까지 기다린다.

    부팅 중에는 포트가 아직 안 열렸거나(채널 실패) 열려도 응답이 늦다
    (DEADLINE_EXCEEDED). 둘 다 '아직 준비 중' 으로 보고 계속 두드린다.
    """
    deadline = time.time() + limit
    last = ""
    while True:
        left = deadline - time.time()
        if left <= 0:
            raise SimError(
                f"{sim.target} 이 {limit:.0f}초 안에 응답하지 않았다. "
                f"시뮬레이터 실행 여부와 방화벽(TCP)을 확인하거나 --connect-timeout 을 늘릴 것. {last}")
        try:
            if sim.conn.ping(sim.target, timeout=min(10.0, left)):
                return sim.call(SIMULATOR + "GetSimulatorVersion",
                                timeout=min(20.0, max(5.0, left))).get("value") or "?"
            last = "채널 열기 실패"
        except SimError as exc:
            last = str(exc)
        waiting(deadline - time.time(), limit, "시뮬레이터 응답 대기")
        time.sleep(2.0)


def waiting(left: float, limit: float, what: str) -> None:
    print(f"\r    {what}… {limit - max(left, 0):.0f}s / {limit:.0f}s   ", end="", flush=True)


def phase_probe(sim: Sim, args) -> str:
    step("연결 확인 · 맵과 차량 모델 조회")
    version = wait_ready(sim, args.connect_timeout)
    print("\r" + " " * 60, end="\r")
    info(f"시뮬레이터 버전 : {version}")

    maps = sim.call(SIMULATOR + "GetAvailableMaps").get("values") or []
    if args.map not in maps:
        warn(f"'{args.map}' 가 맵 목록에 없다. 그대로 시도한다. 사용 가능: {', '.join(maps[:8])}")
    else:
        info(f"맵 : {args.map}")

    model = args.model
    if not model:
        avail = sim.call(SIMULATOR + "GetAvailableObject", {"vehicle": True})
        cands = (avail.get("ego_vehicle") or []) + (avail.get("surround_vehicle") or [])
        if not cands:
            raise SimError("차량 모델 목록이 비어 있다. --model 로 직접 지정할 것")
        model = cands[0]
    info(f"차량 모델 : {model}")
    return model


def phase_start(sim: Sim, args, model: str) -> None:
    step(f"시뮬레이션 시작 — Ego-0(순찰차) 생성  [{args.map}]")
    px, py, pz = args.ego0_pos
    ro, pi, ya = args.ego0_rot
    if any(args.ego0_pos):
        info(f"스폰 위치 ({px:.2f}, {py:.2f}, {pz:.2f})  "
             f"자세 roll {ro:+.3f}° pitch {pi:+.3f}° yaw {ya:.3f}°")
    else:
        info("스폰 위치 : 맵 기본 시작점")
    info(f"맵 로딩은 오래 걸린다. 최대 {args.start_timeout:.0f}초까지 기다린다.")
    try:
        sim.call(SIM + "Start", {
            "map_and_vehicle": {"map_name": args.map, "ego_vehicle_model": model},
            "ego_setting": {"ego_id": args.ego0, "label": "PATROL", "client_key": sim.key},
            "ego_transform": {"location": vec3(args.ego0_pos),
                              "rotation": vec3(args.ego0_rot)},
            "mode": {"type": "SYNC_MODE_TYPE_UNSPECIFIED", "tick_period": 0},
            "simulation_settings": {"morai_scenario_filename": "", "sensor_setting_filename": ""},
            "client_key": sim.key,
        }, timeout=args.start_timeout)
    except SimError as exc:
        # 로딩이 길어 응답만 늦는 경우가 있다. 차량이 실제로 뜨는지로 판정한다.
        if "DEADLINE_EXCEEDED" not in str(exc):
            raise
        warn("Start 응답이 늦다. 로딩이 진행 중일 수 있으니 차량 등장 여부로 판정한다")


def wait_for(sim: Sim, vid: str, label: str, limit: float, poll: float = 10.0) -> dict:
    """차량이 상태 목록에 나타날 때까지 기다린다. 로딩 중에는 조회 자체가 느리다."""
    deadline = time.time() + limit
    last = ""
    while True:
        left = deadline - time.time()
        if left <= 0:
            break
        try:
            found = sim.states(timeout=min(poll, max(2.0, left)))
        except SimError as exc:
            last = str(exc)
            found = {}
        if vid in found:
            print("\r" + " " * 60, end="\r")
            return found[vid]
        waiting(deadline - time.time(), limit, f"{label} 등장 대기")
        time.sleep(1.0)
    print()
    raise SimError(f"{label}(id={vid}) 가 {limit:.0f}초 안에 나타나지 않았다. "
                   f"--start-timeout 을 늘리거나 화면에서 로딩 상태를 확인할 것. {last}")


def phase_spawn(sim: Sim, args, model: str) -> tuple[dict, dict]:
    ego0 = wait_for(sim, args.ego0, "Ego-0", limit=args.start_timeout)
    loc, rot = ego0["transform"]["location"], ego0["transform"]["rotation"]
    info(f"Ego-0 위치 ({loc['x']:.1f}, {loc['y']:.1f})  heading {rot['z']:.1f}°")

    step(f"Ego-1(이상주행 차량) 스폰 — Ego-0 앞 {args.spawn_gap:.0f} m")
    yaw = math.radians(rot["z"])
    sim.call(ACTOR + "SpawnVehicle", {
        "spawn_info": {
            "actor_info": sim.actor(args.ego1),
            "transform": {
                "location": {"x": loc["x"] + args.spawn_gap * math.cos(yaw),
                             "y": loc["y"] + args.spawn_gap * math.sin(yaw),
                             "z": loc["z"]},
                "rotation": {"x": 0.0, "y": 0.0, "z": rot["z"]},
            },
            "model_name": model,
            "label": "SUSPECT",
            "is_multi_object_one_mode": False,
            "color": {"r": 200, "g": 40, "b": 40, "a": 255},
        },
        "velocity": args.speed,
        "pause": False,
        # true = 외부에서 제어하는 두 번째 Ego, false = 시뮬레이터가 모는 NPC
        "multi_ego": not args.suspect_npc,
    }, timeout=max(args.timeout, 60.0))

    ego1 = wait_for(sim, args.ego1, "Ego-1", limit=max(args.timeout * 2, 60.0))
    ahead, lat = relative(ego0, ego1)
    info(f"스폰 확인 — 종방향 {ahead:+.1f} m · 횡방향 {lat:+.1f} m")
    if ahead < args.spawn_gap * 0.5 or abs(lat) > abs(ahead):
        warn("의도한 위치와 다르다. rotation.z 의 heading 규약이 다를 수 있으니 화면을 확인할 것")
    return ego0, ego1


def activate(sim: Sim, args, vid: str, ai: bool = False) -> None:
    """차량을 '지령을 받으면 굴러가는' 상태로 만든다.

    스폰 직후의 차량은 물리가 꺼져 있거나 일시정지 상태일 수 있다. 그 상태에서는
    ControlVehicle 이 도달해도 움직이지 않는다 — 브레이크등도 안 켜지고 그냥 서
    있는 증상이 이것이다. ``ai`` 는 내장 자율주행이므로 직접 조종할 때는 끈다.
    """
    for rpc, body in (("SetPause", {"enable": False}),
                      ("SetPhysics", {"enable": True}),
                      ("SetAI", {"enable": ai})):
        sim.soft(ACTOR + rpc, {"actor_info": sim.actor(vid), **body})
    sim.soft(ACTOR + "SetVehicleGear", {"actor_info": sim.actor(vid), "gear": "GEAR_MODE_D"})


def phase_setup(sim: Sim, args) -> None:
    step("제어 모드 · 기어 · 물리 설정")
    # VEHICLE_CONTROL_AUTO_MODE 는 MORAI 내장 자율주행이다. 그 모드에서는 우리가 보낸
    # ControlVehicle 이 무시되므로, 직접 조종할 때는 모드를 건드리지 않는 것이 맞다.
    if args.control_mode == "none":
        info("제어 모드 : 건드리지 않음 (ControlVehicle 로 직접 조종)")
    else:
        for vid in (args.ego0, args.ego1):
            sim.soft(ACTOR + "SetVehicleControlMode",
                     {"actor_info": sim.actor(vid), "mode": args.control_mode})
        info(f"제어 모드 : 두 대 모두 {args.control_mode.replace('VEHICLE_CONTROL_', '')}")

    for vid in (args.ego0, args.ego1):
        activate(sim, args, vid, ai=False)
    info("두 대 모두 : 일시정지 해제 · 물리 켬 · 내장 AI 끔 · 기어 D")

    if not args.no_camera:
        step("Ego-0 에 카메라 부착")
        ok = sim.soft(SENSOR + "AddSensor", {
            "vehicle_id": sim.actor(args.ego0),
            "sensor_type": "SENSOR_TYPE_CAMERA",
            "transform": {"location": {"x": 1.5, "y": 0.0, "z": 1.4},
                          "rotation": {"x": 0.0, "y": 0.0, "z": 0.0}},
        })
        if ok is not None:
            got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.ego0))
            n = len((got or {}).get("values") or [])
            info(f"부착 완료 (센서 {n}개)" if n else "부착 완료")

    if args.night:
        step("야간 조건 설정")
        sim.soft("morai_sim_api.environment.Environment/SetTime",
                 {"hour": 22, "data_only": False, "instantly": True})


# ──────────────────────────────────────────────── Ego-1 을 실제로 굴리기
def build_route(sim: Sim, args, link_id: str) -> list[dict]:
    """현재 링크에서 TO 방향으로 걸어가며 주행 경로를 만든다."""
    links, seen, cur = [{"id": {"value": link_id}, "waypoint_idx": 0}], {link_id}, link_id
    for _ in range(args.route_links):
        nxt = sim.soft("morai_sim_api.map.Map/GetNeighborLink",
                       {"type": "NEIGHBORLINK_TYPE_TO", "target_link_id": {"value": cur}})
        cands = [v for v in ((nxt or {}).get("values") or []) if v not in seen]
        if not cands:
            break
        cur = cands[0]
        seen.add(cur)
        links.append({"id": {"value": cur}, "waypoint_idx": 0})
    return links


def reference_line(sim: Sim, args) -> dict:
    """Ego-1 이 따라갈 기준선. 스폰 지점과 그때의 heading 으로 정한다.

    지도 기하(MGeo)는 압축 파일 덩어리라 링크 좌표를 쓸 수 없다. 대신 직선
    기준선을 깔고 그 위에서 횡편차를 추종한다 — 거동 모델의 출력이 곧 차로
    중심 대비 편차이므로 의미가 그대로 유지된다. 대신 곡선 구간에서는
    기준선이 도로를 벗어나므로 --suspect-heading 으로 잡아 주거나 직선
    구간에서 시작해야 한다.
    """
    s = sim.states().get(args.ego1) or {}
    loc = (s.get("transform") or {}).get("location") or {}
    yaw = ((s.get("transform") or {}).get("rotation") or {}).get("z", 0.0)
    if args.suspect_heading is not None:
        yaw = args.suspect_heading
    ref = {"x": loc.get("x", 0.0), "y": loc.get("y", 0.0), "yaw": yaw}
    info(f"기준선 ({ref['x']:.1f}, {ref['y']:.1f}) 방향 {ref['yaw']:.1f}°")
    return ref


def cross_track(ref: dict, state: dict) -> tuple[float, float]:
    """기준선 대비 (횡편차 m, heading 오차 deg). 좌측이 양수."""
    loc = (state.get("transform") or {}).get("location") or {}
    yaw = ((state.get("transform") or {}).get("rotation") or {}).get("z", 0.0)
    r = math.radians(ref["yaw"])
    dx, dy = loc.get("x", 0.0) - ref["x"], loc.get("y", 0.0) - ref["y"]
    cte = -dx * math.sin(r) + dy * math.cos(r)
    err = (ref["yaw"] - yaw + 180.0) % 360.0 - 180.0
    return cte, err


def phase_drive(sim: Sim, args) -> tuple[str, dict | None]:
    """Ego-1 을 굴리는 방법을 정한다. 기본은 스크립트 직접 제어다.

    크루즈(시뮬레이터 주행)를 쓰려면 따라갈 경로가 있어야 하고 AI·물리가 켜져
    있어야 한다. 그래서 경로를 깔고 실제로 속도가 붙는지 확인한 뒤에야
    '시뮬레이터가 몬다' 고 판단한다.
    """
    if args.suspect_drive == "ctrl":
        step("Ego-1 주행 — 스크립트 직접 제어")
        return "ctrl", reference_line(sim, args)

    step("Ego-1 주행 준비 — 경로 · 크루즈")
    state = sim.states().get(args.ego1) or {}
    link = ((state.get("vehicle_state") or {}).get("current_link_info") or {}).get("id", {}).get("value")
    if link:
        links = build_route(sim, args, link)
        sim.soft(ACTOR + "SetVehicleRoute", {"actor_info": sim.actor(args.ego1),
                                             "decision_range": 30.0, "links": links})
        info(f"경로 {len(links)}개 링크 (시작 {link})")
    else:
        warn("현재 링크를 알 수 없다. 경로 없이 크루즈만 건다")

    activate(sim, args, args.ego1, ai=True)      # 크루즈는 시뮬레이터가 몬다
    sim.soft(ACTOR + "SetVehicleEgoCruise", {
        "actor_info": sim.actor(args.ego1),
        "cruise_on": True,
        "cruise_type": "EGO_CRUISE_TYPE_CONSTANT",
        "link_speed_ratio": 0,
        "constant_velocity": args.speed,
    })
    info(f"정속 {args.speed:.0f} km/h 지령")

    # 실제로 움직이는지 확인한다. 말만 듣고 넘어가면 정지한 차를 추종하게 된다.
    deadline = time.time() + args.drive_timeout
    best = 0.0
    while time.time() < deadline:
        s = sim.states().get(args.ego1) or {}
        best = max(best, speed_kph(s))
        if best > 1.0:
            print("\r" + " " * 60, end="\r")
            info(f"시뮬레이터가 몬다 (관측 {best:.1f} km/h)")
            return "cruise", None
        waiting(deadline - time.time(), args.drive_timeout, "Ego-1 출발 대기")
        time.sleep(1.0)
    print()

    if args.suspect_drive == "cruise":
        warn(f"{args.drive_timeout:.0f}초 동안 움직이지 않았다. --suspect-drive cruise 라 그대로 진행한다")
        diagnose(sim, args)
        return "cruise", None
    warn(f"{args.drive_timeout:.0f}초 동안 움직이지 않았다 → 스크립트 직접 제어로 전환한다")
    diagnose(sim, args)
    sim.soft(ACTOR + "SetVehicleEgoCruise", {
        "actor_info": sim.actor(args.ego1), "cruise_on": False,
        "cruise_type": "EGO_CRUISE_TYPE_CONSTANT", "link_speed_ratio": 0,
        "constant_velocity": 0.0,
    })
    return "ctrl", reference_line(sim, args)


def grpc_network(sim: Sim, args) -> None:
    """두 차량 네트워크에 gRPC 프로토콜을 등록한다.

    실측 결과 ControlVehicle(THROTTLE) 은 이 등록 **없이도** 먹혔다. 즉 평소에는
    필요 없다. 게다가 이 호출은 차량에 걸려 있던 ROS 프로토콜 목록을 통째로
    갈아치우므로, ROS 브리지를 함께 쓰는 중이라면 켜지 말 것.
    """
    step("차량 네트워크에 gRPC 등록")
    warn("기존 프로토콜 등록(ROS 등)을 덮어쓴다. 보통은 필요 없는 옵션이다")
    for vid in (args.ego0, args.ego1):
        sim.soft(ACTOR + "SetVehicleNetwork", {
            "actor_info": sim.actor(vid),
            "enabled": True,
            "comm_type": "NETWORK_COMM_TYPE_TCP",
            "frame_rate": int(args.rate),
            "protocol_settings": {"comm_type": "NETWORK_COMM_TYPE_TCP",
                                  "items": [{"protocol": "PUBSUB_TYPE_GRPC", "items": []}]},
            "ip_settings": [],
        })
    net = sim.soft(ACTOR + "GetVehicleNetworkSetting", sim.actor(args.ego0)) or {}
    info("등록된 프로토콜: " +
         (", ".join(i.get("protocol", "?") for i in (net.get("items") or [])) or "(없음)"))


def verify_one(sim: Sim, args, vid: str, label: str) -> bool:
    """차량 한 대가 ControlVehicle 에 반응하는지 확인하고, 확인 뒤 확실히 세운다."""
    period, best = 1.0 / args.rate, 0.0
    deadline = time.time() + args.verify_timeout
    activate(sim, args, vid, ai=False)
    while time.time() < deadline:
        t0 = time.perf_counter()
        sim.soft(ACTOR + "ControlVehicle", {
            "actor_info": sim.actor(vid),
            "long_cmd_type": "LONG_CMD_TYPE_THROTTLE",
            "throttle": 0.5, "brake": 0.0, "steer": 0.0,
        }, timeout=period * 2)
        try:
            st = sim.states(timeout=period * 2).get(vid)
            if st:
                best = max(best, speed_kph(st))
        except SimError:
            pass
        if best > 1.0:
            break
        waiting(deadline - time.time(), args.verify_timeout, f"{label} 반응 대기")
        time.sleep(max(0.0, period - (time.perf_counter() - t0)))

    # 시험 주행분을 다시 세워 둔다. 안 그러면 본 주행이 이상한 초기속도에서 시작한다
    for _ in range(int(args.rate)):
        sim.soft(ACTOR + "ControlVehicle", {
            "actor_info": sim.actor(vid),
            "long_cmd_type": "LONG_CMD_TYPE_THROTTLE",
            "throttle": 0.0, "brake": 1.0, "steer": 0.0,
        }, timeout=period * 2)
        time.sleep(period)

    print("\r" + " " * 60, end="\r")
    if best > 1.0:
        info(f"{label} : 반응함 ({best:.1f} km/h)")
        return True
    warn(f"{label} : {args.verify_timeout:.0f}초 동안 반응이 없다")
    diagnose(sim, args, vid)
    return False


def verify_control(sim: Sim, args) -> bool:
    """**두 대 모두** ControlVehicle 에 반응하는지 본 주행 전에 확인한다.

    한 대만 확인하면 부족하다. Ego-0 의 목표 속도는 Ego-1 의 속도에서 나오므로,
    Ego-1 이 못 나가면 Ego-0 도 목표 0 → 제동으로 잠긴다. 두 대를 따로 확인해야
    어느 쪽이 문제인지 바로 보인다.
    """
    step("두 차량이 ControlVehicle 에 반응하는지 확인")
    ok0 = verify_one(sim, args, args.ego0, "Ego-0(PATROL)")
    ok1 = verify_one(sim, args, args.ego1, "Ego-1(SUSPECT)")
    if ok0 and ok1:
        return True
    dead = [v for v, ok in ((args.ego0, ok0), (args.ego1, ok1)) if not ok]
    warn("반응하지 않는 차량: " + ", ".join(dead))
    info("원인을 찾으려면 다른 터미널에서 (시뮬을 켜 둔 채로):")
    for vid in dead:
        info(f"    python scenarios/probe_control.py --target {args.target} --ego {vid}")
    info("스폰한 차량만 안 움직인다면 --suspect-npc 로 시뮬레이터가 몰게 해 볼 것")
    return False


def diagnose(sim: Sim, args, vid: str | None = None) -> None:
    """왜 안 움직이는지 판단할 재료를 찍는다."""
    vid = vid or args.ego1
    s = sim.states().get(vid) or {}
    vs = s.get("vehicle_state") or {}
    mode = sim.soft(ACTOR + "GetVehicleControlMode", sim.actor(vid)) or {}
    info(f"진단({vid}) — 제어모드 {mode.get('mode', '?')} · 기어 {vs.get('gear_mode', '?')} · "
         f"링크 {((vs.get('current_link_info') or {}).get('id') or {}).get('value') or '없음'} · "
         f"throttle {vs.get('throttle', 0):.2f} · brake {vs.get('brake', 0):.2f} · "
         f"남은거리 {vs.get('remaining_distance', 0):.1f} m")


# ────────────────────────────────────────────────────────── 주행 루프
class Recorder:
    """실측 상태에서 이벤트를 재계산해 남긴다 (§3.10-(4))."""

    COOLDOWN = 2.0

    def __init__(self, out: Path | None):
        self.dir = out
        self.rows = 0
        self.events: list[dict] = []
        self._last: dict[str, float] = {}
        self._csv = self._fh = None
        if out:
            out.mkdir(parents=True, exist_ok=True)
            self._fh = (out / "states.csv").open("w", newline="", encoding="utf-8")
            self._csv = csv.writer(self._fh)
            self._csv.writerow(["t", "ego0_x", "ego0_y", "ego0_kph",
                                "ego1_x", "ego1_y", "ego1_kph",
                                "gap_m", "lat_m", "offset_cmd_m", "cte_m"])

    def tick(self, t, ego0, ego1, gap, lat, cmd, cte=None):
        if self._csv:
            a, b = ego0["transform"]["location"], ego1["transform"]["location"]
            self._csv.writerow([f"{t:.3f}", f"{a['x']:.2f}", f"{a['y']:.2f}", f"{speed_kph(ego0):.1f}",
                                f"{b['x']:.2f}", f"{b['y']:.2f}", f"{speed_kph(ego1):.1f}",
                                f"{gap:.2f}", f"{lat:.2f}", f"{cmd:.3f}",
                                "" if cte is None else f"{cte:.3f}"])
            self.rows += 1

        acc = ego1.get("acceleration") or {}
        ax = math.hypot(acc.get("x", 0.0), acc.get("y", 0.0))
        forward = acc.get("x", 0.0)
        yaw_rate = abs((ego1.get("angular_velocity") or {}).get("z", 0.0))
        if ax > 3.0 and forward < 0:
            self._add(t, "HARD_BRAKE", accel_x=round(-ax, 2))
        elif ax > 3.0:
            self._add(t, "HARD_ACCEL", accel_x=round(ax, 2))
        if yaw_rate > 0.35:
            self._add(t, "SWERVE", yaw_rate=round(yaw_rate, 3))

    def _add(self, t, event, **fields):
        if t - self._last.get(event, -99.0) < self.COOLDOWN:
            return
        self._last[event] = t
        rec = {"t": round(t, 2), "event": event, **fields}
        self.events.append(rec)
        print(f"\r    · {event} @ {t:5.1f}s {fields}          ", flush=True)

    def close(self):
        if self._fh:
            self._fh.close()
        if self.dir:
            (self.dir / "events.jsonl").write_text(
                "".join(json.dumps(e, ensure_ascii=False) + "\n" for e in self.events),
                encoding="utf-8")


def phase_run(sim: Sim, args, rec: Recorder, drive: str, ref: dict | None) -> None:
    step(f"주행 시작 — {args.duration:.0f}초 · {args.rate:.0f} Hz · severity {args.severity} · seed {args.seed}")
    info("Ego-0 : 스크립트 직접 제어 (간격 유지 추종)")
    info(f"Ego-1 : {'시뮬레이터 크루즈 + 횡편차 주입' if drive == 'cruise' else '스크립트 직접 제어 (기준선 추종)'}")
    info("Ctrl+C 로 중단해도 정리 단계는 실행된다.")

    model = DrunkModel(args.severity, args.seed, args.rate)
    loop0 = SpeedLoop(args.rate, args.kp_speed, args.ki_speed)   # Ego-0 종방향
    loop1 = SpeedLoop(args.rate, args.kp_speed, args.ki_speed)   # Ego-1 종방향
    period = 1.0 / args.rate
    t0 = time.perf_counter()
    offset_cmd = 0.0
    tick = 0
    misses = 0

    while True:
        loop_start = time.perf_counter()
        t = loop_start - t0
        if t >= args.duration:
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

        ego0, ego1 = states.get(args.ego0), states.get(args.ego1)
        if not ego0 or not ego1:
            warn("차량이 목록에서 사라졌다. 중단한다")
            break

        gap, lat = relative(ego0, ego1)
        v1 = speed_kph(ego1)

        # ── Ego-1 : 이상주행
        offset_cmd = model.step()
        cte = None
        if drive == "cruise":
            if tick % max(1, int(args.rate // 10)) == 0:      # 약 10 Hz 로 갱신
                sim.soft(ACTOR + "SetVehiclePathOffset", {
                    "actor_info": sim.actor(args.ego1),
                    "value": round(offset_cmd, 3),
                    "lat_bias_mode": "PATH_OFFSET_TYPE_FIX",
                }, timeout=period)
        else:
            # 기준선에서 offset_cmd 만큼 떨어져 달리도록 조향한다.
            # steer = 헤딩 오차 보정 + 횡편차 오차 보정 (Stanley 형태)
            cte, head_err = cross_track(ref or {"x": 0.0, "y": 0.0, "yaw": 0.0}, ego1)
            steer1 = (args.kp_head * math.radians(head_err)
                      + args.kp_cte * (offset_cmd - cte))
            sim.soft(ACTOR + "ControlVehicle", {
                "actor_info": sim.actor(args.ego1),
                "steer": round(clamp(steer1, -0.5, 0.5), 4),
                **long_cmd(args, loop1, args.speed, v1),
            }, timeout=period)

        if model.brake_event():
            sim.soft(ACTOR + "SetVehicleDisturbance", {
                "actor_info": sim.actor(args.ego1),
                "situation": "DISTURBANCE_LOCATION_BRAKE",
                "behavior": "DISTURBANCE_TYPE_PULSE",
                "duration": 0.8,
                "magnitude": 0.7,
            }, timeout=period)

        # ── Ego-0 : 간격 유지 추종
        v0 = speed_kph(ego0)
        target = clamp(v1 + args.kp_gap * (gap - args.gap) * 3.6, 0.0, args.max_speed)
        if gap < args.gap * 0.35:            # 너무 붙으면 확실히 뗀다
            target = 0.0

        # 선행차가 아직 못 나갔으면 목표도 0 이 되어 제동이 계속 걸린다. 그러면
        # 브레이크등이 켜진 채로 두 대가 같이 멈춰 있게 되므로, 간격이 충분한
        # 동안에는 제동 대신 타력주행으로 기다린다.
        holding = v1 < 1.0 and gap >= args.gap * 0.8
        if holding:
            cmd0 = {"long_cmd_type": "LONG_CMD_TYPE_THROTTLE", "throttle": 0.0, "brake": 0.0}
        else:
            cmd0 = long_cmd(args, loop0, target, v0)

        # 정지 상태에서 조향만 최대로 꺾여 있는 것을 막는다(제자리 타각).
        steer = clamp(args.kp_lat * math.atan2(lat, max(gap, 3.0)), -0.5, 0.5)
        steer *= clamp(v0 / 5.0, 0.0, 1.0)
        sim.soft(ACTOR + "ControlVehicle", {
            "actor_info": sim.actor(args.ego0),
            "steer": round(steer, 4),
            **cmd0,
        }, timeout=period)

        rec.tick(t, ego0, ego1, gap, lat, offset_cmd, cte)
        if tick % 5 == 0:
            mark = "대기" if holding else f"{target:5.1f}"
            print(f"\r    t={t:6.1f}s  간격 {gap:6.1f} m  Ego-0 {v0:5.1f} → "
                  f"{mark} km/h  Ego-1 {v1:5.1f} km/h  횡편차 {offset_cmd:+.2f} m   ",
                  end="", flush=True)

        tick += 1
        time.sleep(max(0.0, period - (time.perf_counter() - loop_start)))
    print()


def phase_cleanup(sim: Sim, args) -> None:
    step("정리")
    if args.keep:
        info("--keep 이므로 차량과 시뮬레이션을 남긴다")
        return
    long = max(args.timeout, 60.0)
    sim.soft(ACTOR + "DestroyAllActors", {"value": sim.key}, timeout=long)
    info(f"client_key='{sim.key}' 로 만든 액터 제거")
    if not args.no_start:
        sim.soft(SIM + "Stop", {"value": sim.key}, timeout=long)
        info("시뮬레이션 종료")


# ────────────────────────────────────────────────────────── 진입점
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="MORAI SIM gRPC — 이상주행 차량 + 추종 순찰차 시나리오",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--target", default="127.0.0.1:7789", help="시뮬레이터 gRPC 주소")
    p.add_argument("--map", default="R_KR_PR_Sangam_NoBuildings", help="맵 이름")
    p.add_argument("--model", default="", help="차량 모델 (비우면 목록의 첫 번째)")
    p.add_argument("--client-key", default="eagleeye", help="이 스크립트가 만든 액터를 구분하는 키")
    p.add_argument("--ego0", default="0", help="순찰차 ID")
    p.add_argument("--ego1", default="1", help="이상주행 차량 ID")
    p.add_argument("--ego0-pos", type=triple, default="582.78,-69.90,2.04",
                   metavar="X,Y,Z", help="Ego-0 스폰 위치(m). 비우면 맵 기본 시작점")
    p.add_argument("--ego0-rot", type=triple, default="-0.277,-0.168,148.430",
                   metavar="ROLL,PITCH,YAW", help="Ego-0 스폰 자세(deg)")

    p.add_argument("--duration", type=float, default=120.0, help="주행 시간(초)")
    p.add_argument("--rate", type=float, default=20.0, help="제어 주기(Hz)")
    p.add_argument("--speed", type=float, default=40.0, help="Ego-1 목표 속도(km/h)")
    p.add_argument("--max-speed", type=float, default=80.0, help="Ego-0 속도 상한(km/h)")
    p.add_argument("--gap", type=float, default=40.0,
                   help="유지할 목표 간격(m). --spawn-gap 을 따로 주지 않으면 스폰 간격도 이 값이 된다")
    p.add_argument("--spawn-gap", type=float, default=None,
                   help="Ego-1 초기 이격(m). 생략하면 --gap 과 같은 값으로 스폰한다")
    p.add_argument("--kp-gap", type=float, default=0.06, help="Ego-0 간격 오차 → 속도 게인")
    p.add_argument("--kp-lat", type=float, default=1.2, help="Ego-0 횡편차 → 조향 게인")
    p.add_argument("--kp-head", type=float, default=0.8, help="Ego-1 heading 오차 → 조향 게인")
    p.add_argument("--kp-cte", type=float, default=0.10, help="Ego-1 횡편차 오차 → 조향 게인")
    p.add_argument("--long-cmd", default="throttle", choices=["throttle", "speed", "accel"],
                   help="종방향 지령 종류. 이 빌드에서 실제로 먹는 것은 throttle 뿐이다")
    p.add_argument("--kp-speed", type=float, default=0.25, help="속도 오차(m/s) → throttle 비례 게인")
    p.add_argument("--ki-speed", type=float, default=0.08, help="속도 오차 적분 게인")
    p.add_argument("--control-mode", default="none",
                   choices=["none", "VEHICLE_CONTROL_AUTO_MODE", "VEHICLE_CONTROL_KEYBOARD",
                            "VEHICLE_CONTROL_AUTO_MODE_LATERAL",
                            "VEHICLE_CONTROL_AUTO_MODE_LONGITUDINAL",
                            "VEHICLE_CONTROL_CRUISE_MODE", "VEHICLE_CONTROL_SYNCHRONOUS_MODE"],
                   help="SetVehicleControlMode 값. none 이면 호출하지 않는다 "
                        "(AUTO_MODE 는 MORAI 내장 자율주행이라 외부 지령을 무시한다)")

    p.add_argument("--severity", type=int, default=2, choices=[0, 1, 2, 3],
                   help="이상주행 강도. 0 은 정상 주행(오탐 검증용)")
    p.add_argument("--seed", type=int, default=20260930, help="거동 난수 시드")
    p.add_argument("--suspect-drive", default="ctrl", choices=["ctrl", "auto", "cruise"],
                   help="Ego-1 주행 주체. ctrl=스크립트 직접 조종(기본) · "
                        "auto=크루즈로 굴려 보고 안 움직이면 직접 제어 · cruise=시뮬레이터에 맡김")
    p.add_argument("--suspect-heading", type=float, default=None, metavar="DEG",
                   help="Ego-1 기준선 방향(deg). 생략하면 스폰 시점의 heading")
    p.add_argument("--suspect-npc", action="store_true",
                   help="Ego-1 을 Ego 가 아닌 NPC 로 스폰한다 (Ego 가 스스로 안 달릴 때)")
    p.add_argument("--route-links", type=int, default=40,
                   help="Ego-1 에 깔아 줄 주행 경로 링크 수")
    p.add_argument("--drive-timeout", type=float, default=15.0,
                   help="Ego-1 이 출발하는지 지켜보는 시간(초)")

    p.add_argument("--night", action="store_true", help="야간 조건으로 설정")
    p.add_argument("--no-camera", action="store_true", help="Ego-0 카메라 부착 생략")
    p.add_argument("--grpc-network", action="store_true",
                   help="두 차량 네트워크에 gRPC 등록 (기존 ROS 등록을 덮어쓴다. 보통 불필요)")
    p.add_argument("--no-verify", action="store_true",
                   help="주행 전 ControlVehicle 반응 확인을 건너뛴다")
    p.add_argument("--verify-timeout", type=float, default=8.0,
                   help="ControlVehicle 반응을 지켜보는 시간(초)")
    p.add_argument("--no-start", action="store_true", help="이미 실행 중인 시뮬에 붙는다")
    p.add_argument("--keep", action="store_true", help="종료 시 차량·시뮬을 정리하지 않는다")
    p.add_argument("--no-log", action="store_true", help="주행 기록을 남기지 않는다")
    p.add_argument("--out", default="", help="기록 디렉터리 (비우면 runs/<시각>)")
    p.add_argument("--timeout", type=float, default=30.0, help="기본 RPC 타임아웃(초)")
    p.add_argument("--connect-timeout", type=float, default=180.0,
                   help="시뮬레이터가 gRPC 에 응답하기 시작할 때까지 기다리는 시간(초)")
    p.add_argument("--start-timeout", type=float, default=600.0,
                   help="맵 로딩과 Ego-0 등장을 기다리는 시간(초)")
    return p


def main() -> int:
    args = build_parser().parse_args()
    # 스폰 간격을 따로 주지 않았으면 목표 간격 그대로 띄운다. 그래야 시작부터
    # 간격 오차가 0 이라 순찰차가 초반에 급가속/급제동하지 않는다.
    if args.spawn_gap is None:
        args.spawn_gap = args.gap

    out = None
    if not args.no_log:
        out = Path(args.out) if args.out else BASE / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S")

    print(f"대상 {args.target} · 맵 {args.map} · client_key '{args.client_key}'")
    sim = Sim(args.target, args.client_key, args.timeout)
    rec = Recorder(out)
    dirty = False                                      # 정리할 것이 생겼는가
    code = 0
    try:
        model = phase_probe(sim, args)
        if not args.no_start:
            phase_start(sim, args, model)
            dirty = True
        phase_spawn(sim, args, model)
        dirty = True
        phase_setup(sim, args)
        if args.grpc_network:
            grpc_network(sim, args)
        if not args.no_verify:
            verify_control(sim, args)
        drive, ref = phase_drive(sim, args)
        phase_run(sim, args, rec, drive, ref)
    except KeyboardInterrupt:
        print("\n    중단 요청됨")
    except SimError as exc:
        print(f"\n실패: {exc}", file=sys.stderr)
        code = 1
    finally:
        rec.close()
        try:
            if dirty:
                phase_cleanup(sim, args)
        except Exception as exc:                       # 정리 실패로 종료 코드를 바꾸지 않는다
            warn(f"정리 중 오류: {exc}")
        sim.close()

    if out:
        print(f"\n기록 : {out}  (states.csv {rec.rows}행 · events.jsonl {len(rec.events)}건)")
    return code


if __name__ == "__main__":
    sys.exit(main())
