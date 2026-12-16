#!/usr/bin/env python3
"""시나리오 스크립트가 공유하는 MORAI SIM gRPC 계층.

`follow_drunk.py` 를 돌리며 실측으로 알아낸 것들을 한곳에 모아 둔 모듈이다.
새 시나리오를 쓸 때 같은 함정을 다시 밟지 않게 하는 것이 목적이다.

실측으로 확인된 것 (근거는 `scenarios/README.md`)
  · 종방향은 ``LONG_CMD_TYPE_THROTTLE`` 만 먹는다. ``SPEED`` · ``ACCELERATION`` 은 무시된다.
  · ``ActorState.velocity`` / ``global_velocity`` 는 **이미 km/h** 다. 3.6 을 곱하면 안 된다.
  · ``VEHICLE_CONTROL_AUTO_MODE`` 는 MORAI 내장 자율주행이라 외부 지령을 무시한다.
    직접 조종할 때는 제어 모드를 아예 건드리지 않는다.
  · 스폰 직후의 차량은 물리가 꺼져 있거나 일시정지 상태일 수 있다. ``SetPause(false)`` ·
    ``SetPhysics(true)`` · ``SetAI(false)`` · 기어 D 를 걸어야 지령이 움직임으로 이어진다.
  · ``VehicleCtrlCmd.steer`` 는 **조향각(rad)** 이고 양수가 좌측이다.

`follow_drunk.py` 는 이 모듈보다 먼저 작성되어 같은 코드를 자체적으로 갖고 있다.
동작이 검증된 스크립트를 건드리지 않으려고 그대로 두었다.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
if str(BASE) not in sys.path:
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
MAP = "morai_sim_api.map.Map/"
ENV = "morai_sim_api.environment.Environment/"


class SimError(RuntimeError):
    pass


# ────────────────────────────────────────────────────────── 값 유틸
def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def triple(text: str) -> tuple[float, float, float]:
    """'a,b,c' 를 세 실수로. 괄호와 공백을 그대로 받으므로 화면 값을 붙여도 된다."""
    if not (text or "").strip():
        return (0.0, 0.0, 0.0)
    parts = [p for p in text.replace("(", " ").replace(")", " ").replace(",", " ").split() if p]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError(f"'x,y,z' 형식이어야 한다: {text!r}")
    try:
        return tuple(float(p) for p in parts)          # type: ignore[return-value]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"숫자가 아니다: {text!r}") from exc


def vec3(t) -> dict:
    """Transform 의 location/rotation 필드 형태로. rotation 은 (roll, pitch, yaw) 순이다."""
    return {"x": float(t[0]), "y": float(t[1]), "z": float(t[2])}


def speed_kph(state: dict) -> float:
    """차량 속력(km/h).

    MORAI 의 ``velocity`` / ``global_velocity`` 는 **이미 km/h** 다. m/s 로 보고 3.6 을
    곱하면 속도 폐루프가 목표의 1/3.6 에서 수렴한다(40 km/h 를 시키면 11 km/h 로
    달린다). 주행 로그의 총이동거리/총시간으로 검증했다 — 실측 비율 3.59~3.61.
    """
    v = state.get("global_velocity") or state.get("velocity") or {}
    return math.hypot(v.get("x", 0.0), v.get("y", 0.0))


def yaw_of(state: dict) -> float:
    return ((state.get("transform") or {}).get("rotation") or {}).get("z", 0.0)


def xy_of(state: dict) -> tuple[float, float]:
    loc = (state.get("transform") or {}).get("location") or {}
    return loc.get("x", 0.0), loc.get("y", 0.0)


def relative(ego: dict, other: dict) -> tuple[float, float]:
    """ego 기준 (종방향 거리, 횡방향 편차) — 둘 다 m. 좌측이 양수다."""
    a, b = ego["transform"], other["transform"]
    dx = b["location"]["x"] - a["location"]["x"]
    dy = b["location"]["y"] - a["location"]["y"]
    yaw = math.radians(a["rotation"]["z"])
    return (dx * math.cos(yaw) + dy * math.sin(yaw),
            -dx * math.sin(yaw) + dy * math.cos(yaw))


# ────────────────────────────────────────────────────────── 출력
_STEP = 0


def step(msg: str) -> None:
    global _STEP
    _STEP += 1
    print(f"\n[{_STEP}] {msg}", flush=True)


def info(msg: str) -> None:
    print(f"    {msg}", flush=True)


def warn(msg: str) -> None:
    print(f"    ! {msg}", flush=True)


def waiting(left: float, limit: float, what: str) -> None:
    print(f"\r    {what}… {limit - max(left, 0):.0f}s / {limit:.0f}s   ", end="", flush=True)


def clear_line() -> None:
    print("\r" + " " * 72 + "\r", end="", flush=True)


# ────────────────────────────────────────────────────────── gRPC 래퍼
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


class SpeedLoop:
    """목표 속도(km/h) → throttle / brake.

    이 시뮬레이터 빌드는 ``LONG_CMD_TYPE_SPEED`` 와 ``ACCELERATION`` 을 무시하고
    ``THROTTLE`` 만 받는다. 그래서 속도 제어를 이쪽에서 닫아 준다. 오차는 m/s 로
    다루고, 포화 중에는 적분을 멈춰 와인드업을 막는다.

    종방향 차량 모델로 검증한 기본 게인 kp 0.25 / ki 0.08 — 정착 7.2 s,
    오버슈트 0, 정상상태오차 0.
    """

    def __init__(self, rate: float, kp: float = 0.25, ki: float = 0.08):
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


def throttle_cmd(loop: SpeedLoop, target_kph: float, current_kph: float) -> dict:
    return {"long_cmd_type": "LONG_CMD_TYPE_THROTTLE", **loop.step(target_kph, current_kph)}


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
                f"시뮬레이터 실행 여부와 방화벽(TCP)을 확인하거나 "
                f"--connect-timeout 을 늘릴 것. {last}")
        try:
            if sim.conn.ping(sim.target, timeout=min(10.0, left)):
                return sim.call(SIMULATOR + "GetSimulatorVersion",
                                timeout=min(20.0, max(5.0, left))).get("value") or "?"
            last = "채널 열기 실패"
        except SimError as exc:
            last = str(exc)
        waiting(deadline - time.time(), limit, "시뮬레이터 응답 대기")
        time.sleep(2.0)


def wait_for(sim: Sim, vid: str, label: str, limit: float, poll: float = 10.0) -> dict:
    """차량이 상태 목록에 나타날 때까지 기다린다. 로딩 중에는 조회 자체가 느리다."""
    deadline = time.time() + limit
    last = ""
    seen: set[str] = set()
    while True:
        left = deadline - time.time()
        if left <= 0:
            break
        try:
            found = sim.states(timeout=min(poll, max(2.0, left)))
        except SimError as exc:
            last = str(exc)
            found = {}
        seen |= set(found)
        if vid in found:
            clear_line()
            return found[vid]
        waiting(deadline - time.time(), limit, f"{label} 등장 대기")
        time.sleep(1.0)
    print()
    # 실제로 존재하는 id 를 함께 알려 준다. GUI 로 띄운 Ego 의 id 는 보통 'Ego' 라
    # 기본값 '0' 으로는 못 찾는다 — 이 목록이 없으면 원인을 짚기 어렵다.
    others = ", ".join(sorted(seen)) or "(없음)"
    raise SimError(f"{label}(id={vid}) 가 {limit:.0f}초 안에 나타나지 않았다. "
                   f"현재 존재하는 차량 id: {others}. "
                   f"--start-timeout 을 늘리거나, id 가 다르면 옵션으로 지정할 것. {last}")


def activate(sim: Sim, vid: str, ai: bool = False) -> None:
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


def diagnose(sim: Sim, vid: str) -> None:
    """왜 안 움직이는지 판단할 재료를 찍는다."""
    s = sim.states().get(vid) or {}
    vs = s.get("vehicle_state") or {}
    mode = sim.soft(ACTOR + "GetVehicleControlMode", sim.actor(vid)) or {}
    info(f"진단({vid}) — 제어모드 {mode.get('mode', '?')} · 기어 {vs.get('gear_mode', '?')} · "
         f"링크 {((vs.get('current_link_info') or {}).get('id') or {}).get('value') or '없음'} · "
         f"throttle {vs.get('throttle', 0):.2f} · brake {vs.get('brake', 0):.2f} · "
         f"남은거리 {vs.get('remaining_distance', 0):.1f} m")


def verify_one(sim: Sim, vid: str, label: str, rate: float, limit: float) -> bool:
    """차량 한 대가 ControlVehicle 에 반응하는지 확인하고, 확인 뒤 확실히 세운다."""
    period, best = 1.0 / rate, 0.0
    deadline = time.time() + limit
    activate(sim, vid, ai=False)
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
        waiting(deadline - time.time(), limit, f"{label} 반응 대기")
        time.sleep(max(0.0, period - (time.perf_counter() - t0)))

    # 시험 주행분을 다시 세워 둔다. 안 그러면 본 주행이 이상한 초기속도에서 시작한다
    for _ in range(int(rate)):
        sim.soft(ACTOR + "ControlVehicle", {
            "actor_info": sim.actor(vid),
            "long_cmd_type": "LONG_CMD_TYPE_THROTTLE",
            "throttle": 0.0, "brake": 1.0, "steer": 0.0,
        }, timeout=period * 2)
        time.sleep(period)

    clear_line()
    if best > 1.0:
        info(f"{label} : 반응함 ({best:.1f} km/h)")
        return True
    warn(f"{label} : {limit:.0f}초 동안 반응이 없다")
    diagnose(sim, vid)
    return False


def vehicle_spec(sim: Sim, vid: str, fallback_wheelbase: float = 2.875) -> dict:
    """축거·최대조향각. Pure-pursuit 조향각 계산에 필요하다.

    ``max_steering_angle`` 의 단위가 빌드마다 다를 수 있으므로, 1.6 을 넘으면
    도(°)로 보고 rad 로 바꾼다 (rad 로 1.6 이면 92° 라 현실적인 값이 아니다).
    """
    spec = sim.soft(ACTOR + "GetVehicleSpec", sim.actor(vid)) or {}
    wb = spec.get("wheel_base") or 0.0
    ms = spec.get("max_steering_angle") or 0.0
    if wb <= 0.1:
        warn(f"축거를 읽지 못했다. {fallback_wheelbase:.3f} m 로 가정한다")
        wb = fallback_wheelbase
    if ms <= 0.01:
        ms = 0.6
    elif ms > 1.6:
        ms = math.radians(ms)
    return {"wheel_base": wb, "max_steer": ms,
            "length": spec.get("length") or 0.0, "width": spec.get("width") or 0.0,
            "height": spec.get("height") or 0.0}


def pure_pursuit(x: float, y: float, yaw_deg: float, target, wheel_base: float,
                 max_steer: float) -> float:
    """목표점을 향한 조향각(rad). 양수가 좌측 — MORAI 의 steer 규약과 같다.

    ``delta = atan2(2 · L · sin(alpha), Ld)`` — alpha 는 차량 진행방향과 목표점
    방향의 차이, Ld 는 목표점까지 거리다. 기준선의 heading 오차와 횡편차를 따로
    다루는 Stanley 형태와 달리 게인이 하나뿐이라 튜닝할 것이 사실상 없다.
    """
    dx, dy = target[0] - x, target[1] - y
    ld = math.hypot(dx, dy)
    if ld < 0.1:
        return 0.0
    alpha = math.atan2(dy, dx) - math.radians(yaw_deg)
    alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
    return clamp(math.atan2(2.0 * wheel_base * math.sin(alpha), ld), -max_steer, max_steer)
