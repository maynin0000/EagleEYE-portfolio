#!/usr/bin/env python3
"""ControlVehicle 가 먹히는 조건을 찾아내는 진단 스크립트.

    python scenarios/probe_control.py --target 127.0.0.1:7789 --ego 0

이미 실행 중인 시뮬레이터에 붙어서, 차량 한 대에 여러 설정 조합을 차례로
적용하고 **실제로 속도가 붙는지**를 잰다. 시뮬을 시작하거나 차량을 만들지
않으며, 끝나면 원래 위치로 되돌린다.

키보드로는 움직이는데 ControlVehicle 은 안 먹는 상황에서, 무엇이 빠졌는지
찍어 보기 위한 도구다.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))
sys.path.insert(0, str(BASE / "scenarios"))

from follow_drunk import ACTOR, SIMULATOR, Sim, SimError, info, speed_kph, step, warn  # noqa: E402

MAP = "morai_sim_api.map.Map/"
SIM = "morai_sim_api.simulation.Simulation/"

CONTROL_MODES = [
    "none",
    "VEHICLE_CONTROL_UNSPECIFIED",
    "VEHICLE_CONTROL_AUTO_MODE",
    "VEHICLE_CONTROL_AUTO_MODE_LONGITUDINAL",
    "VEHICLE_CONTROL_AUTO_MODE_LATERAL",
    "VEHICLE_CONTROL_CRUISE_MODE",
    "VEHICLE_CONTROL_SYNCHRONOUS_MODE",
    "VEHICLE_CONTROL_KEYBOARD",
]

# (이름, ControlVehicle 에 채울 필드)
LONG_CMDS = [
    ("THROTTLE", {"long_cmd_type": "LONG_CMD_TYPE_THROTTLE", "throttle": 0.6, "brake": 0.0}),
    ("SPEED", {"long_cmd_type": "LONG_CMD_TYPE_SPEED", "velocity": 30.0}),
    ("ACCEL", {"long_cmd_type": "LONG_CMD_TYPE_ACCELERATION", "acceleration": 2.0}),
]


class Probe:
    def __init__(self, sim: Sim, args):
        self.sim = sim
        self.args = args
        self.home: dict | None = None
        self.rows: list[tuple[str, float, bool]] = []

    # ---------------------------------------------------------------- 준비
    def find_vehicle(self) -> dict:
        states = self.sim.states()
        if not states:
            states = {s["actor_info"]["id"]["value"]: s
                      for s in (self.sim.call(ACTOR + "GetAllActorsState",
                                              {"client_key": "", "vehicle": True}).get("states") or [])}
        if self.args.ego not in states:
            raise SimError(f"차량 '{self.args.ego}' 를 찾을 수 없다. 현재 목록: "
                           f"{', '.join(states) or '(없음)'}")
        return states[self.args.ego]

    def actor(self) -> dict:
        return {"id": {"value": self.args.ego}, "object_type": "OBJECT_TYPE_VEHICLE",
                "client_key": self.args.client_key}

    def report_state(self, tag: str) -> None:
        s = self.find_vehicle()
        vs = s.get("vehicle_state") or {}
        mode = self.sim.soft(ACTOR + "GetVehicleControlMode", self.actor()) or {}
        info(f"{tag} 제어모드 {mode.get('mode', '?')} · 기어 {vs.get('gear_mode', '?')} · "
             f"속도 {speed_kph(s):.1f} km/h · throttle {vs.get('throttle', 0):.2f} · "
             f"brake {vs.get('brake', 0):.2f} · steer {vs.get('steer', 0):.3f}")

    def report_network(self) -> None:
        net = self.sim.soft(ACTOR + "GetVehicleNetworkSetting", self.actor())
        if net is None:
            return
        items = net.get("items") or []
        info(f"네트워크 comm_type {net.get('comm_type', '?')} · 등록 프로토콜 {len(items)}개")
        for it in items[:12]:
            vals = " ".join(f"{v.get('type','?')}={v.get('value','')}" for v in (it.get("items") or [])[:4])
            info(f"    - {it.get('protocol', '?')}  {vals}")
        if any("GRPC" in (it.get("protocol") or "") for it in items):
            info("    → GRPC 프로토콜이 등록되어 있다")
        else:
            info("    → GRPC 프로토콜은 등록되어 있지 않다 "
                 "(참고용 — 등록 없이도 ControlVehicle 이 먹은 사례가 있다)")

    # ---------------------------------------------------------------- 시행
    def reset(self) -> None:
        if self.home is None or self.args.no_reset:
            return
        self.sim.soft(ACTOR + "SetVelocity", {"actor_info": self.actor(), "velocity": 0.0})
        self.sim.soft(ACTOR + "SetTransform", {"actor_info": self.actor(), "transform": self.home})
        time.sleep(0.5)

    def trial(self, label: str, control_mode: str, cmd: dict, key: str,
              steer: float = 0.0) -> bool:
        """설정을 적용하고 --seconds 동안 지령을 밀어 넣은 뒤 최고 속도를 잰다."""
        self.reset()
        actor = {"id": {"value": self.args.ego}, "object_type": "OBJECT_TYPE_VEHICLE",
                 "client_key": key}
        if control_mode != "none":
            self.sim.soft(ACTOR + "SetVehicleControlMode",
                          {"actor_info": actor, "mode": control_mode})
        self.sim.soft(ACTOR + "SetVehicleGear", {"actor_info": actor, "gear": "GEAR_MODE_D"})

        period = 1.0 / self.args.rate
        deadline = time.time() + self.args.seconds
        best = 0.0
        while time.time() < deadline:
            t0 = time.perf_counter()
            self.sim.soft(ACTOR + "ControlVehicle",
                          {"actor_info": actor, "steer": steer, **cmd}, timeout=period * 2)
            try:
                s = self.sim.states(timeout=period * 2).get(self.args.ego)
                if s:
                    best = max(best, speed_kph(s))
            except SimError:
                pass
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))

        moved = best > self.args.threshold
        self.rows.append((label, best, moved))
        print(f"    {'움직임' if moved else '정지  '}  {best:6.1f} km/h   {label}", flush=True)
        return moved

    # ---------------------------------------------------------------- 단계
    def stage_cmd_and_key(self) -> bool:
        step("1단계 — 지령 종류와 client_key (제어 모드는 건드리지 않음)")
        hit = False
        for name, cmd in LONG_CMDS:
            for key in dict.fromkeys([self.args.client_key, ""]):
                label = f"mode=none  {name:8s} key={key or '(빈값)'}"
                hit |= self.trial(label, "none", cmd, key)
        return hit

    def stage_control_mode(self) -> bool:
        step("2단계 — 제어 모드를 바꿔 가며 (지령은 THROTTLE)")
        cmd = dict(LONG_CMDS[0][1])
        hit = False
        for mode in CONTROL_MODES:
            if mode == "none":
                continue
            label = f"mode={mode.replace('VEHICLE_CONTROL_', ''):26s} THROTTLE"
            hit |= self.trial(label, mode, cmd, self.args.client_key)
        return hit

    def stage_network(self) -> bool:
        step("3단계 — 차량에 gRPC 네트워크를 등록한 뒤 재시도")
        res = self.sim.soft(ACTOR + "SetVehicleNetwork", {
            "actor_info": self.actor(),
            "enabled": True,
            "comm_type": "NETWORK_COMM_TYPE_TCP",
            "frame_rate": int(self.args.rate),
            "protocol_settings": {
                "comm_type": "NETWORK_COMM_TYPE_TCP",
                "items": [{"protocol": "PUBSUB_TYPE_GRPC", "items": []}],
            },
            "ip_settings": [],
        })
        if res is None:
            warn("SetVehicleNetwork 가 거부됐다. 이 단계는 건너뛴다")
            return False
        self.report_network()
        hit = False
        for mode in ("none", "VEHICLE_CONTROL_AUTO_MODE"):
            label = f"network=GRPC  mode={mode.replace('VEHICLE_CONTROL_', ''):16s} THROTTLE"
            hit |= self.trial(label, mode, dict(LONG_CMDS[0][1]), self.args.client_key)
        return hit

    def stage_alt_rpc(self) -> bool:
        """ControlVehicle 말고 다른 경로로도 움직이는지 본다."""
        step("4단계 — 다른 RPC 로 움직이는지 (원인 구분용)")
        self.reset()
        self.sim.soft(ACTOR + "SetVelocity", {"actor_info": self.actor(), "velocity": 30.0})
        time.sleep(1.5)
        v = speed_kph(self.find_vehicle())
        ok = v > self.args.threshold
        print(f"    {'움직임' if ok else '정지  '}  {v:6.1f} km/h   SetVelocity(30)", flush=True)
        self.rows.append(("SetVelocity(30) — ControlVehicle 아님", v, ok))
        if ok:
            info("→ 액터 지정(id·client_key)은 맞다")
        else:
            info("→ SetVelocity 는 이 빌드에서 물리엔진에 물리지 않는 듯하다. "
                 "1단계에서 하나라도 먹혔다면 액터 지정 문제는 아니다")
        return ok


def main() -> int:
    p = argparse.ArgumentParser(
        description="ControlVehicle 이 먹히는 조건 찾기 (실행 중인 시뮬레이터에 붙는다)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--target", default="127.0.0.1:7789")
    p.add_argument("--ego", default="0", help="시험할 차량 ID")
    p.add_argument("--client-key", default="eagleeye", help="actor_info.client_key")
    p.add_argument("--seconds", type=float, default=3.0, help="한 조합을 밀어 넣는 시간(초)")
    p.add_argument("--rate", type=float, default=20.0, help="지령 주기(Hz)")
    p.add_argument("--threshold", type=float, default=1.0, help="움직였다고 볼 속도(km/h)")
    p.add_argument("--stage", default="all",
                   choices=["all", "cmd", "mode", "network", "alt"], help="특정 단계만 실행")
    p.add_argument("--no-reset", action="store_true", help="시행마다 위치를 되돌리지 않는다")
    p.add_argument("--timeout", type=float, default=15.0)
    args = p.parse_args()

    sim = Sim(args.target, args.client_key, args.timeout)
    probe = Probe(sim, args)
    try:
        step("연결 · 현재 상태")
        if not sim.conn.ping(args.target, timeout=10.0):
            raise SimError(f"{args.target} 에 붙을 수 없다")
        info(f"시뮬레이터 {sim.call(SIMULATOR + 'GetSimulatorVersion').get('value')}")
        s = probe.find_vehicle()
        probe.home = s["transform"]
        loc = probe.home["location"]
        info(f"차량 '{args.ego}' 위치 ({loc['x']:.1f}, {loc['y']:.1f}) "
             f"heading {probe.home['rotation']['z']:.1f}°")
        probe.report_state("시작 —")
        probe.report_network()

        run = args.stage
        if run == "all":
            if not probe.stage_cmd_and_key():
                probe.stage_control_mode() or probe.stage_network()
            probe.stage_alt_rpc()
        elif run == "cmd":
            probe.stage_cmd_and_key()
        elif run == "mode":
            probe.stage_control_mode()
        elif run == "network":
            probe.stage_network()
        elif run == "alt":
            probe.stage_alt_rpc()

        step("결과")
        wins = [r for r in probe.rows if r[2]]
        if wins:
            info("움직인 조합:")
            for label, v, _ in sorted(wins, key=lambda r: -r[1]):
                info(f"   {v:6.1f} km/h   {label}")
            best = max(wins, key=lambda r: r[1])[0]
            for name in ("THROTTLE", "SPEED", "ACCEL"):
                if name in best:
                    info(f"→ follow_drunk.py 에 --long-cmd {name.lower()} 로 넘길 것")
                    break
        else:
            warn("어떤 조합에서도 움직이지 않았다.")
            info("확인할 것:")
            info("  · 시뮬레이터 화면에서 해당 차량이 선택/활성 상태인가")
            info("  · Network Settings 에 gRPC 항목이 있는가 (위 '네트워크' 줄 참고)")
            info("  · 시뮬레이션이 일시정지(Pause) 상태는 아닌가")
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
