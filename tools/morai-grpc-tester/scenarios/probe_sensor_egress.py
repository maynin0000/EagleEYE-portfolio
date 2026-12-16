#!/usr/bin/env python3
"""카메라 · LiDAR · RADAR 원본이 이 빌드에서 **어떤 경로로 나오는지** 실측한다.

    python scenarios/probe_sensor_egress.py --target 127.0.0.1:7789 --ego 0

디스크립터를 읽어 확인한 사실부터 —

  · `Sensor/GetSensorData` 의 응답 메시지에는 `ground_truth` 필드밖에 없다.
    즉 **영상·포인트클라우드·레이더 트랙을 gRPC 로 받을 방법이 없다.**
  · `Sensor/AddSensor` 는 타입과 부착 위치만 받는다. 해상도·화각·포트·토픽을
    지정할 수 없다.

그래서 남는 후보가 세 개다. 어느 것이 실제로 되는지는 문서로 알 수 없어서 이
스크립트가 직접 두드려 본다. 실행 중인 시뮬레이터에 붙기만 하고,
`Simulation/Start` · `Stop` 은 호출하지 않는다.

  1단계 정보    무엇이 붙어 있고 시뮬레이터가 파일을 어디에 쓰는가
  2단계 구성파일 `LoadSensorFile` 로 센서 구성을 통째로 올릴 수 있는가
  3단계 파일저장 `SetSensorCaptureMode` + `SaveSensorData` 가 실제로 파일을 만드는가
  4단계 UDP     `sensor_revise.json` 의 포트로 패킷이 실제로 오는가
  5단계 GT      `GetSensorData` 가 GROUNDTRUTH 센서에서 객체 목록을 주는가

마지막에 `collect_suspect.py` 에 넘길 `--capture` 값을 찍어 준다.
"""
from __future__ import annotations

import argparse
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import simlib as S  # noqa: E402
from collect_suspect import load_sensor_config  # noqa: E402
from simlib import ACTOR, SENSOR, SIMULATOR, SimError  # noqa: E402

HERE = Path(__file__).resolve().parent
LOOPBACK = {"127.0.0.1", "localhost", "::1"}


def snapshot(d: Path) -> dict:
    """디렉터리의 파일 → 크기. SaveSensorData 전후를 비교하는 데 쓴다."""
    if not d.exists():
        return {}
    out = {}
    for p in d.rglob("*"):
        if p.is_file():
            try:
                out[str(p.relative_to(d))] = p.stat().st_size
            except OSError:
                pass
    return out


def diff(before: dict, after: dict) -> list:
    return sorted([f"{k} ({v} B)" for k, v in after.items()
                   if k not in before or before[k] != v])


# ────────────────────────────────────────────────────────── 1단계
def stage_info(sim: S.Sim, args, declared: list) -> list:
    S.step("1단계 — 붙어 있는 센서 · 시뮬레이터 데이터 경로")
    ver = sim.soft(SIMULATOR + "GetSimulatorVersion") or {}
    S.info(f"시뮬레이터 버전 : {ver.get('value', '?')}")
    dp = sim.soft(SIMULATOR + "GetDataPath") or {}
    if dp.get("value"):
        S.info(f"데이터 경로 : {dp['value']}")
        S.info("  → SaveSensorData 가 파일을 쓰는 기본 위치일 가능성이 높다")
    else:
        S.warn("GetDataPath 가 비어 있다")

    got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.ego)) or {}
    have = got.get("values") or []
    S.info(f"Ego {args.ego} 에 붙은 센서 {len(have)}개")
    for v in have:
        S.info(f"  id={((v.get('sensor_id') or {}).get('value'))!r} "
               f"type={v.get('sensor_type')}")
    S.info(f"구성 파일에 선언된 센서 {len(declared)}개 : "
           + ", ".join(s["type"].replace("SENSOR_TYPE_", "") for s in declared))

    net = sim.soft(ACTOR + "GetVehicleNetworkSetting", sim.actor(args.ego)) or {}
    protos = ", ".join(i.get("protocol", "?") for i in (net.get("items") or []))
    S.info(f"차량 네트워크 프로토콜 등록 : {protos or '(없음)'}")

    if not have and args.add_sensors:
        S.info("센서가 없으니 구성 파일의 위치로 AddSensor 를 시도한다 (--add-sensors)")
        for sn in declared:
            sim.soft(SENSOR + "AddSensor", {
                "vehicle_id": sim.actor(args.ego),
                "sensor_type": sn["type"],
                "transform": {"location": sn["location"], "rotation": sn["rotation"]},
            })
        sim.soft(SENSOR + "AddSensor", {
            "vehicle_id": sim.actor(args.ego),
            "sensor_type": "SENSOR_TYPE_GROUNDTRUTH",
            "transform": {"location": {"x": 0.0, "y": 0.0, "z": 1.0},
                          "rotation": {"x": 0.0, "y": 0.0, "z": 0.0}},
        })
        got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.ego)) or {}
        have = got.get("values") or []
        S.info(f"부착 후 {len(have)}개")
    elif not have:
        S.warn("붙은 센서가 없다. --add-sensors 를 주면 구성 파일 위치로 부착해 본다")
    return have


# ────────────────────────────────────────────────────────── 2단계
def stage_file(sim: S.Sim, args, before: list) -> tuple[bool, str]:
    S.step("2단계 — 센서 구성 파일 로드 (LoadSensorFile)")
    cands = [c for c in (args.sensor_setting_name, args.sensor_file.stem,
                         args.sensor_file.name, str(args.sensor_file)) if c]
    S.info("후보 이름: " + ", ".join(repr(c) for c in cands))
    S.warn("이 호출은 차량의 센서 구성을 갈아치울 수 있다. 시연 중이면 건너뛸 것")
    for name in cands:
        res = sim.soft(SENSOR + "LoadSensorFile", {"value": name})
        got = sim.soft(SENSOR + "GetSensorInfos", sim.actor(args.ego)) or {}
        have = got.get("values") or []
        mark = "성공" if res is not None else "거부"
        S.info(f"  {name!r} → {mark} · 센서 {len(before)}개 → {len(have)}개")
        if res is not None and len(have) != len(before):
            S.info(f"  이 이름이 먹는다: --sensor-setting-name {name!r}")
            return True, name
    S.warn("어떤 이름으로도 센서 목록이 바뀌지 않았다")
    S.info("  MORAI GUI 에서 센서 구성을 저장한 뒤 그 이름을 --sensor-setting-name 으로 줄 것")
    return False, ""


# ────────────────────────────────────────────────────────── 3단계
def stage_save(sim: S.Sim, args, have: list) -> bool:
    S.step("3단계 — 파일 저장 (SetSensorCaptureMode + SaveSensorData)")
    host = args.target.rsplit(":", 1)[0]
    local = host in LOOPBACK
    out = args.save_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if not local:
        S.warn(f"시뮬레이터가 {host} 에 있다. 파일은 그쪽 디스크에 생기므로 "
               f"여기서는 확인할 수 없다 — PC-A 의 {out} 를 직접 볼 것")

    ids = [(v.get("sensor_id") or {}).get("value") for v in have]
    ids = [i for i in ids if i]
    for sid in ids:
        sim.soft(SENSOR + "SetSensorCaptureMode",
                 {"sensor_id": {"value": sid}, "is_sensor_capture_mode_on": True})
    S.info(f"캡처 모드 ON — 센서 {len(ids)}개")
    mode = sim.soft(SENSOR + "GetSensorCaptureMode", {"value": ids[0]}) if ids else None
    if mode is not None:
        S.info(f"GetSensorCaptureMode 응답 : {mode}")

    before = snapshot(out)
    made = []
    for i in range(args.save_count):
        res = sim.soft(SENSOR + "SaveSensorData", {
            "is_custom_file_name": True,
            "custom_file_name": f"probe{i:03d}",
            "file_dir": str(out),
        }, timeout=max(args.timeout, 10.0))
        if res is None:
            S.warn(f"SaveSensorData {i} 회차 거부됨")
        time.sleep(args.save_interval)
    if local:
        made = diff(before, snapshot(out))

    # 시뮬레이터 기본 데이터 경로에도 떨어졌는지 본다
    dp = (sim.soft(SIMULATOR + "GetDataPath") or {}).get("value") or ""
    extra = []
    if local and dp:
        dpath = Path(dp)
        if dpath.exists():
            extra = diff({}, snapshot(dpath))[:10]

    for sid in ids:
        sim.soft(SENSOR + "SetSensorCaptureMode",
                 {"sensor_id": {"value": sid}, "is_sensor_capture_mode_on": False})
    S.info("캡처 모드 OFF 로 되돌림")

    if made:
        S.info(f"{out} 에 파일 {len(made)}개 생김:")
        for f in made[:12]:
            S.info(f"  {f}")
        return True
    if not local:
        S.info("판정 보류 — 원격이라 확인 불가")
        return False
    S.warn(f"{out} 에 새 파일이 없다")
    if extra:
        S.info(f"참고 — 시뮬레이터 데이터 경로에는 파일이 있다 ({len(extra)}개 표시):")
        for f in extra:
            S.info(f"  {f}")
        S.info("  file_dir 이 무시되고 기본 경로에 쓰는 빌드일 수 있다")
    return False


# ────────────────────────────────────────────────────────── 4단계
def stage_udp(sim: S.Sim, args, declared: list) -> dict:
    S.step(f"4단계 — 센서 UDP 포트 수신 확인 ({args.udp_seconds:.0f}초)")
    ports = []
    for sn in declared:
        udp = sn.get("udp") or {}
        for which in ("destinationPort", "hostPort"):
            p = udp.get(which)
            if p:
                ports.append((f"{sn['type'].replace('SENSOR_TYPE_', '')}-"
                              f"{sn['unique_id']}/{which}", int(p)))
    seen, uniq = set(), []
    for tag, p in ports:
        if p not in seen:
            seen.add(p)
            uniq.append((tag, p))
        else:
            S.info(f"  {tag} 포트 {p} — 이미 듣는 중이라 생략")
    S.info("듣는 포트: " + ", ".join(f"{t}:{p}" for t, p in uniq))
    S.warn("이 포트를 우리가 점유하면 같은 포트를 쓰는 ROS 브리지 등은 못 받는다")

    result: dict = {}
    stop = threading.Event()

    def pump(tag, port):
        try:
            sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sk.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
            sk.settimeout(0.4)
            sk.bind((args.udp_bind, port))
        except OSError as exc:
            result[tag] = {"port": port, "error": str(exc)}
            return
        n, total, first = 0, 0, b""
        while not stop.is_set():
            try:
                data = sk.recv(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            if not n:
                first = data[:24]
            n += 1
            total += len(data)
        sk.close()
        result[tag] = {"port": port, "packets": n, "bytes": total,
                       "head": first.hex(), "head_ascii": _printable(first)}

    threads = [threading.Thread(target=pump, args=(t, p), daemon=True) for t, p in uniq]
    for th in threads:
        th.start()
    deadline = time.time() + args.udp_seconds
    while time.time() < deadline:
        S.waiting(deadline - time.time(), args.udp_seconds, "UDP 수신 대기")
        time.sleep(0.5)
    stop.set()
    for th in threads:
        th.join(timeout=1.0)
    S.clear_line()

    for tag, r in sorted(result.items()):
        if "error" in r:
            S.warn(f"{tag} :{r['port']} 바인드 실패 — {r['error']}")
        elif r["packets"]:
            S.info(f"{tag} :{r['port']} — {r['packets']}패킷 {r['bytes'] / 1024:.1f} KiB "
                   f"({r['packets'] / args.udp_seconds:.1f}/s) 머리 {r['head_ascii']!r}")
        else:
            S.info(f"{tag} :{r['port']} — 수신 없음")
    return result


def _printable(b: bytes) -> str:
    return "".join(chr(c) if 32 <= c < 127 else "." for c in b)


# ────────────────────────────────────────────────────────── 5단계
def stage_gt(sim: S.Sim, args, have: list) -> bool:
    S.step("5단계 — GetSensorData (GROUNDTRUTH)")
    gt = next((v for v in have if v.get("sensor_type") == "SENSOR_TYPE_GROUNDTRUTH"), None)
    if not gt:
        S.warn("GROUNDTRUTH 센서가 없다. --add-sensors 로 붙여 볼 것")
        return False
    sim.soft(SENSOR + "SetSensorSetting", {
        "sensor_info": gt,
        "gt_sensor": {
            "shape_type": "GT_SHAPE_CONE",
            "cone_setting": {"segments": 16, "vertical_fov": 30.0,
                             "horizontal_fov": args.gt_fov, "range_min": 0.0,
                             "range_max": args.gt_range, "resolution": 1},
            "filter": ["GT_OBSTACLE_OBJ_VEHICLE", "GT_OBSTACLE_OBJ_EGOVEHICLE",
                       "GT_OBSTACLE_OBJ_PEDESTRIAN"],
            "max_count": 32, "viz_range": False,
        },
    })
    best = 0
    for _ in range(args.gt_tries):
        got = sim.soft(SENSOR + "GetSensorData", gt) or {}
        objs = (got.get("ground_truth") or {}).get("data") or []
        best = max(best, len(objs))
        if objs:
            o = objs[0]
            S.info(f"객체 {len(objs)}개. 첫 항목 — id={(o.get('id') or {}).get('value')!r} "
                   f"type={o.get('type')} name={o.get('name')!r} "
                   f"heading={o.get('heading')} pos={o.get('position')} "
                   f"vel={o.get('velocity')} size={o.get('size')}")
            break
        time.sleep(0.3)
    if best:
        S.info("GT 센서 경로는 쓸 수 있다 (PATROL 시야 기준 객체 목록)")
        return True
    S.warn("객체가 하나도 안 나왔다. 시야 안에 차량이 있는지, 범위·필터가 맞는지 확인할 것")
    return False


# ────────────────────────────────────────────────────────── 진입점
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="MORAI SIM — 센서 원본 반출 경로 실측 프로브",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--target", default="127.0.0.1:7789", help="시뮬레이터 gRPC 주소")
    p.add_argument("--ego", default="0", help="검사할 차량 ID")
    p.add_argument("--client-key", default="eagleeye-47", help="actor_info.client_key")
    p.add_argument("--sensor-file", type=Path,
                   default=HERE / "sensors" / "sensor_revise.json",
                   help="센서 구성 JSON")
    p.add_argument("--sensor-setting-name", default="",
                   help="2단계에서 먼저 시도할 구성 파일 이름")
    p.add_argument("--stage", default="all",
                   choices=["all", "info", "file", "save", "udp", "gt"],
                   help="한 단계만 실행")
    p.add_argument("--add-sensors", action="store_true",
                   help="붙은 센서가 없으면 구성 파일의 위치로 AddSensor 한다")
    p.add_argument("--save-dir", type=Path,
                   default=Path("./sensor_probe"), help="3단계 저장 대상 디렉터리")
    p.add_argument("--save-count", type=int, default=3, help="3단계 SaveSensorData 호출 횟수")
    p.add_argument("--save-interval", type=float, default=0.4, help="3단계 호출 간격(초)")
    p.add_argument("--udp-seconds", type=float, default=6.0, help="4단계 수신 관찰 시간(초)")
    p.add_argument("--udp-bind", default="0.0.0.0", help="4단계 바인드 주소")
    p.add_argument("--gt-range", type=float, default=150.0, help="GT 센서 유효거리(m)")
    p.add_argument("--gt-fov", type=float, default=120.0, help="GT 센서 수평 화각(deg)")
    p.add_argument("--gt-tries", type=int, default=10, help="GT 조회 재시도 횟수")
    p.add_argument("--timeout", type=float, default=15.0, help="gRPC 타임아웃(초)")
    p.add_argument("--connect-timeout", type=float, default=60.0,
                   help="시뮬레이터 응답을 기다리는 시간(초)")
    return p


def main() -> int:
    args = build_parser().parse_args()
    declared, cam = load_sensor_config(args.sensor_file)

    print(f"대상 {args.target} · Ego {args.ego} · 구성 {args.sensor_file.name}")
    if cam:
        print(f"카메라 선언값 {cam['width']}×{cam['height']} · FOV {cam['fov_deg']:.0f}° · "
              f"f {cam['focal_length_px']:.0f} px "
              f"(AddSensor 로는 넣을 수 없는 값들이다)")

    sim = S.Sim(args.target, args.client_key, args.timeout)
    verdict: dict = {}
    code = 0
    try:
        S.wait_ready(sim, args.connect_timeout)
        S.clear_line()
        have = stage_info(sim, args, declared)
        run = args.stage
        if run == "file":
            verdict["file"] = stage_file(sim, args, have)
        elif run == "all":
            # LoadSensorFile 은 차량의 센서 구성을 통째로 갈아치운다. 나머지 단계의
            # 결과를 흐리게 만들므로 all 에서는 돌리지 않는다.
            S.info("2단계(LoadSensorFile)는 센서 구성을 갈아치우므로 all 에서 제외한다 "
                   "— 필요하면 --stage file 로 따로 실행할 것")
        if run in ("all", "save"):
            verdict["save"] = (stage_save(sim, args, have), "")
        if run in ("all", "udp"):
            r = stage_udp(sim, args, declared)
            live = [t for t, v in r.items() if v.get("packets")]
            verdict["udp"] = (bool(live), ", ".join(live))
        if run in ("all", "gt"):
            verdict["gt"] = (stage_gt(sim, args, have), "")

        S.step("판정")
        for key, label in (("file", "센서 구성 파일 로드"), ("save", "SaveSensorData 파일 생성"),
                           ("udp", "센서 UDP 수신"), ("gt", "GROUNDTRUTH gRPC")):
            if key in verdict:
                ok, note = verdict[key]
                S.info(f"{label:24s} {'○ 됨' if ok else '× 안 됨'}"
                       + (f"  ({note})" if note else ""))
        if verdict.get("save", (False,))[0]:
            cap = "save"
        elif verdict.get("udp", (False,))[0]:
            cap = "udp"
        else:
            cap = "none"
        S.info("")
        S.info(f"collect_suspect.py 에 넘길 값 :  --capture {cap}")
        if cap == "none":
            S.info("  카메라·LiDAR·RADAR 원본은 이 경로들로는 못 받는다. MORAI GUI 의")
            S.info("  Network Settings 에서 ROS/ROS2 브리지를 켜고 ros2 측에서 받는 것이")
            S.info("  남은 경로다 (docs/spec/06-토픽인터페이스ICD.md 참고).")
        if verdict.get("file", (False, ""))[1]:
            S.info(f"                        --sensor-setting-name "
                   f"{verdict['file'][1]!r}")
    except KeyboardInterrupt:
        print("\n    중단 요청됨")
    except SimError as exc:
        print(f"\n실패: {exc}", file=sys.stderr)
        code = 1
    finally:
        sim.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
