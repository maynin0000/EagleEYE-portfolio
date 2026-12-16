#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""설정 파일 선택·겹쳐쓰기·경로 코드가 맞게 풀리는지 확인한다. 시뮬레이터 없이 돈다.

S15P21A205-69. Config 는 싱글턴이라 한 프로세스에서 조건을 바꿔 가며 부를 수
없다. 조건마다 하위 프로세스를 새로 띄운다.

    python3 ros2/scripts/check_config.py
"""
import json
import os
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
DEFAULT_CONFIG = os.path.join(PACKAGE, "morai_standard", "autonomous_driving", "config", "config.json")
ROUTE_B_SCENARIO = os.path.join(REPO, "ros2", "scenarios", "route_b.json")

# 하위 프로세스에서 Config 를 만들고 필요한 값만 JSON 으로 내보낸다.
PROBE = r"""
import json, sys
sys.path.insert(0, %r)
from morai_standard.autonomous_driving.config.config import Config
try:
    c = Config()
except Exception as e:
    print(json.dumps({"error": "%%s: %%s" %% (type(e).__name__, e)}, ensure_ascii=False))
    sys.exit(0)
m = c["map"]
print(json.dumps({
    "mgeo": m.get("mgeo"),
    "is_closed_path": m.get("is_closed_path"),
    "use_mgeo_path": m.get("use_mgeo_path"),
    "max_velocity": c["planning"]["velocity_profile"]["max_velocity"],
    "road_friction": c["planning"]["velocity_profile"]["road_friction"],
    "lattice_keys": len(c["planning"].get("lattice_planner") or {}),
    "source": c.config_source,
}, ensure_ascii=False))
""" % PACKAGE

failures = []


def probe(env_extra):
    env = dict(os.environ)
    env.pop("MORAI_CONFIG", None)
    env.pop("MORAI_SCENARIO", None)
    env["MORAI_VEHICLE_SPEC"] = "0"          # 시뮬에 묻지 않는다. 여기서 볼 것이 아니다
    env.update(env_extra)
    out = subprocess.run([sys.executable, "-c", PROBE], env=env,
                         capture_output=True, text=True, timeout=60)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        return {"error": (out.stderr.strip().splitlines() or ["출력 없음"])[-1]}
    return json.loads(lines[-1])


def check(name, ok, detail):
    print("  [%s] %-40s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def write_tmp(obj):
    f = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8")
    json.dump(obj, f, ensure_ascii=False)
    f.close()
    return f.name


def main():
    tmp_files = []
    try:
        print("기본 (환경변수 없음) — 기존 주행과 같아야 한다")
        r = probe({})
        m = r.get("mgeo") or {}
        check("오류 없이 로드", "error" not in r, r.get("error", ""))
        check("ROUTE_A 로 풀림", (r.get("source") or {}).get("route") == "ROUTE_A",
              "route=%s" % (r.get("source") or {}).get("route"))
        check("노드가 예전 설정과 같다",
              m.get("start_node") == "A119AR140249" and m.get("end_node") == "A119AR140241",
              "%s -> %s" % (m.get("start_node"), m.get("end_node")))
        check("공통값 point_spacing 이 남아 있다", m.get("point_spacing") == 0.5,
              "point_spacing=%s" % m.get("point_spacing"))
        check("close_loop·is_closed_path 가 맞는다",
              m.get("close_loop") is True and r.get("is_closed_path") is True,
              "close_loop=%s is_closed_path=%s" % (m.get("close_loop"), r.get("is_closed_path")))
        check("시나리오 없음이 기록된다", (r.get("source") or {}).get("scenario") is None,
              "scenario=%s" % (r.get("source") or {}).get("scenario"))

        print()
        print("MORAI_SCENARIO=ros2/scenarios/route_b.json")
        r = probe({"MORAI_SCENARIO": ROUTE_B_SCENARIO})
        m = r.get("mgeo") or {}
        check("ROUTE_B 로 풀림",
              m.get("start_node") == "A119AR140083" and m.get("end_node") == "A119AR140194",
              "%s -> %s" % (m.get("start_node"), m.get("end_node")))
        check("시나리오 경로가 기록된다",
              (r.get("source") or {}).get("scenario", "") .endswith("route_b.json"),
              os.path.basename(str((r.get("source") or {}).get("scenario"))))
        check("다른 설정은 그대로다 (회피 15키)", r.get("lattice_keys") == 15,
              "lattice 키 %s개" % r.get("lattice_keys"))

        print()
        print("깊은 병합 — 한 값만 바꾼 시나리오")
        path = write_tmp({"planning": {"velocity_profile": {"max_velocity": 40.0}}})
        tmp_files.append(path)
        r = probe({"MORAI_SCENARIO": path})
        check("바꾼 값이 먹는다", r.get("max_velocity") == 40.0,
              "max_velocity=%s" % r.get("max_velocity"))
        check("형제 값이 날아가지 않는다", r.get("road_friction") == 0.15,
              "road_friction=%s" % r.get("road_friction"))

        print()
        print("없는 경로 코드")
        path = write_tmp({"map": {"route": "ROUTE_Z"}})
        tmp_files.append(path)
        r = probe({"MORAI_SCENARIO": path})
        err = r.get("error", "")
        check("기동 시점에 실패한다", err.startswith("ValueError"), err[:60])
        check("가능한 코드를 알려준다", "ROUTE_A" in err and "ROUTE_B" in err, err[-40:])

        print()
        print("route 가 없는 옛 설정 — mgeo 를 그대로 써야 한다")
        with open(DEFAULT_CONFIG, encoding="utf-8") as f:
            legacy = json.load(f)
        legacy["map"].pop("route")
        legacy["map"].pop("routes")
        legacy["map"]["mgeo"] = {"start_node": "A119AR140083", "end_node": "A119AR140194",
                                 "close_loop": True, "point_spacing": 0.5}
        path = write_tmp(legacy)
        tmp_files.append(path)
        r = probe({"MORAI_CONFIG": path})
        m = r.get("mgeo") or {}
        check("MORAI_CONFIG 파일을 읽는다", (r.get("source") or {}).get("config", "") == os.path.realpath(path),
              os.path.basename(str((r.get("source") or {}).get("config"))))
        check("mgeo 를 그대로 쓴다", m.get("start_node") == "A119AR140083",
              "start_node=%s" % m.get("start_node"))
        check("경로 코드는 없음으로 기록된다", (r.get("source") or {}).get("route") is None,
              "route=%s" % (r.get("source") or {}).get("route"))
    finally:
        for path in tmp_files:
            os.unlink(path)

    print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
