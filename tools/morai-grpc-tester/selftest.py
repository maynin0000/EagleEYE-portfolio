#!/usr/bin/env python3
"""목 서버 + HTTP API 를 함께 띄워 전체 경로를 확인하는 자체 점검.

    python selftest.py

시뮬레이터 없이 돌아가며, 카탈로그 조회 · 템플릿 생성 · gRPC 호출 · 일괄 점검을
차례로 검사한다. 종료 코드 0 이면 통과.
"""
from __future__ import annotations

import json
import socket
import sys
import threading
import urllib.request
from concurrent import futures
from http.server import ThreadingHTTPServer

import grpc

import app as app_mod
import catalog as catalog_mod
import mock_server

FAILS: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'PASS' if cond else 'FAIL'}  {name}{'  ' + detail if detail and not cond else ''}")
    if not cond:
        FAILS.append(name)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def http_get(url: str):
    with urllib.request.urlopen(url, timeout=10) as r:
        return json.loads(r.read())


def http_post(url: str, body: dict):
    req = urllib.request.Request(
        url, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read())


def main() -> int:
    cat = app_mod.load_catalog({"type": "descriptor", "value": str(app_mod.DEFAULT_DESC)})
    print(f"[1] 디스크립터: {cat.stats()}")
    check("서비스 1개 이상", cat.stats()["services"] > 0)
    check("RPC 50개 이상", cat.stats()["methods"] >= 50)

    # 모든 요청 메시지의 템플릿이 실제로 파싱되는지 확인
    from google.protobuf import json_format

    bad = []
    for svc in cat.services:
        for m in svc["methods"]:
            tpl = cat.describe(m["input_type"])["template"]
            try:
                json_format.ParseDict(tpl, cat.message_class(m["input_type"])())
            except Exception as exc:
                bad.append(f"{m['key']}: {exc}")
    check(f"전체 {cat.stats()['methods']}개 RPC 템플릿 왕복", not bad, "; ".join(bad[:3]))

    # 폼 UI 가 기대하는 스키마 모양 (kind/type/default 가 모두 있어야 그릴 수 있다)
    def walk(nodes, where):
        for n in nodes:
            if not {"kind", "type", "name"} <= set(n) or "default" not in n:
                bad.append(f"{where}.{n.get('name')}: 필드 누락")
            if n["kind"] == "enum" and not n.get("enum"):
                bad.append(f"{where}.{n['name']}: enum 후보 없음")
            if n["kind"] == "map" and "map_value" not in n:
                bad.append(f"{where}.{n['name']}: map 값 타입 없음")
            walk(n.get("fields") or [], f"{where}.{n['name']}")

    bad = []
    for svc in cat.services:
        for m in svc["methods"]:
            walk(cat.describe(m["input_type"])["schema"], m["input_type"])
    check("스키마 노드 형식", not bad, "; ".join(bad[:3]))

    # 설명(docs.json)
    docs = app_mod._json_file(app_mod.DOCS, "docs")
    bad = []
    for name in docs.get("services", {}):
        if name not in {s["full_name"] for s in cat.services}:
            bad.append(f"없는 서비스: {name}")
    for key in docs.get("methods", {}):
        try:
            cat.method(key)
        except KeyError:
            bad.append(f"없는 RPC: {key}")
    for name in docs.get("messages", {}):
        try:
            cat.pool.FindMessageTypeByName(name)
        except KeyError:
            bad.append(f"없는 메시지: {name}")
    for path in docs.get("fields", {}):
        msg_name, _, field = path.rpartition(".")
        try:
            desc = cat.pool.FindMessageTypeByName(msg_name)
        except KeyError:
            bad.append(f"없는 메시지: {path}")
            continue
        if field not in desc.fields_by_name:
            bad.append(f"없는 필드: {path}")
    check("docs.json 키 유효", not bad, "; ".join(bad[:3]))

    stats = cat.stats()
    check(f"RPC 설명 {stats['documented']}/{stats['methods']}", stats["documented"] == stats["methods"])

    # 프리셋 검증
    presets = app_mod.presets()
    bad = []
    for key, items in presets.items():
        if key.startswith("_"):
            continue
        try:
            method = cat.method(key)
        except KeyError as exc:
            bad.append(str(exc))
            continue
        for item in items:
            try:
                json_format.ParseDict(item["payload"], cat.message_class(method["input_type"])())
            except Exception as exc:
                bad.append(f"{key}/{item['name']}: {exc}")
    check("presets.json 유효", not bad, "; ".join(bad[:3]))

    # 목 gRPC 서버
    grpc_port = free_port()
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    server.add_generic_rpc_handlers(mock_server.make_handler(cat, verbose=False))
    server.add_insecure_port(f"127.0.0.1:{grpc_port}")
    server.start()
    target = f"127.0.0.1:{grpc_port}"
    print(f"[2] 목 gRPC 서버: {target}")

    # 테스터 HTTP 서버
    app_mod.STATE["catalog"] = cat
    app_mod.STATE["target"] = target
    ui_port = free_port()
    httpd = ThreadingHTTPServer(("127.0.0.1", ui_port), app_mod.Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{ui_port}"
    print(f"[3] 테스터 HTTP: {base}")

    try:
        cat_res = http_get(base + "/api/catalog")
        check("GET /api/catalog", cat_res["stats"]["methods"] == cat.stats()["methods"])

        key = "morai_sim_api.simualtor.Simulator/GetSimulatorVersion"
        m_res = http_get(base + "/api/method?key=" + urllib.parse.quote(key))
        check("GET /api/method", m_res["method"]["path"] == "/morai_sim_api.simualtor.Simulator/GetSimulatorVersion")

        check("POST /api/ping", http_post(base + "/api/ping", {"target": target})["ok"])

        out = http_post(base + "/api/invoke", {"target": target, "method": key, "payload": {}})
        check("unary 호출", out.get("ok") and out["responses"][0].get("value", "").startswith("MOCK"),
              json.dumps(out, ensure_ascii=False)[:200])

        ctrl = "morai_sim_api.actor.Actor/ControlVehicle"
        payload = presets[ctrl][0]["payload"]
        out = http_post(base + "/api/invoke", {"target": target, "method": ctrl, "payload": payload})
        check("중첩 메시지 호출(ControlVehicle)", out.get("ok") and out["responses"][0]["status"] == "STATUS_CODE_SUCCESS",
              json.dumps(out, ensure_ascii=False)[:200])

        out = http_post(base + "/api/invoke", {"target": target, "method": ctrl, "payload": {"없는필드": 1}})
        check("잘못된 JSON 거부", out.get("ok") is False and "INVALID" in str(out.get("code")),
              json.dumps(out, ensure_ascii=False)[:200])

        keys = [m["key"] for s in cat.services for m in s["methods"] if m["name"].startswith("Get")]
        out = http_post(base + "/api/smoke", {"target": target, "methods": keys, "timeout": 5})
        oks = sum(1 for r in out["rows"] if r["ok"])
        check(f"일괄 점검 {oks}/{len(keys)} 성공", oks == len(keys),
              json.dumps([r for r in out["rows"] if not r["ok"]][:2], ensure_ascii=False)[:200])

        html = urllib.request.urlopen(base + "/", timeout=5).read().decode("utf-8")
        check("UI 정적 파일 서빙", "gRPC 메시지 테스터" in html)
    finally:
        httpd.shutdown()
        server.stop(0)
        app_mod.STATE["conn"].close()

    print()
    if FAILS:
        print(f"실패 {len(FAILS)}건: {', '.join(FAILS)}")
        return 1
    print("전체 통과")
    return 0


if __name__ == "__main__":
    import urllib.parse  # noqa: E402

    sys.exit(main())
