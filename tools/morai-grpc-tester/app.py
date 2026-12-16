#!/usr/bin/env python3
"""MORAI SIM gRPC 메시지 테스터.

브라우저 UI + 범용 gRPC 호출기. 표준 라이브러리 HTTP 서버만 쓰므로
grpcio / protobuf 외 추가 의존성이 없다.

    python app.py                      # http://127.0.0.1:8800
    python app.py --target 10.0.0.5:7789
    python app.py --proto-dir ../protos
    python app.py --list               # 서비스/RPC 목록만 출력하고 종료
    python app.py --describe morai_sim_api.actor.VehicleCtrlCmd
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import catalog as catalog_mod
import client as client_mod

BASE = Path(__file__).parent
STATIC = BASE / "static"
DEFAULT_DESC = BASE / "descriptors" / "morai.desc"
PRESETS = BASE / "presets.json"
DOCS = BASE / "docs.json"

STATE = {
    "catalog": None,          # catalog_mod.Catalog
    "conn": client_mod.Connection(),
    "target": "127.0.0.1:7789",
    "lock": threading.Lock(),
}


# ------------------------------------------------------------------ 카탈로그
def load_catalog(args_source: dict) -> catalog_mod.Catalog:
    kind = args_source.get("type", "descriptor")
    value = args_source.get("value") or ""
    if kind == "proto_dir":
        cat = catalog_mod.load_proto_dir(value)
    elif kind == "reflection":
        cat = catalog_mod.load_reflection(value or STATE["target"])
    else:
        cat = catalog_mod.load_descriptor_set(value or DEFAULT_DESC)
    cat.attach_docs(_json_file(DOCS, "docs"))
    return cat


def _json_file(path: Path, label: str) -> dict:
    if path.exists():
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except json.JSONDecodeError as exc:
            print(f"[{label}] 무시함: {exc}", file=sys.stderr)
    return {}


def presets() -> dict:
    return _json_file(PRESETS, "presets")


# --------------------------------------------------------------------- 핸들러
class Handler(SimpleHTTPRequestHandler):
    server_version = "MoraiGrpcTester/1.0"

    def __init__(self, *a, **kw):
        super().__init__(*a, directory=str(STATIC), **kw)

    def log_message(self, fmt, *args):  # 요청 로그는 조용히
        if self.path.startswith("/api/invoke") or self.path.startswith("/api/smoke"):
            sys.stderr.write(f"[{self.log_date_time_string()}] {fmt % args}\n")

    # ---------------------------------------------------------------- helpers
    def _json(self, obj, status: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _body(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        if not length:
            return {}
        return json.loads(self.rfile.read(length).decode("utf-8"))

    def _cat(self) -> catalog_mod.Catalog:
        cat = STATE["catalog"]
        if cat is None:
            raise RuntimeError("디스크립터가 로드되지 않았다")
        return cat

    # -------------------------------------------------------------------- GET
    def do_GET(self):  # noqa: N802
        url = urlparse(self.path)
        if not url.path.startswith("/api/"):
            if url.path == "/":
                self.path = "/index.html"
            return super().do_GET()

        query = parse_qs(url.query)
        try:
            if url.path == "/api/catalog":
                cat = self._cat()
                return self._json({
                    "stats": cat.stats(),
                    "services": cat.services,
                    "target": STATE["target"],
                    "presets": presets(),
                })
            if url.path == "/api/message":
                return self._json(self._cat().describe(query["name"][0]))
            if url.path == "/api/method":
                cat = self._cat()
                method = cat.method(query["key"][0])
                return self._json({
                    "method": method,
                    "input": cat.describe(method["input_type"]),
                    "output": cat.describe(method["output_type"]),
                })
        except Exception as exc:  # UI 로 그대로 보여준다
            return self._json({"error": f"{type(exc).__name__}: {exc}"}, 400)
        self._json({"error": "not found"}, 404)

    # ------------------------------------------------------------------- POST
    def do_POST(self):  # noqa: N802
        url = urlparse(self.path)
        try:
            body = self._body()
            if url.path == "/api/ping":
                target = body.get("target") or STATE["target"]
                STATE["target"] = target
                ok = STATE["conn"].ping(target, timeout=float(body.get("timeout", 3)))
                return self._json({"ok": ok, "target": target})

            if url.path == "/api/source":
                with STATE["lock"]:
                    STATE["catalog"] = load_catalog(body)
                return self._json({"ok": True, "stats": STATE["catalog"].stats()})

            if url.path == "/api/invoke":
                return self._json(self._invoke(body))

            if url.path == "/api/smoke":
                return self._json(self._smoke(body))
        except client_mod.CallError as exc:
            return self._json({"ok": False, "code": "INVALID_ARGUMENT", "error": str(exc)}, 200)
        except Exception as exc:
            return self._json({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, 400)
        self._json({"error": "not found"}, 404)

    # ------------------------------------------------------------------ 호출
    def _invoke(self, body: dict) -> dict:
        target = body.get("target") or STATE["target"]
        STATE["target"] = target
        return client_mod.invoke(
            STATE["conn"],
            self._cat(),
            target,
            body["method"],
            body.get("payload") or {},
            timeout=float(body.get("timeout", 10)),
            metadata=client_mod.parse_metadata(body.get("metadata", "")),
            max_responses=int(body.get("max_responses", 20)),
        )

    def _smoke(self, body: dict) -> dict:
        """선택한 RPC 들을 기본 템플릿으로 연달아 호출해 응답 여부만 확인한다."""
        cat = self._cat()
        target = body.get("target") or STATE["target"]
        timeout = float(body.get("timeout", 5))
        keys = body.get("methods") or []
        rows = []
        for key in keys:
            method = cat.method(key)
            payload = body.get("payloads", {}).get(key)
            if payload is None:
                payload = catalog_mod.build_template(
                    cat.pool.FindMessageTypeByName(method["input_type"])
                )
            try:
                res = client_mod.invoke(
                    STATE["conn"], cat, target, key, payload,
                    timeout=timeout, max_responses=1,
                )
            except Exception as exc:
                res = {"ok": False, "code": "CLIENT_ERROR", "error": str(exc), "elapsed_ms": 0}
            rows.append({
                "method": key,
                "ok": res.get("ok"),
                "code": res.get("code"),
                "elapsed_ms": res.get("elapsed_ms"),
                "error": res.get("error", ""),
                "response": (res.get("responses") or [{}])[0] if res.get("ok") else None,
            })
        return {"ok": True, "rows": rows}


# ----------------------------------------------------------------------- CLI
def print_catalog(cat: catalog_mod.Catalog) -> None:
    for svc in cat.services:
        print(f"\n== {svc['full_name']}  ({svc['proto_file']})")
        for m in svc["methods"]:
            tag = ""
            if m["client_streaming"] or m["server_streaming"]:
                tag = f"  [{'client-stream ' if m['client_streaming'] else ''}{'server-stream' if m['server_streaming'] else ''}]"
            print(f"   {m['name']}({m['input_type']}) -> {m['output_type']}{tag}")
    s = cat.stats()
    print(f"\n{s['services']} services / {s['methods']} rpcs  ({s['source']})")


def main() -> int:
    try:  # 윈도우 콘솔에서 한글이 깨지지 않게
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--host", default="127.0.0.1", help="UI 바인드 주소 (기본 127.0.0.1)")
    ap.add_argument("--port", type=int, default=8800, help="UI 포트 (기본 8800)")
    ap.add_argument("--target", default="127.0.0.1:7789", help="MORAI SIM gRPC 주소")
    ap.add_argument("--desc", default=str(DEFAULT_DESC), help="FileDescriptorSet 경로")
    ap.add_argument("--proto-dir", help="descriptor set 대신 .proto 디렉터리를 컴파일해 사용")
    ap.add_argument("--reflection", action="store_true", help="서버 리플렉션으로 디스크립터 조회")
    ap.add_argument("--list", action="store_true", help="서비스/RPC 목록 출력 후 종료")
    ap.add_argument("--describe", metavar="MESSAGE", help="메시지 템플릿 출력 후 종료")
    ap.add_argument("--no-browser", action="store_true", help="브라우저 자동 실행 안 함")
    args = ap.parse_args()

    STATE["target"] = args.target
    if args.proto_dir:
        source = {"type": "proto_dir", "value": args.proto_dir}
    elif args.reflection:
        source = {"type": "reflection", "value": args.target}
    else:
        source = {"type": "descriptor", "value": args.desc}

    try:
        STATE["catalog"] = load_catalog(source)
    except Exception as exc:
        print(f"디스크립터 로드 실패: {exc}", file=sys.stderr)
        if source["type"] == "descriptor":
            print("→ 먼저 `python fetch_descriptors.py` 를 실행해 morai.desc 를 만들어라.", file=sys.stderr)
        return 1

    if args.list:
        print_catalog(STATE["catalog"])
        return 0
    if args.describe:
        info = STATE["catalog"].describe(args.describe)
        print(client_mod.dumps(info["template"]))
        return 0

    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    url = f"http://{args.host}:{args.port}/"
    s = STATE["catalog"].stats()
    print(f"MORAI gRPC 테스터  {url}")
    print(f"  대상 시뮬레이터 : {args.target}")
    print(f"  디스크립터      : {s['source']}")
    print(f"  서비스/RPC      : {s['services']} / {s['methods']}")
    print("  종료: Ctrl+C")
    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n종료")
    finally:
        STATE["conn"].close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
