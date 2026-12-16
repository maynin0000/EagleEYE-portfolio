#!/usr/bin/env python3
"""MORAI SIM 을 흉내 내는 목(mock) gRPC 서버.

시뮬레이터 없이 테스터 UI 를 확인하거나, 팀원이 붙일 메시지 형태를 미리
맞춰볼 때 쓴다. 디스크립터에 있는 모든 RPC 를 받아주고 기본값 응답을 돌려준다.
일부 조회 RPC 는 그럴듯한 더미 값을 채워 준다.

    python mock_server.py --port 7789
"""
from __future__ import annotations

import argparse
import sys
from concurrent import futures
from pathlib import Path

import grpc

import catalog as catalog_mod

BASE = Path(__file__).parent
DEFAULT_DESC = BASE / "descriptors" / "morai.desc"

# 응답 메시지 타입별 더미 값 (json_format 이 아니라 필드 직접 설정)
FAKES = {
    "morai_sim_api.StringValue": lambda m: setattr(m, "value", "MOCK-26.R1.H3"),
    "morai_sim_api.Int64Value": lambda m: setattr(m, "value", 1_700_000_000_000),
    "morai_sim_api.Int32Value": lambda m: setattr(m, "value", 1),
    "morai_sim_api.FloatValue": lambda m: setattr(m, "value", 1.0),
    "morai_sim_api.StringList": lambda m: m.values.extend(
        ["R_KR_PG_K-City", "R_KR_PR_Sangam", "V_Extra_Scene_Test"]
    ),
}


def _fill_success(msg) -> bool:
    """Result 처럼 status(enum) 필드를 가진 응답은 성공으로 채운다."""
    field = msg.DESCRIPTOR.fields_by_name.get("status")
    if field is None or field.enum_type is None:
        return False
    value = field.enum_type.values_by_name.get("STATUS_CODE_SUCCESS")
    if value is None:
        return False
    setattr(msg, "status", value.number)
    if "description" in msg.DESCRIPTOR.fields_by_name:
        msg.description = "mock ok"
    return True


def make_handler(cat: catalog_mod.Catalog, verbose: bool):
    def behavior_for(method):
        req_cls = cat.message_class(method["input_type"])
        res_cls = cat.message_class(method["output_type"])

        def unary(request, context):
            if verbose:
                print(f"  <- {method['key']}\n{request}")
            res = res_cls()
            fake = FAKES.get(method["output_type"])
            if fake:
                fake(res)
            else:
                _fill_success(res)
            return res

        def unary_stream(request, context):
            for _ in range(3):
                yield unary(request, context)

        return req_cls, res_cls, unary, unary_stream

    handlers = {}
    for svc in cat.services:
        rpcs = {}
        for method in svc["methods"]:
            req_cls, res_cls, unary, unary_stream = behavior_for(method)
            if method["server_streaming"]:
                rpcs[method["name"]] = grpc.unary_stream_rpc_method_handler(
                    unary_stream,
                    request_deserializer=req_cls.FromString,
                    response_serializer=res_cls.SerializeToString,
                )
            else:
                rpcs[method["name"]] = grpc.unary_unary_rpc_method_handler(
                    unary,
                    request_deserializer=req_cls.FromString,
                    response_serializer=res_cls.SerializeToString,
                )
        handlers[svc["full_name"]] = grpc.method_handlers_generic_handler(svc["full_name"], rpcs)
    return list(handlers.values())


def main() -> int:
    try:  # 윈도우 콘솔에서 한글이 깨지지 않게
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=7789)
    ap.add_argument("--desc", default=str(DEFAULT_DESC))
    ap.add_argument("--verbose", action="store_true", help="받은 요청을 그대로 출력")
    args = ap.parse_args()

    cat = catalog_mod.load_descriptor_set(args.desc)
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
    server.add_generic_rpc_handlers(make_handler(cat, args.verbose))
    addr = f"{args.host}:{args.port}"
    server.add_insecure_port(addr)
    server.start()
    s = cat.stats()
    print(f"[mock] MORAI SIM 흉내 서버 {addr}  (services {s['services']} / rpcs {s['methods']})")
    print("[mock] 종료: Ctrl+C")
    try:
        server.wait_for_termination()
    except KeyboardInterrupt:
        server.stop(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
