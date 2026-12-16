"""디스크립터만으로 임의의 gRPC 메서드를 호출하는 범용 클라이언트.

_pb2_grpc 스텁을 생성하지 않고 channel.unary_unary(...) 등에
직렬화 함수를 직접 물려 호출한다.
"""
from __future__ import annotations

import json
import time

import grpc
from google.protobuf import json_format


def _to_dict(msg, defaults: bool = False) -> dict:
    """protobuf 버전에 따라 기본값 출력 옵션 이름이 달라 둘 다 시도한다."""
    if defaults:
        for kw in ("always_print_fields_with_no_presence", "including_default_value_fields"):
            try:
                return json_format.MessageToDict(msg, preserving_proto_field_name=True, **{kw: True})
            except TypeError:
                continue
    return json_format.MessageToDict(msg, preserving_proto_field_name=True)


class CallError(Exception):
    def __init__(self, message: str, code: str = "", detail: str = ""):
        super().__init__(message)
        self.code = code
        self.detail = detail


class Connection:
    """target 별 채널을 재사용한다."""

    def __init__(self):
        self._channels: dict[str, grpc.Channel] = {}

    def channel(self, target: str) -> grpc.Channel:
        if target not in self._channels:
            self._channels[target] = grpc.insecure_channel(
                target,
                options=[
                    ("grpc.max_receive_message_length", 256 * 1024 * 1024),
                    ("grpc.max_send_message_length", 256 * 1024 * 1024),
                ],
            )
        return self._channels[target]

    def close(self, target: str | None = None) -> None:
        targets = [target] if target else list(self._channels)
        for t in targets:
            ch = self._channels.pop(t, None)
            if ch is not None:
                ch.close()

    def ping(self, target: str, timeout: float = 3.0) -> bool:
        try:
            grpc.channel_ready_future(self.channel(target)).result(timeout=timeout)
            return True
        except grpc.FutureTimeoutError:
            self.close(target)
            return False


def invoke(
    conn: Connection,
    catalog,
    target: str,
    method_key: str,
    payload,
    timeout: float = 10.0,
    metadata: list | None = None,
    max_responses: int = 20,
) -> dict:
    """method_key('pkg.Service/Method') 를 payload(dict 또는 dict 리스트)로 호출한다."""
    method = catalog.method(method_key)
    req_cls = catalog.message_class(method["input_type"])
    res_cls = catalog.message_class(method["output_type"])

    requests = payload if isinstance(payload, list) else [payload]
    if not method["client_streaming"] and isinstance(payload, list):
        raise CallError("클라이언트 스트리밍이 아닌 RPC 에는 단일 JSON 객체를 넣어야 한다")

    try:
        messages = [json_format.ParseDict(p or {}, req_cls()) for p in requests]
    except json_format.ParseError as exc:
        raise CallError(f"요청 JSON 이 {method['input_type']} 에 맞지 않는다: {exc}") from exc

    channel = conn.channel(target)
    factory = {
        (False, False): channel.unary_unary,
        (False, True): channel.unary_stream,
        (True, False): channel.stream_unary,
        (True, True): channel.stream_stream,
    }[(method["client_streaming"], method["server_streaming"])]
    callable_ = factory(
        method["path"],
        request_serializer=req_cls.SerializeToString,
        response_deserializer=res_cls.FromString,
    )

    arg = iter(messages) if method["client_streaming"] else messages[0]
    started = time.perf_counter()
    truncated = False
    try:
        result = callable_(arg, timeout=timeout, metadata=metadata or None)
        if method["server_streaming"]:
            responses = []
            for i, msg in enumerate(result):
                responses.append(msg)
                if i + 1 >= max_responses:
                    truncated = True
                    result.cancel()
                    break
        else:
            responses = [result]
    except grpc.RpcError as exc:
        elapsed = (time.perf_counter() - started) * 1000
        code = exc.code().name if hasattr(exc, "code") else "UNKNOWN"
        detail = exc.details() if hasattr(exc, "details") else str(exc)
        return {
            "ok": False,
            "code": code,
            "error": detail,
            "elapsed_ms": round(elapsed, 1),
            "request": [_to_dict(m) for m in messages],
        }

    elapsed = (time.perf_counter() - started) * 1000
    return {
        "ok": True,
        "code": "OK",
        "elapsed_ms": round(elapsed, 1),
        "truncated": truncated,
        "responses": [_to_dict(m, defaults=True) for m in responses],
        "request": [_to_dict(m) for m in messages],
    }


def parse_metadata(raw: str) -> list:
    """'key: value' 줄 목록을 gRPC 메타데이터 튜플로."""
    md = []
    for line in (raw or "").splitlines():
        line = line.strip()
        if not line or ":" not in line:
            continue
        k, v = line.split(":", 1)
        md.append((k.strip().lower(), v.strip()))
    return md


def dumps(obj) -> str:
    return json.dumps(obj, ensure_ascii=False, indent=2)
