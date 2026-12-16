"""디스크립터 로딩 · 서비스 카탈로그 · 요청 템플릿/스키마 생성.

.proto 원본 없이 FileDescriptorSet 만으로 동작한다. 세 가지 소스를 지원한다.
  - descriptor set 파일 (fetch_descriptors.py 로 만든 morai.desc)
  - .proto 디렉터리 (grpc_tools.protoc 로 그 자리에서 컴파일)
  - 서버 리플렉션 (시뮬레이터가 지원하는 경우)

설명(doc)은 두 곳에서 온다. .proto 를 직접 컴파일한 경우에는 소스의 주석을,
그렇지 않으면 docs.json 에 손으로 적어 둔 설명을 쓴다. 둘 다 있으면 주석이 이긴다.
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

# 템플릿 생성 시 중첩 깊이 상한 (자기참조 메시지 방지)
MAX_DEPTH = 6

_FDP = descriptor_pb2.FieldDescriptorProto

# proto3 JSON 매핑에서 64비트 정수는 문자열로 표현한다
_INT64_TYPES = {_FDP.TYPE_INT64, _FDP.TYPE_UINT64, _FDP.TYPE_FIXED64, _FDP.TYPE_SFIXED64, _FDP.TYPE_SINT64}

_SCALAR_DEFAULT = {
    _FDP.TYPE_DOUBLE: 0.0,
    _FDP.TYPE_FLOAT: 0.0,
    _FDP.TYPE_BOOL: False,
    _FDP.TYPE_STRING: "",
    _FDP.TYPE_BYTES: "",
}

_TYPE_NAME = {
    1: "double", 2: "float", 3: "int64", 4: "uint64", 5: "int32",
    6: "fixed64", 7: "fixed32", 8: "bool", 9: "string", 10: "group",
    11: "message", 12: "bytes", 13: "uint32", 14: "enum", 15: "sfixed32",
    16: "sfixed64", 17: "sint32", 18: "sint64",
}

# FileDescriptorProto 안에서 주석 위치를 가리키는 경로 태그
_TAG_MESSAGE, _TAG_ENUM, _TAG_SERVICE = 4, 5, 6
_TAG_FIELD, _TAG_NESTED, _TAG_NESTED_ENUM = 2, 3, 4
_TAG_ENUM_VALUE, _TAG_METHOD = 2, 2


class Catalog:
    """DescriptorPool 을 감싸고 UI 가 필요로 하는 형태로 정보를 내준다."""

    def __init__(self, file_descriptor_set: descriptor_pb2.FileDescriptorSet, source: str = ""):
        self.source = source
        self.pool = descriptor_pool.DescriptorPool()
        self._fds = file_descriptor_set
        for fdp in _topo_sort(file_descriptor_set.file):
            try:
                self.pool.Add(fdp)
            except Exception as exc:  # 중복/충돌 파일은 건너뛴다
                print(f"[catalog] skip {fdp.name}: {exc}", file=sys.stderr)
        self.docs = extract_comments(file_descriptor_set)  # 심볼 전체이름 → 설명
        self._method_docs: dict[str, str] = {}
        self._methods: dict[str, dict] = {}
        self.services = self._build_services()

    # ------------------------------------------------------------------ 설명
    def attach_docs(self, docs: dict) -> None:
        """docs.json 내용을 병합한다. 소스 주석이 이미 있으면 그대로 둔다."""
        for full_name, text in (docs.get("services") or {}).items():
            self.docs.setdefault(full_name, text)
        for full_name, text in (docs.get("fields") or {}).items():
            self.docs.setdefault(full_name, text)
        for full_name, text in (docs.get("messages") or {}).items():
            self.docs.setdefault(full_name, text)
        for key, text in (docs.get("methods") or {}).items():
            self._method_docs.setdefault(key, text)
        self.services = self._build_services()

    def _method_doc(self, key: str, symbol: str) -> str:
        return self.docs.get(symbol) or self._method_docs.get(key, "")

    # ------------------------------------------------------------------ 조회
    def _build_services(self) -> list[dict]:
        services = []
        self._methods = {}
        for fdp in self._fds.file:
            for svc in fdp.service:
                full = f"{fdp.package}.{svc.name}" if fdp.package else svc.name
                methods = []
                for m in svc.method:
                    key = f"{full}/{m.name}"
                    info = {
                        "key": key,
                        "name": m.name,
                        "path": f"/{full}/{m.name}",
                        "input_type": m.input_type.lstrip("."),
                        "output_type": m.output_type.lstrip("."),
                        "client_streaming": m.client_streaming,
                        "server_streaming": m.server_streaming,
                        "doc": self._method_doc(key, f"{full}.{m.name}"),
                    }
                    self._methods[key] = info
                    methods.append(info)
                services.append({
                    "name": svc.name,
                    "full_name": full,
                    "proto_file": fdp.name,
                    "doc": self.docs.get(full, ""),
                    "methods": methods,
                })
        services.sort(key=lambda s: s["full_name"])
        return services

    def method(self, key: str) -> dict:
        if key not in self._methods:
            raise KeyError(f"알 수 없는 RPC: {key}")
        return self._methods[key]

    def message_class(self, full_name: str):
        desc = self.pool.FindMessageTypeByName(full_name)
        return message_factory.GetMessageClass(desc)

    def describe(self, full_name: str) -> dict:
        desc = self.pool.FindMessageTypeByName(full_name)
        return {
            "name": full_name,
            "doc": self.docs.get(full_name, ""),
            "template": build_template(desc),
            "schema": build_schema(desc, docs=self.docs),
        }

    def stats(self) -> dict:
        return {
            "source": self.source,
            "files": len(self._fds.file),
            "services": len(self.services),
            "methods": sum(len(s["methods"]) for s in self.services),
            "documented": sum(1 for s in self.services for m in s["methods"] if m["doc"]),
        }


# --------------------------------------------------------------------- 로더
def _topo_sort(files) -> list:
    by_name = {f.name: f for f in files}
    ordered, done = [], set()

    def visit(name, stack=()):
        if name in done or name not in by_name or name in stack:
            return
        for dep in by_name[name].dependency:
            visit(dep, stack + (name,))
        done.add(name)
        ordered.append(by_name[name])

    for name in by_name:
        visit(name)
    return ordered


def load_descriptor_set(path: str | Path) -> Catalog:
    fds = descriptor_pb2.FileDescriptorSet()
    fds.ParseFromString(Path(path).read_bytes())
    return Catalog(fds, source=f"descriptor set: {path}")


def load_proto_dir(proto_dir: str | Path) -> Catalog:
    """.proto 디렉터리를 그 자리에서 컴파일해 카탈로그를 만든다 (주석도 함께 살린다)."""
    proto_dir = Path(proto_dir).resolve()
    protos = sorted(str(p.relative_to(proto_dir)).replace("\\", "/") for p in proto_dir.rglob("*.proto"))
    if not protos:
        raise FileNotFoundError(f".proto 파일이 없다: {proto_dir}")

    from grpc_tools import protoc  # noqa: PLC0415  (선택 의존성)

    well_known = Path(protoc.__file__).parent / "_proto"
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "out.desc"
        argv = [
            "protoc",
            f"-I{proto_dir}",
            f"-I{well_known}",
            "--include_imports",
            "--include_source_info",
            f"--descriptor_set_out={out}",
            *protos,
        ]
        if protoc.main(argv) != 0:
            raise RuntimeError(f"protoc 컴파일 실패: {proto_dir}")
        fds = descriptor_pb2.FileDescriptorSet()
        fds.ParseFromString(out.read_bytes())
    return Catalog(fds, source=f"proto dir: {proto_dir}")


def load_reflection(target: str, timeout: float = 5.0) -> Catalog:
    """서버 리플렉션으로 디스크립터를 받아온다 (grpcio-reflection 필요)."""
    import grpc  # noqa: PLC0415

    try:
        from grpc_reflection.v1alpha import reflection_pb2, reflection_pb2_grpc  # noqa: PLC0415
    except ImportError as exc:  # pragma: no cover
        raise RuntimeError("리플렉션을 쓰려면 `pip install grpcio-reflection` 이 필요하다") from exc

    with grpc.insecure_channel(target) as channel:
        stub = reflection_pb2_grpc.ServerReflectionStub(channel)

        def call(reqs):
            return list(stub.ServerReflectionInfo(iter(reqs), timeout=timeout))

        names = []
        for resp in call([reflection_pb2.ServerReflectionRequest(list_services="")]):
            names += [s.name for s in resp.list_services_response.service]

        collected: dict[str, descriptor_pb2.FileDescriptorProto] = {}
        pending = [reflection_pb2.ServerReflectionRequest(file_containing_symbol=n) for n in names]
        seen_symbols = set(names)
        while pending:
            batch, pending = pending, []
            for resp in call(batch):
                for raw in resp.file_descriptor_response.file_descriptor_proto:
                    fdp = descriptor_pb2.FileDescriptorProto()
                    fdp.ParseFromString(raw)
                    if fdp.name in collected:
                        continue
                    collected[fdp.name] = fdp
                    for dep in fdp.dependency:
                        if dep not in collected and dep not in seen_symbols:
                            seen_symbols.add(dep)
                            pending.append(reflection_pb2.ServerReflectionRequest(file_by_filename=dep))

    fds = descriptor_pb2.FileDescriptorSet()
    fds.file.extend(collected.values())
    if not fds.file:
        raise RuntimeError(f"{target} 에서 리플렉션 응답을 받지 못했다")
    return Catalog(fds, source=f"reflection: {target}")


# ------------------------------------------------------------------ 소스 주석
def extract_comments(fds: descriptor_pb2.FileDescriptorSet) -> dict:
    """SourceCodeInfo 의 주석을 '심볼 전체이름 → 설명' 으로 편다.

    C# 생성 코드에서 뽑은 디스크립터에는 SourceCodeInfo 가 없어 빈 dict 가 나온다.
    """
    docs: dict[str, str] = {}

    def clean(loc) -> str:
        text = loc.leading_comments or loc.trailing_comments or ""
        lines = [ln.strip().lstrip("/").strip() for ln in text.strip().splitlines()]
        return " ".join(ln for ln in lines if ln)

    for fdp in fds.file:
        if not fdp.HasField("source_code_info"):
            continue
        prefix = f"{fdp.package}." if fdp.package else ""
        for loc in fdp.source_code_info.location:
            text = clean(loc)
            if not text:
                continue
            path = list(loc.path)
            try:
                symbol = _resolve_symbol(fdp, path, prefix)
            except (IndexError, KeyError):
                continue
            if symbol:
                docs.setdefault(symbol, text)
    return docs


def _resolve_symbol(fdp, path: list, prefix: str) -> str:
    """SourceCodeInfo 경로를 심볼 전체이름으로 바꾼다 (메시지/필드/열거/서비스/RPC)."""
    if not path:
        return ""
    tag, rest = path[0], path[1:]

    if tag == _TAG_SERVICE:
        svc = fdp.service[rest[0]]
        if len(rest) == 1:
            return prefix + svc.name
        if len(rest) >= 3 and rest[1] == _TAG_METHOD:
            return f"{prefix}{svc.name}.{svc.method[rest[2]].name}"
        return ""

    if tag == _TAG_ENUM:
        enum = fdp.enum_type[rest[0]]
        if len(rest) == 1:
            return prefix + enum.name
        if len(rest) >= 3 and rest[1] == _TAG_ENUM_VALUE:
            return f"{prefix}{enum.name}.{enum.value[rest[2]].name}"
        return ""

    if tag == _TAG_MESSAGE:
        msg = fdp.message_type[rest[0]]
        name = prefix + msg.name
        rest = rest[1:]
        while rest:
            if rest[0] == _TAG_FIELD and len(rest) >= 2:
                return f"{name}.{msg.field[rest[1]].name}"
            if rest[0] == _TAG_NESTED and len(rest) >= 2:
                msg = msg.nested_type[rest[1]]
                name = f"{name}.{msg.name}"
                rest = rest[2:]
                continue
            if rest[0] == _TAG_NESTED_ENUM and len(rest) >= 2:
                enum = msg.enum_type[rest[1]]
                base = f"{name}.{enum.name}"
                if len(rest) >= 4 and rest[2] == _TAG_ENUM_VALUE:
                    return f"{base}.{enum.value[rest[3]].name}"
                return base
            break
        return name
    return ""


# ----------------------------------------------------------------- 템플릿/스키마
def _is_map(field) -> bool:
    return bool(field.message_type and field.message_type.GetOptions().map_entry)


def _scalar_default(field):
    if field.type == field.TYPE_ENUM:
        return field.enum_type.values[0].name
    if field.type in _INT64_TYPES:
        return "0"  # proto3 JSON 매핑상 64비트 정수는 문자열
    return _SCALAR_DEFAULT.get(field.type, 0)


def _field_default(field, depth: int, seen: tuple):
    """반복 여부를 빼고, 값 하나의 기본값."""
    if _is_map(field):
        return {}
    if field.type == field.TYPE_MESSAGE:
        return build_template(field.message_type, depth + 1, seen)
    return _scalar_default(field)


def build_template(desc, depth: int = 0, seen: tuple = ()) -> dict:
    """메시지 디스크립터로부터 편집 가능한 JSON 스켈레톤을 만든다.

    repeated 필드는 빈 배열로 둔다. 값의 모양은 스키마의 default 로 알 수 있고,
    빈 원소를 실수로 보내는 편이 더 위험하기 때문이다.
    """
    out: dict = {}
    if depth > MAX_DEPTH or desc.full_name in seen:
        return out
    seen = seen + (desc.full_name,)
    for field in desc.fields:
        if field.is_repeated and not _is_map(field):
            out[field.name] = []
        else:
            out[field.name] = _field_default(field, depth, seen)
    return out


def build_schema(desc, depth: int = 0, seen: tuple = (), docs: dict | None = None) -> list:
    """폼 UI 가 그대로 그릴 수 있는 필드 트리."""
    docs = docs or {}
    fields = []
    if depth > MAX_DEPTH or desc.full_name in seen:
        return fields
    seen = seen + (desc.full_name,)
    for field in desc.fields:
        node = {
            "name": field.name,
            "doc": docs.get(f"{desc.full_name}.{field.name}", ""),
            "repeated": bool(field.is_repeated) and not _is_map(field),
            "default": _field_default(field, depth, seen),
        }
        if _is_map(field):
            value_field = field.message_type.fields_by_name["value"]
            node["kind"] = "map"
            node["type"] = (
                f"map<{_TYPE_NAME.get(field.message_type.fields_by_name['key'].type, '?')}, "
                f"{_type_label(value_field)}>"
            )
            node["map_value"] = _value_node(value_field, depth, seen, docs)
        elif field.type == field.TYPE_ENUM:
            node["kind"] = "enum"
            node["type"] = field.enum_type.full_name
            node["enum"] = [
                {
                    "name": v.name,
                    "number": v.number,
                    "doc": docs.get(f"{field.enum_type.full_name}.{v.name}", ""),
                }
                for v in field.enum_type.values
            ]
        elif field.type == field.TYPE_MESSAGE:
            node["kind"] = "message"
            node["type"] = field.message_type.full_name
            node["doc"] = node["doc"] or docs.get(field.message_type.full_name, "")
            node["fields"] = build_schema(field.message_type, depth + 1, seen, docs)
        else:
            node["kind"] = "scalar"
            node["type"] = _TYPE_NAME.get(field.type, str(field.type))
            node["numeric"] = field.type not in (field.TYPE_BOOL, field.TYPE_STRING, field.TYPE_BYTES)
            node["int64"] = field.type in _INT64_TYPES
            node["integer"] = node["numeric"] and field.type not in (field.TYPE_DOUBLE, field.TYPE_FLOAT)
        fields.append(node)
    return fields


def _type_label(field) -> str:
    if field.type == field.TYPE_MESSAGE:
        return field.message_type.full_name
    if field.type == field.TYPE_ENUM:
        return field.enum_type.full_name
    return _TYPE_NAME.get(field.type, "?")


def _value_node(field, depth: int, seen: tuple, docs: dict) -> dict:
    """map 의 값 쪽 타입을 스키마 노드 하나로 표현한다."""
    node = {"name": "value", "doc": "", "repeated": False, "default": _field_default(field, depth, seen)}
    if field.type == field.TYPE_ENUM:
        node["kind"] = "enum"
        node["type"] = field.enum_type.full_name
        node["enum"] = [{"name": v.name, "number": v.number, "doc": ""} for v in field.enum_type.values]
    elif field.type == field.TYPE_MESSAGE:
        node["kind"] = "message"
        node["type"] = field.message_type.full_name
        node["fields"] = build_schema(field.message_type, depth + 1, seen, docs)
    else:
        node["kind"] = "scalar"
        node["type"] = _TYPE_NAME.get(field.type, str(field.type))
        node["numeric"] = field.type not in (field.TYPE_BOOL, field.TYPE_STRING, field.TYPE_BYTES)
        node["int64"] = field.type in _INT64_TYPES
        node["integer"] = node["numeric"] and field.type not in (field.TYPE_DOUBLE, field.TYPE_FLOAT)
    return node
