#!/usr/bin/env python3
"""MORAI 공개 예제 저장소에서 gRPC 디스크립터를 추출한다.

MORAI-Autonomous/MORAI-DriveExample_GRPC 에는 .proto 원본 대신 protoc 가 생성한
C# 코드가 들어 있는데, 그 안에는 FileDescriptorProto 가 base64 로 그대로 박혀 있다.
이를 뽑아 FileDescriptorSet 으로 합치면 .proto 파일 없이도 전체 서비스/메시지
정의를 복원할 수 있다.

사용:
    python fetch_descriptors.py                 # descriptors/morai.desc 생성
    python fetch_descriptors.py --out my.desc
"""
from __future__ import annotations

import argparse
import base64
import json
import re
import sys
import urllib.parse
import urllib.request
from pathlib import Path

from google.protobuf import descriptor_pb2

REPO = "MORAI-Autonomous/MORAI-DriveExample_GRPC"
TREE_API = f"https://api.github.com/repos/{REPO}/git/trees/HEAD?recursive=1"
RAW = f"https://raw.githubusercontent.com/{REPO}/HEAD/"

# 생성 코드의 base64 디스크립터 블록 (string.Concat(...) 으로 쪼개져 있다)
_BLOCK = re.compile(r"FromBase64String\((.*?)\);", re.S)
_STRING = re.compile(r'"([^"]*)"')


def _get(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "morai-grpc-tester"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        return resp.read()


def list_cs_files() -> list[str]:
    tree = json.loads(_get(TREE_API))
    return [
        e["path"]
        for e in tree["tree"]
        if e["type"] == "blob"
        and e["path"].endswith(".cs")
        and "/Protos/" in e["path"]
        and not e["path"].endswith("Grpc.cs")  # 스텁 코드에는 디스크립터가 없다
    ]


def extract_descriptor(source: str):
    m = _BLOCK.search(source)
    if not m:
        return None
    b64 = "".join(_STRING.findall(m.group(1)))
    if not b64:
        return None
    fdp = descriptor_pb2.FileDescriptorProto()
    fdp.ParseFromString(base64.b64decode(b64))
    return fdp


def topo_sort(files: dict) -> list:
    """DescriptorPool.Add() 는 의존성이 먼저 등록돼 있어야 하므로 위상정렬한다."""
    ordered: list = []
    done: set = set()

    def visit(name: str, stack: tuple = ()) -> None:
        if name in done or name not in files or name in stack:
            return
        for dep in files[name].dependency:
            visit(dep, stack + (name,))
        done.add(name)
        ordered.append(files[name])

    for name in sorted(files):
        visit(name)
    return ordered


def main() -> int:
    try:  # 윈도우 콘솔에서 한글이 깨지지 않게
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--out", default=str(Path(__file__).parent / "descriptors" / "morai.desc"))
    args = ap.parse_args()

    paths = list_cs_files()
    print(f"[1/3] 생성 코드 {len(paths)}개 확인")

    files: dict = {}
    for i, path in enumerate(paths, 1):
        try:
            source = _get(RAW + urllib.parse.quote(path)).decode("utf-8", "replace")
        except Exception as exc:  # 개별 파일 실패는 건너뛴다
            print(f"  ! {path}: {exc}", file=sys.stderr)
            continue
        fdp = extract_descriptor(source)
        if fdp is None:
            continue
        files[fdp.name] = fdp

    print(f"[2/3] 디스크립터 {len(files)}개 추출")

    missing = {d for f in files.values() for d in f.dependency} - set(files)
    missing = {d for d in missing if not d.startswith("google/")}
    if missing:
        print(f"  ! 미해결 의존성: {sorted(missing)}", file=sys.stderr)

    fds = descriptor_pb2.FileDescriptorSet()
    fds.file.extend(topo_sort(files))

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(fds.SerializeToString())

    services = [(f.name, s.name, len(s.method)) for f in fds.file for s in f.service]
    print(f"[3/3] {out} 저장 ({out.stat().st_size:,} bytes)")
    print(f"      서비스 {len(services)}개 / RPC {sum(n for _, _, n in services)}개")
    for _, name, n in sorted(services, key=lambda x: x[1]):
        print(f"      - {name} ({n})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
