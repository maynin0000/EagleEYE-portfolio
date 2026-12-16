# -*- coding: utf-8 -*-
"""레포 안의 자료를 찾는다 — 지도 · 센서 구성 · run 저장 위치.

이 패키지는 세 군데에서 실행된다. **같은 코드가 세 경로에서 다 돌아야 한다.**

    소스 그대로   <레포>/ros2/eagleeye_scenario/eagleeye_scenario/...
    colcon 빌드   <레포>/ros2/build/eagleeye_scenario/build/lib/eagleeye_scenario/...
    colcon 설치   <레포>/ros2/install/eagleeye_scenario/lib/python3.10/site-packages/eagleeye_scenario/...

전에는 각자 "위로 8번(또는 10번) 올라가며 찾는다" 로 되어 있었다. 소스에서는
4번이면 닿지만 **설치 공간에서는 정확히 8번**이라 한계값에 딱 걸쳤고, 레포가
ROS 워크스페이스 아래(`eagleeye_ws/src/<레포>/`)에 있으면 단계가 늘어 닿지
못했다. 그 상태의 증상이 "MGeo 디렉터리를 찾지 못했다" 다.

그래서 **횟수를 세지 않는다.** 파일시스템 루트까지 올라가고, 그래도 없으면
현재 작업 디렉터리에서 다시 올라간다. 실행 위치가 어디든 같은 답이 나온다.
"""
from __future__ import annotations

import glob
import os
import subprocess


def ancestors(start):
    """`start` 와 그 위 디렉터리를 루트까지 차례로 준다."""
    here = os.path.abspath(start)
    if os.path.isfile(here):
        here = os.path.dirname(here)
    seen = set()
    while here and here not in seen:
        seen.add(here)
        yield here
        parent = os.path.dirname(here)
        if parent == here:          # 루트에 닿았다
            break
        here = parent


def find_upwards(*relative, start=None):
    """`relative` 를 담고 있는 가장 가까운 조상 디렉터리의 그 경로.

    패키지 위치에서 먼저 찾고, 없으면 현재 작업 디렉터리에서 찾는다. 못 찾으면
    `None`.

    **`realpath` 로 시작한다.** colcon 이 `--symlink-install` 로 깔면 `__file__`
    은 빌드 디렉터리를 가리키는 심볼릭 링크라, 풀지 않으면 레포 밖을 헤맨다.
    """
    bases = []
    if start is not None:
        bases.append(os.path.realpath(start))
    bases.append(os.path.realpath(__file__))
    bases.append(os.getcwd())

    for base in bases:
        for parent in ancestors(base):
            candidate = os.path.join(parent, *relative)
            if os.path.exists(candidate):
                return candidate
    return None


# ── WSL ↔ Windows ─────────────────────────────────────────
#
# 개발 환경은 한 PC 안에서 갈린다 — MORAI 는 Windows, ROS 2 노드는 WSL2
# `Ubuntu-22.04` (`docs/개발환경.md`). 그리고 `.wslconfig` 가 **NAT 모드**다
# (2026-09-14, DDS 발견 문제로 mirrored 에서 바꿨다).
#
# NAT 에서는 WSL 이 자기 네트워크(172.20.144.0/20)와 자기 루프백을 갖는다.
# **Windows 의 127.0.0.1 은 WSL 에 닿지 않는다.** 실측 —
#
#     Windows -> 127.0.0.1        -> WSL 수신  0 / 20
#     Windows -> 172.20.144.241   -> WSL 수신 20 / 20
#
# MORAI 센서의 destinationIP 가 127.0.0.1 이므로 **WSL 안에서는 센서 UDP 를
# 받을 수 없다.** gRPC 는 나가는 방향이라 게이트웨이로 우회되지만
# (`sim/client.py:default_targets`), 센서는 들어오는 방향이라 그 우회가 통하지
# 않는다.
#
# 그래서 캡처만 Windows 프로세스로 띄운다. 레포가 /mnt/c 에 있어 두 쪽이 같은
# run 디렉터리를 본다.
ENV_WIN_PYTHON = 'EAGLEEYE_WIN_PYTHON'

# Microsoft Store 의 가짜 python 이다. 실행하면 스토어 창만 뜬다.
_STORE_STUB = 'windowsapps'


def is_wsl():
    try:
        with open('/proc/version', encoding='utf-8') as f:
            return 'microsoft' in f.read().lower()
    except OSError:
        return False


def to_windows_path(path):
    """WSL 경로를 Windows 경로로. 못 바꾸면 None.

    `wslpath` 를 먼저 쓴다 — /mnt 지점이 기본값이 아닐 수 있어 손으로 자르면
    틀린다(`/etc/wsl.conf` 의 `root=`).
    """
    if not is_wsl():
        return path
    try:
        out = subprocess.run(['wslpath', '-w', path], capture_output=True,
                             text=True, timeout=10)
        got = out.stdout.strip()
        if out.returncode == 0 and got:
            return got
    except Exception:                          # noqa: BLE001
        pass
    # wslpath 가 없을 때의 마지막 수단. 기본 마운트만 다룬다.
    parts = os.path.normpath(path).split(os.sep)
    if len(parts) > 2 and parts[1] == 'mnt' and len(parts[2]) == 1:
        return parts[2].upper() + ':\\' + '\\'.join(parts[3:])
    return None


def find_windows_python():
    """WSL 에서 실행할 수 있는 Windows python.exe 경로(/mnt/c/... 꼴). 없으면 None."""
    override = os.environ.get(ENV_WIN_PYTHON)
    if override:
        return override if os.path.exists(override) else None
    if not is_wsl():
        return None

    candidates = []
    try:
        out = subprocess.run(['where.exe', 'python.exe'], capture_output=True,
                             text=True, timeout=15)
        candidates.extend(line.strip() for line in out.stdout.splitlines())
    except Exception:                          # noqa: BLE001
        pass

    resolved = []
    for win in candidates:
        if not win or _STORE_STUB in win.lower():
            continue                            # 스토어 스텁은 python 이 아니다
        try:
            out = subprocess.run(['wslpath', '-u', win], capture_output=True,
                                 text=True, timeout=10)
            path = out.stdout.strip()
        except Exception:                      # noqa: BLE001
            continue
        if path and os.path.exists(path):
            resolved.append(path)

    if not resolved:
        # PATH 에 없을 수 있다. 흔한 설치 위치를 훑는다.
        resolved.extend(sorted(glob.glob(
            '/mnt/c/Users/*/AppData/Local/Programs/Python/Python3*/python.exe')))
        resolved.extend(sorted(glob.glob('/mnt/c/Python3*/python.exe')))

    for path in resolved:
        try:
            out = subprocess.run([path, '-c', 'print(1)'], capture_output=True,
                                 text=True, timeout=30)
            if out.returncode == 0 and out.stdout.strip() == '1':
                return path
        except Exception:                      # noqa: BLE001
            continue
    return None


def searched_places(*relative, start=None):
    """어디를 뒤졌는지. 오류 메시지에 쓴다 — 못 찾았을 때 다음 수를 알려준다."""
    out = []
    bases = []
    if start is not None:
        bases.append(os.path.realpath(start))
    bases.append(os.path.realpath(__file__))
    bases.append(os.getcwd())
    for base in bases:
        for parent in ancestors(base):
            out.append(os.path.join(parent, *relative))
    # 순서를 지키면서 중복만 없앤다
    seen, unique = set(), []
    for path in out:
        if path not in seen:
            seen.add(path)
            unique.append(path)
    return unique
