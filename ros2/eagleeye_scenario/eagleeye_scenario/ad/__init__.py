# -*- coding: utf-8 -*-
"""참값 AD 를 가져오는 **한 자리** — `reference/morai_standard` 를 그대로 쓴다.

예전에는 주행 모듈 열 개를 이 폴더로 **복사해 두고** import 줄만 고쳤다.
그 사본이 원본과 벌어졌고(S15P21A205-198), 벌어진 것이 조향 변화율 상한 ·
PID feedforward · 경로 재탐색 처리처럼 실측으로 얻은 개선이었다.

이제 복사하지 않는다. 원본이 **밖에서 가져다 쓸 수 있게** 열려 있어서다
(S15P21A205-70) — 설정 dict 와 경로를 주면 `Config` 싱글턴도 MGeo 도 읽지 않는다.
그 계약은 `ros2/scripts/check_shared_module.py` 가 시뮬레이터 없이 지켜본다.

## 어디서 찾는가

**레포 원본을 먼저 본다.** colcon 이 설치한 `morai_standard` 사본에는 `.py`
파일만 들어간다 — `setup.py` 가 `config.json` 도 지도 자료도 깔지 않아서
`load_defaults()` 가 그 사본에서는 실패한다. 이 패키지는 이미 레포 안의 자료를
찾아 쓰고 있으므로(`paths.py` 의 지도 · 센서 구성) 전제가 같다.

레포를 못 찾으면 평범한 `import morai_standard` 로 물러난다 — 레포 밖에 복사해
빌드한 환경을 위한 것이다.

## 무엇을 내보내는가

이 패키지 안에서는 `ad` 에서만 참값 AD 를 가져온다. 원본의 폴더 구조
(`control/` · `planning/` · `localization/`)를 각 호출부가 알 필요는 없고,
원본이 파일을 옮기면 고칠 자리가 여기 하나여야 한다.

    from ..ad import AutonomousDriving, Point, VehicleState
"""
from __future__ import annotations

import os
import sys

from ..paths import find_upwards, searched_places


def _bootstrap():
    """`morai_standard` 를 import 할 수 있게 만든다. 레포 원본이 우선이다."""
    package = find_upwards('ros2', 'reference', 'morai_standard')
    if package is not None:
        # sys.path 앞에 넣는다. 설치 공간에 같은 이름의 (자료가 빠진) 사본이
        # 있어도 레포 원본이 이긴다.
        if package not in sys.path:
            sys.path.insert(0, package)
        return package
    try:
        import morai_standard                        # noqa: F401
    except ImportError:
        raise ImportError(
            '참값 AD(morai_standard) 를 찾지 못했다. 찾아본 곳: %s'
            % ' · '.join(searched_places('ros2', 'reference', 'morai_standard')[:4]))
    return os.path.dirname(os.path.dirname(morai_standard.__file__))


PACKAGE_DIR = _bootstrap()

from morai_standard.autonomous_driving.autonomous_driving import (        # noqa: E402
    AutonomousDriving)
from morai_standard.autonomous_driving.config.config import (             # noqa: E402
    load_defaults)
from morai_standard.autonomous_driving.control.control_input import (     # noqa: E402
    ControlInput)
from morai_standard.autonomous_driving.control.pid import Pid             # noqa: E402
from morai_standard.autonomous_driving.control.pure_pursuit import (      # noqa: E402
    PurePursuit)
from morai_standard.autonomous_driving.control.steering_filter import (   # noqa: E402
    SteeringRateLimiter)
from morai_standard.autonomous_driving.localization.path_manager import (  # noqa: E402
    PathManager)
from morai_standard.autonomous_driving.localization.point import Point     # noqa: E402
from morai_standard.autonomous_driving.mgeo.stop_line_map import (         # noqa: E402
    StopLineMap)
from morai_standard.autonomous_driving.perception.forward_object_detector import (  # noqa: E402
    ForwardObjectDetector)
from morai_standard.autonomous_driving.perception.object_info import (     # noqa: E402
    ObjectInfo)
from morai_standard.autonomous_driving.planning.adaptive_cruise_control import (  # noqa: E402
    AdaptiveCruiseControl)
from morai_standard.autonomous_driving.planning.lattice_planner import (   # noqa: E402
    LatticePlanner)
from morai_standard.autonomous_driving.vehicle_state import VehicleState   # noqa: E402

__all__ = [
    'PACKAGE_DIR',
    'AdaptiveCruiseControl',
    'AutonomousDriving',
    'ControlInput',
    'ForwardObjectDetector',
    'LatticePlanner',
    'PathManager',
    'Pid',
    'Point',
    'PurePursuit',
    'ObjectInfo',
    'SteeringRateLimiter',
    'StopLineMap',
    'VehicleState',
    'load_defaults',
]
