# -*- coding: utf-8 -*-
"""MORAI SIM gRPC 계층 — 시나리오 노드가 시뮬레이터와 말하는 유일한 통로.

`tools/morai-grpc-tester` 의 디스크립터와 범용 클라이언트를 그대로 쓴다. 스텁을
생성하지 않고 `morai.desc` 로 임의 RPC 를 호출하는 방식이라, RPC 가 늘어도 여기
코드를 고칠 필요가 없다.

**실측으로 알아낸 규약** (2026-09-14, `test/probe_gates.py`)

  · 종방향은 `LONG_CMD_TYPE_THROTTLE` 만 먹는다. SPEED · ACCELERATION 은 무시된다
  · `ActorState.velocity` 는 **이미 km/h** 다. 3.6 을 곱하면 안 된다
  · 스폰 직후 차량은 물리가 꺼져 있을 수 있다. SetPause(false) · SetPhysics(true) ·
    기어 D 를 걸어야 지령이 움직임으로 이어진다
  · `SetAI` 는 Ego 에는 `Unknown error` 로 거부되지만 **NPC 에는 먹는다.**
    `multi_ego=false` 로 띄운 차에 걸면 내장 AI 가 **링크 제한속도 가까이** 몬다
    (2026-09-24 실측 — `A219AR140001` 47.9 · `A219AR140071` 60.0 km/h)
  · `SetVehicleDynamicsSpeedLimit.speed_limit` 의 **단위는 m/s 다** (2026-09-24).
    상한이지 목표가 아니라, 그 도로의 AI 속도보다 높게 걸면 아무 일도 없다
  · **스폰 id 는 `client_key` 를 같이 보낼 때만 지켜진다.** 빼면 시뮬레이터가
    0, 1, 2… 를 매긴다. `multi_ego` 와는 무관하다. `actor()` 가 키를 항상
    넣으므로 그것만 쓰면 된다 (2026-09-15)
  · 날씨 enum 은 `WEATHER_TYPE_SUNNY` 이고 `WEATHER_SUNNY` 가 아니다
  · **SUSPECT 는 surround_vehicle 모델이어야 한다.** GV70 계열은 ego 전용이라
    `NOT_FOUND_OPTION_NAME` 으로 거부된다
  · `GetAvailableObject` 는 이 빌드에서 빈 목록을 돌려준다. 목록에서 고를 수 없다
  · `ActorSpawnInfo` 에는 `client_key` 필드가 없다
"""
from __future__ import annotations

import os
import subprocess
import sys
import threading

from ..paths import find_upwards, is_wsl

# 디스크립터와 범용 클라이언트는 테스터 쪽에 있다. 베껴 오면 판본이 갈린다.
#   colcon --symlink-install 은 __file__ 을 빌드 디렉터리로 주므로 realpath 로 푼다.
ENV_TESTER_DIR = 'EAGLEEYE_GRPC_TESTER_DIR'


def default_tester_dir():
    """gRPC 스텁이 있는 tools/morai-grpc-tester. 못 찾으면 None.

    올라가는 횟수를 세지 않는다 (`paths.find_upwards` 참고).
    """
    env = os.environ.get(ENV_TESTER_DIR)
    if env:
        return env
    return find_upwards('tools', 'morai-grpc-tester', start=__file__)


def default_targets():
    """시뮬레이터 gRPC 주소 후보를 우선순위대로.

    **WSL 에서는 127.0.0.1 이 Windows 에 닿지 않는다.** NAT 모드에서 WSL 은 자기
    루프백을 갖기 때문이다(mirrored 에서는 닿았다). 시뮬레이터는 Windows 쪽에
    있으므로 기본 게이트웨이로 가야 한다. 그 주소는 WSL 을 재시작할 때마다
    바뀌므로 매번 찾는다.

    `ros2/scripts/_set_transform.py` 와 `autonomous_driving/config/vehicle_spec.py`
    에도 같은 처리가 있다.
    """
    out = []
    if is_wsl():
        try:
            r = subprocess.run(['ip', 'route', 'show', 'default'],
                               capture_output=True, text=True, timeout=2)
            for token in r.stdout.split():
                if token.count('.') == 3:
                    out.append(token + ':7789')
                    break
        except Exception:                       # noqa: BLE001
            pass
    out.append('127.0.0.1:7789')
    return out


class SimError(RuntimeError):
    pass


ACTOR = 'morai_sim_api.actor.Actor/'
SIM = 'morai_sim_api.simulation.Simulation/'
SIMULATOR = 'morai_sim_api.simualtor.Simulator/'   # MORAI 원본 오타 그대로다
SENSOR = 'morai_sim_api.sensor.Sensor/'
ENV_SVC = 'morai_sim_api.environment.Environment/'
MAP = 'morai_sim_api.map.Map/'
INFRA = 'morai_sim_api.infrastructure.Infrastructure/'   # 신호등 · 교차로 제어기


class SimClient:
    """시뮬레이터 gRPC 연결 하나. 여러 스레드가 함께 쓴다.

    주행 루프와 웹 요청이 같은 채널로 나가므로 호출을 락으로 직렬화한다.
    `disturb_lab.py` 가 같은 구조다.
    """

    def __init__(self, target=None, client_key='eagleeye-scenario',
                 timeout=5.0, tester_dir=None):
        # target 을 비우면 후보를 차례로 두드려 응답하는 것을 쓴다. WSL 에서는
        # 127.0.0.1 이 Windows 에 닿지 않으므로 게이트웨이를 먼저 본다.
        self.target = target or default_targets()[0]
        self._candidates = [self.target] if target else default_targets()
        self.key = client_key
        self.timeout = timeout
        self.lock = threading.RLock()

        base = tester_dir or default_tester_dir()
        if not base:
            raise SimError(
                'tools/morai-grpc-tester 를 찾지 못했다. 환경변수 %s 로 지정할 것'
                % ENV_TESTER_DIR)
        if base not in sys.path:
            sys.path.insert(0, base)
        try:
            import catalog as catalog_mod
            import client as client_mod
        except ImportError as exc:
            raise SimError('gRPC 도구를 불러오지 못했다: %s' % exc)

        self._client = client_mod
        self._catalog = catalog_mod.load_descriptor_set(
            os.path.join(base, 'descriptors', 'morai.desc'))
        self._conn = client_mod.Connection()

    # ── 호출 ────────────────────────────────────────────────
    def call(self, method, payload=None, timeout=None):
        """실패하면 SimError 를 던진다."""
        with self.lock:
            out = self._client.invoke(
                self._conn, self._catalog, self.target, method, payload or {},
                timeout=timeout or self.timeout)
        if out.get('ok') is False:
            raise SimError('%s 거부됨: %s' % (method, out.get('error')))
        responses = out.get('responses') or [{}]
        return responses[0]

    def soft(self, method, payload=None, timeout=None):
        """실패해도 예외를 올리지 않는다. 실패하면 None."""
        try:
            return self.call(method, payload, timeout)
        except Exception:                       # noqa: BLE001
            return None

    def close(self):
        with self.lock:
            try:
                self._conn.close()
            except Exception:                   # noqa: BLE001
                pass

    # ── 자주 쓰는 것 ────────────────────────────────────────
    def actor(self, vid):
        return {'id': {'value': str(vid)}, 'object_type': 'OBJECT_TYPE_VEHICLE',
                'client_key': self.key}

    def states(self, timeout=None):
        """차량 상태를 {id: state} 로.

        **client_key 를 넣어도 걸러 주지 않는다.** 실측 — 다른 키로 만든 액터와
        시뮬레이터 자신의 Ego, gRPC 로 띄운 NPC 까지 전부 온다. 우리 것만 보려면
        id 로 직접 고른다.

        `vehicle` 만 켜므로 보행자와 장애물은 오지 않는다. 그 시나리오가 생기면
        필터를 늘려야 하는데, 그때는 id 공간이 겹치는지 먼저 확인할 것 —
        여기 키는 id 뿐이라 겹치면 차량이 가려진다.
        """
        res = self.call(ACTOR + 'GetAllActorsState',
                        {'client_key': self.key, 'vehicle': True}, timeout)
        return {s['actor_info']['id']['value']: s for s in (res.get('states') or [])}

    def version(self):
        return (self.soft(SIMULATOR + 'GetSimulatorVersion') or {}).get('value') or '?'

    def ping(self, timeout=3.0):
        """응답하는 주소를 찾는다. 찾으면 self.target 을 그것으로 고정한다."""
        for candidate in self._candidates:
            self.target = candidate
            try:
                self.call(SIMULATOR + 'GetSimulatorVersion', timeout=timeout)
                return True
            except Exception:                   # noqa: BLE001
                continue
        return False


# ── 상태 읽기 도우미 ───────────────────────────────────────
def xy_of(state):
    loc = (state.get('transform') or {}).get('location') or {}
    return (float(loc.get('x', 0.0)), float(loc.get('y', 0.0)))


def z_of(state):
    return float(((state.get('transform') or {}).get('location') or {}).get('z', 0.0))


def yaw_of(state):
    return float(((state.get('transform') or {}).get('rotation') or {}).get('z', 0.0))


def speed_kmh(state):
    """ActorState.velocity 는 **이미 km/h** 다. 3.6 을 곱하면 안 된다."""
    v = state.get('velocity') or {}
    return float(v.get('x', 0.0))


def yaw_rate(state):
    return float((state.get('angular_velocity') or {}).get('z', 0.0))


# ── 객체 종류 ──────────────────────────────────────────────
#
# 참값 AD 의 `ObjectInfo.type` 규약 (`ad/object_info.py`)
#   0 = 사람 · 1, 2 = 차량 · 3 = 신호등 · 그 밖 = **무시된다**
#
# ACC 는 이 값으로 정지 거리를 고른다 — 사람 8 m, 차량 5 m. 회피(lattice)도
# 차량(1, 2)만 비껴간다. 그래서 여기서 잘못 매기면 조용히 위험해진다.
#
# 장애물(OBSTACLE)을 2 로 넣는 이유: 그 밖으로 두면 ACC 가 `continue` 로 건너뛰어
# **도로 위 고장차나 라바콘 앞에서 감속을 아예 하지 않는다.** 차량과 같은
# 2.5 m 경로 이격 기준을 쓰므로 길가에 있는 것은 어차피 걸러진다.
OBJECT_TYPES = {
    'OBJECT_TYPE_PEDESTRIAN': 0,
    'OBJECT_TYPE_VEHICLE': 1,
    'OBJECT_TYPE_OBSTACLE': 2,
}
UNKNOWN_OBJECT_TYPE = 1        # 모르면 차량으로 본다. 무시하는 것보다 안전하다


def type_of(state):
    """ActorState 를 참값 AD 의 `ObjectInfo.type` 으로.

    실측(2026-09-15) — `GetAllActorsState` 는 gRPC 로 띄운 NPC 도 돌려주고
    `actor_info.object_type` 에 제 종류를 담아 준다. 전에는 이 값을 버리고
    전부 1(차량)로 넘겼다.
    """
    kind = ((state.get('actor_info') or {}).get('object_type') or '')
    return OBJECT_TYPES.get(kind, UNKNOWN_OBJECT_TYPE)


def link_of(state):
    """시뮬레이터가 보는 현재 MGeo 링크 id. 없으면 빈 문자열.

    **주행 판단에 쓰면 안 된다.** 회피로 옆으로 벌어져 있으면 이 값이 옆 차선을
    가리킨다. 차선 정보는 경로점 번호로 봐야 한다 (`reference` 의 `mgeo/lane_map.py`
    가 좌표 기반을 거부한 이유와 같다). 기록해 두고 사후 검증에만 쓴다.
    """
    info = ((state.get('vehicle_state') or {}).get('current_link_info') or {})
    return str(((info.get('id') or {}).get('value') or ''))
