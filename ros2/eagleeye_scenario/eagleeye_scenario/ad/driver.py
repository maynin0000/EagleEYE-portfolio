# -*- coding: utf-8 -*-
"""SUSPECT 를 모는 참값 주행 — `reference/morai_standard` 를 **그대로** 쓴다.

여기 있는 것은 주행 로직이 아니라 **어댑터**다. 관리 페이지와 ROS 파라미터가
만지는 납작한 손잡이를 원본 설정(`config.json` 과 같은 모양의 dict)으로 옮기고,
경로를 `Point` 목록으로 바꿔 `AutonomousDriving` 에 넘긴다. 제어 한 주기는
원본 `execute()` 가 그대로 돌린다 — 이 파일에 베껴 온 계산은 없다.

예전에는 원본 모듈 열 개를 `ad/` 로 복사하고 `execute()` 까지 우리가 조립했다.
그 사이 원본에 들어온 조향 변화율 상한 · PID feedforward · 경로 재탐색 처리가
사본에는 오지 않았다 (S15P21A205-198). 어디서 가져오는지는 `ad/__init__.py`.

## 원본과 다르게 두는 것

설정으로 되는 것은 설정으로 둔다 (`SCENARIO_OVERRIDES`). 코드로 남은 것은 둘.

  · **차선 정보가 없으면 회피를 하지 않는다.** 원본은 그 경우 방향 제한 없이
    양옆을 다 시도하는데(차선 정보가 없는 `path.csv` 경로용 폴백), 우리 구조에서
    차선 정보가 비는 경우는 ROS 2 전송뿐이다 — `nav_msgs/Path` 에 링크 id 를
    실을 자리가 없어서다. 거기서 원본 폴백이 발동하면 갓길과 반대 차로를
    구분하지 못한 채 벌린다. `_gate_avoidance` 가 계획기를 빼 둔다.
  · **경로보다 큰 곡률 창은 줄여서 넘긴다** (`_profile_window`). 원본은 MGeo
    전 구간을 도는 긴 경로만 써서 이 자리를 밟지 않는다.
  · **회피 계획기를 감싼 것으로 바꿔 끼운다** (`ad/lattice.py`, S15P21A205-241).
    원본은 전방에 객체가 있기만 하면 비껴가지 않더라도 경로를 차의 현재 횡위치에
    다시 붙여, 횡편차가 줄지 않고 굳는다. 원본을 고치지 않고 `plan()` 앞뒤에만
    규칙을 얹는다.

## 이상주행은 여기서 만들지 않는다

SUSPECT 의 이상 거동은 **gRPC `SetVehicleDisturbance` 하나**로만 만든다.
이 파일은 정상 주행만 지령하고, 화면에 보이는 흔들림은 전부 시뮬레이터가 더한
것이다. `disturb_lab.py` 가 확인한 구조 그대로다.

한때 "참값 AD 는 30 Hz 폐루프라 외란을 너무 빨리 되돌린다" 는 걱정 때문에
조향 출력에 반응 지연과 과보정 배율을 거는 손잡이를 달았다가 **뺐다.**
자전거 모델로 KIAPI 주력 루프를 45 초 달려 재 보니 쓸 수 있는 구간이 없다.

    지연 0.2 s 까지   배율 1.0/1.2/1.5 모두 최대 횡편차 0.62~0.63 m (효과 없음)
    지연 0.3 s        배율 1.2 에서 1.74 m, 1.5 에서 5.17 m
    지연 0.4 s        배율 1.2 에서 347 m (도로 이탈)

폐루프 출력에 지연을 걸면 등급이 매겨지는 거동이 아니라 **안정성 절벽**이 된다.
0.1 초 사이에 "아무 일도 없음" 에서 "도로 밖" 으로 넘어간다.

뺀 이유는 하나 더 있다. 명세 §3.10 은 정상과 이상을 **같은 생성기에서 파라미터만
다르게** 만들라고 한다. 외란 주입과 별개의 생성기를 하나 더 두면 판별기가 주행
행동이 아니라 생성기 흔적을 학습한다.

## 회피·추월은 기록으로 가려낼 수 있어야 한다

둘 다 이상주행과 구분되지 않는 횡방향 움직임이다. 그래서 `runtime/recorder.py`
가 회피 오프셋 · 속도 제한과 추월 상태를 매 샘플 남긴다. 주입 구간 밖에서
요레이트가 튄 것이 무엇 때문인지를 사후에 가릴 수 있어야 한다.
"""
from __future__ import annotations

import math

from . import AutonomousDriving, Point, SteeringRateLimiter, load_defaults
from .lattice import ScenarioLatticePlanner

# 시나리오 운용이 원본 `config.json` 과 **다르게** 두는 값. 여기 없는 값은 전부
# 원본 그대로다 — PID 게인 · ACC 게인 · pure pursuit · 차량 제원 예비값 · 추월
# 파라미터가 다 그렇다. 예전 사본은 그것들을 손으로 베껴 적어 두 벌이 됐다.
SCENARIO_OVERRIDES = {
    'map': {
        # 경로는 밖에서 준다 (관리 페이지가 고른 경로). MGeo 도 path.csv 도
        # 읽지 않으므로 경로 코드를 지운다 — 남겨 두면 `load_defaults` 가
        # use_mgeo_path 를 다시 켠다.
        'route': None,
        'use_mgeo_path': False,
        'is_closed_path': False,     # A->B 경로다. 끝에서 선다
        # 계획 지평. 0.5 m 간격에서 50 m 다. **회피를 시작하는 거리가 곧 이 값이다** —
        #   장애물이 이 창에 들어와야 후보 경로와 충돌 판정이 나기 때문이다.
        #
        #   차선 폭 3.5 m 를 횡가속 2.5 m/s^2 안에서 벌리려면 40 km/h 에서 32 m 가 필요하다.
        #   예전 값(50점 = 25 m)으로는 그 기동이 아예 불가능해서, ACC 가 거의 멈출 때까지
        #   감속한 뒤에야 비껴갔다 — 장애물 8.5 m 앞 · 5.7 km/h 에서 시작, 통과 중 0 km/h.
        #
        #   **아래로 더 줄이면 절벽이 있다** (실측, 램프 상한 40 m · 40 km/h).
        #       50 m -> 51 m 앞에서 시작 · 통과 29.6 km/h   (여유 36%)
        #       45 m -> 46 m 앞           · 통과 28.9 km/h   (여유 22%)
        #       40 m -> 41 m 앞           · 통과  5.0 km/h   기동이 성립하지 않아 다시 크롤링
        #   40 m 에서 필요 횡가속이 2.48 로 한계 2.5 에 붙어 버린다. 45 m 가 하한이고
        #   50 m 는 그 위의 첫 안전값이다. 관리 페이지는 이 값을 미터로 받아
        #   경로 간격으로 환산해 내려보낸다 (`runtime/runner.py`).
        'local_path_size': 100,
    },
    'control': {
        'pid': {
            # **SUSPECT(G80)의 종방향 실측값이다** (S15P21A205-242, 2026-09-24,
            # `runs/20260924-215056-longitudinal`). 원본 계수는 **2017_Kia_Sorento**
            # 주행 기록으로 맞춘 것이고(`control/pid.py` 머리말), SUSPECT 는 G80,
            # PATROL 은 GV70 다 — 셋이 다른 차다 (`sim/world.py` 의 `vehicle_spec`).
            #
            # 종방향 제어는 차량 모델의 역이라(`control/pid.py` 의 feedforward) 모델이
            # 틀리면 그만큼 스로틀을 덜 넣고, 그 몫은 P 항의 오차로만 메워진다.
            # 오차가 적분 밴드(1.0 m/s)보다 커서 적분도 멈춰 있고(i_gain 0.0001 은
            # 밴드 안이어도 한 주행에서 스로틀 0.003 을 만든다) **미달분이 그대로
            # 굳는다.** 원본 계수로 실측 — 설정 40 -> 34.8 · 50 -> 45.8 · 60 -> 55.0.
            #
            # `scripts/measure_longitudinal.py` 가 제어기를 빼고 일정 스로틀·일정
            # 제동을 넣어 계수를 푼다 (계단 11개 · R^2 0.962) —
            #
            #     dv/dt = 1.765 x throttle - 9.141 x brake - 0.0532 x v - 0.0871
            #
            # **제동 계수가 원본 값으로 되돌아온 것이 이 측정의 자기검증이다**
            # (1/9.141 = 0.1094 vs 원본 0.1060). 어긋난 것은 스로틀 이득이다 —
            # 이 차는 같은 스로틀에 Sorento 의 1/2.9 만큼만 가속한다. 그래서
            # 40 km/h 유지에 스로틀 0.38 이 드는데 원본 설정의 feedforward 는
            # 0.28 만 낸다. 그 차이가 p_gain 0.075 를 거쳐 약 5 km/h 의 상시
            # 미달이 된다.
            #
            # **저항 두 항은 계단 값이 아니라 폐루프 정착점에서 뽑았다.** 스로틀 ->
            # 힘 관계가 볼록해서(0.15~0.50 구간 기울기 1.7 · 0.50~0.90 구간 3.9)
            # 개루프 계단으로 잰 저항이 폐루프에 그대로 옮겨지지 않는다 — 계단
            # 값을 그대로 넣으면 40·50 은 맞는데 60 이 62.5 로 넘어갔다. 참값 AD 로
            # 40·50·60 을 직접 달려 정착 속도와 그때 나간 스로틀을 재고, 그 세 점을
            # 잇는 직선을 feedforward 가 내도록 뒤집었다 (`u = 0.0226 v + 0.134`).
            #
            # 예전 판은 이 어긋남을 `drag_constant` 하나로 덮으려 했다(0.8909,
            # S15P21A205-198). 이득 오차를 상수항으로 흡수한 것이라 구간이 바뀌면
            # 다시 어긋난다 — 40·50 두 점으로 되풀면 drag_per_speed 가 0.05 에서
            # 0.0098 로 주저앉는 것이 그 증거였다.
            #
            # 검증 (새로 스폰한 SUSPECT · 902 m 직선 · 정착 5초 평균)
            #
            #     설정 40 -> 40.7      50 -> 49.5      60 -> 57.7
            #     고치기 전 34.8           45.8            55.0
            #
            # 60 에 2.3 km/h 가 남는다. 그 속도대는 저항이 가파르게 서는 구간이라
            # 직선 하나로 40~60 을 다 맞출 수 없다 — 더 맞추려면 40 쪽이 넘친다.
            #
            # **차량·맵·노면이 바뀌면 다시 재야 한다.** 위 스크립트를 다시 돌린다.
            'throttle_per_accel': 0.5666,
            'brake_per_decel': 0.1094,
            'drag_per_speed': 0.0398,
            'drag_constant': 0.2366,
        },
    },
    'planning': {
        # 데이터 수집 속도. 원본은 60 km/h 로 KIAPI 를 돈다.
        'velocity_profile': {'max_velocity': 40.0},
        'lattice_planner': {
            # 램프(횡방향으로 옮겨가는 구간) 상한. 40 km/h 에 필요한 32 m 가
            # 들어가야 한다. `local_path_size` 와 짝이다 — 지평만 늘리고 램프
            # 상한이 짧으면 여전히 선다 (50 m/25 m 조합 실측: 51 m 앞에서
            # 시작했으나 통과 속도 0 km/h).
            'transition_distance': 40.0,
        },
    },
}

# 납작한 손잡이 -> 원본 설정의 자리. 관리 페이지와 ROS 파라미터가 이 이름으로 온다.
PARAM_PATH = {
    'sampling_rate': ('common', 'sampling_rate'),
    'wheelbase': ('common', 'wheelbase'),
    'vehicle_length': ('common', 'vehicle_length'),
    'max_steering': ('common', 'max_steering'),
    'front_overhang': ('common', 'front_overhang'),
    'vehicle_width': ('common', 'vehicle_width'),
    'is_closed_path': ('map', 'is_closed_path'),
    'local_path_size': ('map', 'local_path_size'),
    'max_velocity': ('planning', 'velocity_profile', 'max_velocity'),
    'road_friction': ('planning', 'velocity_profile', 'road_friction'),
    'window_size': ('planning', 'velocity_profile', 'window_size'),
}

# 경로를 다시 깔아야 반영되는 손잡이 (속도 프로파일 · 국소 경로 길이).
REPLAN_KEYS = ('max_velocity', 'road_friction', 'window_size',
               'local_path_size', 'is_closed_path')


def ad_config(overrides=None):
    """참값 AD 설정 한 벌. 원본 `config.json` 위에 시나리오 기본값을 얹는다.

    `overrides` 는 같은 모양의 dict 다. 깊게 겹쳐 쓰므로 고칠 값만 적으면 된다.
    """
    config = load_defaults(SCENARIO_OVERRIDES)
    if overrides:
        _merge(config, overrides)
    return config


def _merge(base, overlay):
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


def _flat_defaults():
    """손잡이의 기본값. **원본 설정에서 읽는다** — 여기 베껴 적지 않는다."""
    config = ad_config()
    flat = {}
    for key, path in PARAM_PATH.items():
        node = config
        for step in path:
            node = node[step]
        flat[key] = node
    flat['sampling_rate'] = float(flat['sampling_rate'])
    flat['local_path_size'] = int(flat['local_path_size'])
    flat['is_closed_path'] = bool(flat['is_closed_path'])
    # 횡방향 회피(lattice)와 느린 앞차 추월. 둘 다 차선 정보가 있어야 돈다.
    flat['avoid'] = True
    flat['overtake'] = True
    return flat


DEFAULTS = _flat_defaults()


class SuspectDriver:
    """경로 하나를 받아 그 위를 달린다. 경로는 언제든 갈아 끼울 수 있다.

    원본 `AutonomousDriving` 을 들고 있다가(`self.ad`) 계획기·제어기를 그대로
    내보낸다 — `path_manager` · `lattice_planner` · `pid` · `target_velocity` 는
    원본 것이다. **경로가 아직 없으면 원본 객체도 없어서 전부 `None` 이다.**
    원본은 경로 없이 만들면 MGeo 를 읽으러 가므로 경로가 올 때 만든다.
    """

    # 원본으로 그대로 넘기는 이름. 기록·로그가 경로 전에 물어볼 수 있으므로
    # 없으면 None 을 준다 (AttributeError 로 주행을 끊지 않는다).
    _DELEGATED = (
        'path_manager', 'lattice_planner', 'overtake_planner', 'stop_line_planner',
        'pid', 'pure_pursuit', 'steering_filter', 'adaptive_cruise_control',
        'forward_object_detector', 'target_velocity', 'current_lane',
        'turn_signal', 'is_closed_path', 'path_offsets', 'stop_line_map',
    )

    def __init__(self, path_points=None, params=None, traffic_light_list=None):
        self.cfg = dict(DEFAULTS)
        if params:
            self.cfg.update({k: v for k, v in params.items()
                             if k in DEFAULTS and v is not None})

        self.config = ad_config()
        # 손잡이로 끌 수 있는 계획기의 설정을 따로 들고 있는다. 꺼 두었다가
        # 다시 켤 때 되살릴 것이 필요하다.
        self._lattice_config = self.config['planning'].get('lattice_planner')
        self._overtake_config = self.config['planning'].get('overtake')
        if traffic_light_list:
            self.config['map']['traffic_light_list'] = list(traffic_light_list)
        self._sync_config()

        self.ad = None               # 경로가 오면 만든다
        self.path = []
        self.lane_map = None         # 없으면 회피를 하지 않는다 (`_gate_avoidance`)
        self._lattice = None         # 원본이 만든 회피 계획기. 꺼도 버리지 않는다

        if path_points:
            self.set_path(path_points)

    def __getattr__(self, name):
        if name in SuspectDriver._DELEGATED:
            ad = self.__dict__.get('ad')
            return None if ad is None else getattr(ad, name)
        raise AttributeError('%r 에 %r 가 없다' % (type(self).__name__, name))

    # ── 설정 ────────────────────────────────────────────────
    def _sync_config(self):
        """납작한 손잡이를 원본 설정에 밀어 넣는다."""
        for key, path in PARAM_PATH.items():
            node = self.config
            for step in path[:-1]:
                node = node.setdefault(step, {})
            node[path[-1]] = self.cfg[key]
        # 추월은 설정 유무로 켜고 끈다 (원본 `set_path` 가 매번 다시 세운다).
        self.config['planning']['overtake'] = (
            self._overtake_config if self.cfg['overtake'] else None)
        # 회피는 설정을 남겨 둔다. 원본이 `__init__` 에서 한 번만 세우므로
        # 끄고 켜는 것은 `_gate_avoidance` 가 계획기를 빼고 넣어서 한다.
        self.config['planning']['lattice_planner'] = self._lattice_config

    def update_params(self, values):
        """바뀐 손잡이를 반영한다. 경로를 다시 깔아야 하면 True 를 돌려준다.

        원본은 제어기를 `__init__` 에서 한 번 세우고 `set_path` 로도 다시 세우지
        않는다. 그래서 이미 세워진 것에는 값을 직접 넣어 준다 — 그러지 않으면
        시나리오 노드가 보내 주는 차량 제원이 조용히 버려진다.
        """
        replan = False
        for key, value in values.items():
            if key not in DEFAULTS or value is None:
                continue
            self.cfg[key] = value
            replan = replan or key in REPLAN_KEYS
        self._sync_config()
        self._apply_spec()
        return replan

    def _apply_spec(self):
        """이미 세워진 제어기에 차량 제원을 넣는다."""
        if self.ad is None:
            return
        common = self.config['common']
        self.ad.pure_pursuit.wheelbase = common['wheelbase']
        self.ad.adaptive_cruise_control.vehicle_length = common['vehicle_length']
        # 조향 변화율 상한은 최대 조향각으로 한 주기 허용량을 미리 계산해 둔다.
        # 제원이 바뀌면 그 값도 다시 잡아야 한다 (`control/steering_filter.py`).
        steering = self.config['control'].get('steering') or {}
        self.ad.steering_filter = SteeringRateLimiter(
            steering.get('max_rate'), math.radians(common['max_steering']),
            1.0 / float(common['sampling_rate']))

    # ── 경로 ────────────────────────────────────────────────
    @property
    def ready(self):
        return self.ad is not None and len(self.path) >= 2

    def set_path(self, path_points, is_closed_path=None, lane_map=None,
                 stop_line_map=None):
        """새 경로로 갈아 끼운다. 속도 프로파일도 다시 만든다.

        `lane_map` 은 경로점 번호로 차선 정보를 주는 것이다(`mgeo/lanes.py`).
        **없으면 회피를 하지 않는다** (`_gate_avoidance`).
        """
        points = [p if isinstance(p, Point) else Point(p[0], p[1])
                  for p in (path_points or [])]
        if len(points) < 2:
            raise ValueError('경로에 점이 %d 개뿐이다. 최소 2개가 필요하다' % len(points))

        closed = (self.cfg['is_closed_path'] if is_closed_path is None
                  else bool(is_closed_path))
        self.cfg['is_closed_path'] = closed
        self._sync_config()
        # 곡률 창은 이 경로에 맞게 줄여서 넘긴다 (`_profile_window`).
        self.config['planning']['velocity_profile']['window_size'] = \
            self._profile_window(len(points))

        if self.ad is None:
            self.ad = AutonomousDriving(
                config=self.config, path=points, lane_map=lane_map,
                stop_line_map=stop_line_map, is_closed_path=closed)
            self._lattice = self._scenario_lattice()
            self._apply_spec()
        else:
            self.ad.set_path(points, is_closed_path=closed, lane_map=lane_map,
                             stop_line_map=stop_line_map)

        self.path = points
        self.lane_map = lane_map
        self._gate_avoidance()

        # 프로파일은 경로점과 1:1 이어야 한다. `get_local_path` 가 경로점 번호로
        # 바로 읽고, `_limit_deceleration` 이 같은 번호로 경로를 짚는다. 원본이
        # 또 바뀌어 이 관계가 깨지면 주행 중 IndexError 가 아니라 여기서 걸린다.
        profile = len(self.ad.path_manager.velocity_profile)
        if profile != len(points):
            raise ValueError('속도 프로파일이 %d 개인데 경로점은 %d 개다'
                             % (profile, len(points)))

    def _scenario_lattice(self):
        """원본이 세운 회피 계획기를 우리 것으로 바꾼다 (`ad/lattice.py`).

        **원본이 세우지 않았으면 우리도 세우지 않는다.** `MORAI_AVOID=0` 으로 만든
        주행과 `lattice_planner` 설정이 없는 주행이 그렇다 — 그 판단은 원본이
        하고, 여기서는 결과만 본다.

        세우는 인자는 원본이 쓰는 것과 같은 자리에서 읽는다 (`runtime/patrol.py`
        가 제 것을 세우는 줄과도 같다). 여기서 값을 베껴 적으면 두 벌이 된다.
        """
        if self.ad.lattice_planner is None:
            return None
        return ScenarioLatticePlanner(
            sampling_rate=float(self.config['common']['sampling_rate']),
            **self._lattice_config)

    def _gate_avoidance(self):
        """차선 정보가 없거나 손잡이가 꺼져 있으면 회피 계획기를 빼 둔다.

        계획기 자체는 버리지 않는다 — 주행 중에 다시 켤 수 있어야 한다.
        `MORAI_AVOID=0` 으로 만든 주행은 원본이 아예 세우지 않으므로
        (`self._lattice` 가 None) 여기서도 켜지지 않는다.
        """
        enabled = bool(self.cfg['avoid']) and self.lane_map is not None
        if enabled and self._lattice is not None:
            self._lattice.reset()
        self.ad.lattice_planner = self._lattice if enabled else None

    # 곡률 창의 하한. 원본 `set_velocity_profile` 이 끝 10 점을 0 으로 두므로 창이
    # 10 보다 작으면 마지막 두 구간이 겹쳐 프로파일이 경로보다 길어진다.
    MIN_PROFILE_WINDOW = 10

    def _profile_window(self, path_size):
        """이 경로에서 쓸 곡률 창 크기. 설정값이 경로에 비해 크면 줄인다.

        원본은 열린 경로의 프로파일을 `[max]*window + 곡률 + [max] + [0]*10` 으로
        잇는데, 이 길이가 경로점 수와 같아지는 것은 `window <= path_size/2` 일 때뿐이다.
        더 크면 중간 `range` 들이 음수 구간이 되어 프로파일이 경로보다 길어진다
        (실측: 경로 3 점 · 창 25 -> 프로파일 50 개).

        예전에는 그 여분을 아무도 읽지 않아 조용히 지나갔지만, 원본이
        `_limit_deceleration` 을 들이면서 **프로파일 번호로 경로를 짚기
        시작했다.** 짧은 경로에서 IndexError 로 죽는다 — 관리 페이지에서 가까운
        두 점을 고르면 닿는 자리다.

        원본은 MGeo 전 구간을 도는 긴 경로만 써서 이 자리를 밟지 않는다. 그래서
        원본을 고치지 않고 **넘기는 창 크기를 줄여서** 피한다.

        우리 경로는 `graph.route_between` 이 0.5 m 간격으로 다시 깐다. 설정값
        25 를 그대로 쓰는 것은 50 점(25 m) 이상, 거절은 20 점(10 m) 미만이다.
        관리 페이지에서 시작과 목표를 거의 같은 자리에 찍어야 닿는다.
        """
        if path_size < 2 * self.MIN_PROFILE_WINDOW:
            raise ValueError(
                '경로점이 %d 개뿐이다. 속도 프로파일에 최소 %d 개가 필요하다'
                % (path_size, 2 * self.MIN_PROFILE_WINDOW))
        return max(self.MIN_PROFILE_WINDOW,
                   min(int(self.cfg['window_size']), path_size // 2))

    # ── 제어 한 주기 ────────────────────────────────────────
    def execute(self, vehicle_state, dynamic_object_list, current_traffic_light):
        """제어 출력과 지금 따라가는 국소 경로를 돌려준다. **원본 그대로다.**"""
        if not self.ready:
            raise RuntimeError('경로가 아직 없다. set_path() 를 먼저 부를 것')
        return self.ad.execute(vehicle_state, dynamic_object_list,
                               current_traffic_light)

    # ── 상태 ────────────────────────────────────────────────
    def snapshot(self):
        """기록·표시용 현재 상태."""
        overtake = self.overtake_planner
        return {
            'waypoint': (self.path_manager.current_waypoint
                         if self.path_manager else None),
            'path_points': len(self.path),
            'target_velocity': self.target_velocity,
            'overtake': (overtake.state if overtake is not None
                         and overtake.active else None),
        }
