# -*- coding: utf-8 -*-
"""참값 기반 자율주행 조립 — SUSPECT 를 모는 주행 로직.

`reference/morai_standard` 의 `autonomous_driving.py` 를 옮긴 것이다. 달라진 점은 둘.

  · `Config` 싱글턴과 `config.json` 을 쓰지 않는다. 경로와 파라미터를 인자로 받는다.
    시나리오 노드가 관리 페이지에서 정한 경로를 ROS 2 `nav_msgs/Path` 로 보내오므로
    MGeo 도, 고정 CSV 도 여기서 읽지 않는다.
  · 경로를 주행 중에 갈아 끼울 수 있다 (`set_path`).

ROS 도 MORAI 도 모른다. 단위는 전부 SI 다 — 조향은 라디안이고, MORAI 의 -1~1
정규화와 부호 뒤집기는 노드의 전송 경계에서만 일어난다.

이 파일이 쓰는 모듈(`path_manager` · `pure_pursuit` · `pid` ·
`adaptive_cruise_control` · `forward_object_detector` · `lattice_planner`)은
`reference/morai_standard` 에서 **import 줄만 고쳐 그대로 가져왔다.** 실측으로
검증된 코드라 손대지 않는다. `mgeo/lanes.py` 는 예외다 — 원본이 MGeo 객체를 받고
우리는 `link_set.json` dict 를 받아 byte 단위로 같지 않다.

`obstacles.py` 도 원본에 없는 우리 것이다. 잠긴 파일을 고치지 않고 **입력을 고쳐서**
회피 계획을 바로잡는다. 왜 필요한지는 그 파일 머리말에 실측과 함께 적었다.

## 회피는 차선 정보가 있을 때만 한다

주변 NPC 교통을 비껴가라고 켜 두었다. **원본과 다른 점이 하나 있다** — 차선 정보
(`lane_map`)가 없으면 회피를 아예 하지 않는다. 원본은 그 경우 방향 제한 없이
양옆을 다 시도하는데, 우리 구조에서 차선 정보가 비는 경우는 ROS 2 전송뿐이고
(`nav_msgs/Path` 에 링크 id 를 실을 자리가 없다) 거기서 폴백이 발동하면 갓길과
반대 차로를 구분하지 못한 채 벌린다.

회피 기동은 이상주행과 구분되지 않는 횡방향 움직임이다. 그래서 `runtime/recorder.py`
가 회피 오프셋과 속도 제한을 매 샘플 남긴다. 주입 구간 밖에서 요레이트가 튄 것이
회피 때문인지 아닌지를 사후에 가릴 수 있어야 한다.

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

외란만으로 부족한 것이 실측으로 드러나면, 손잡이를 되살리는 대신 생성기를
하나로 유지한 채(횡방향 목표 오프셋 방식) 다시 설계한다.
"""
from __future__ import annotations

import os

from . import obstacles
from .adaptive_cruise_control import AdaptiveCruiseControl
from .control_input import ControlInput
from .forward_object_detector import ForwardObjectDetector
from .lattice_planner import LatticePlanner
from .path_manager import PathManager
from .pid import Pid
from .point import Point
from .pure_pursuit import PurePursuit

# 기본값은 reference/morai_standard 의 config.json 과 같다.
#   차량 제원(축거·전장·최대조향각)은 시뮬레이터에서 읽어 덮어쓰는 것이 원칙이다.
#   아래 값은 시뮬레이터에 닿지 못했을 때 쓰는 예비값이며 2021_Hyundai_GV70 기준이다.
#   max_steering 을 베껴 적었다가 36.25(실제 30.985)로 굳어 요구 조향의 85.5% 만
#   나간 적이 있다 (2026-09-11). 그래서 조회가 원칙이고 이건 예비값이다.
DEFAULTS = {
    'sampling_rate': 30.0,
    'vehicle_length': 4.8,
    'wheelbase': 2.78,
    'max_steering': 30.985,      # deg. front_steer 1.0 이 만드는 실제 조향각

    'is_closed_path': False,     # A->B 경로는 열린 경로다. 끝에서 선다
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
    #   50 m 는 그 위의 첫 안전값이다.
    #
    #   `transition_distance` 와 짝이다. 지평만 늘리고 램프 상한이 짧으면 여전히 선다
    #   (50 m/25 m 조합 실측: 51 m 앞에서 시작했으나 통과 속도 0 km/h).
    'local_path_size': 100,

    'max_velocity': 40.0,        # km/h
    'road_friction': 0.15,
    'window_size': 25,           # 0.5 m 간격에서 25 m 곡률 창

    'acc_velocity_gain': 0.5,
    'acc_distance_gain': 1.0,
    'acc_time_gap': 0.8,

    'p_gain': 0.075,
    # **원본(config.json)의 0.0001 이 아니다.** 원본 값으로는 목표 속도에 영원히
    # 도달하지 못한다 — P 항만으로 도는 것과 같아서, 오차가 사라지는 곳이 아니라
    # `p_gain x 오차` 가 필요 throttle 과 같아지는 곳에 선다.
    #
    #   2026-09-15 실측 (`runs/20260915-162258-scenario`, 40 km/h 설정, 100 s)
    #     직선 링크 하나 위에서 throttle 0.32 가 60 초간 붙박이 · 속도 26.5 km/h
    #     같은 런으로 적합한 종방향 특성  a = 1.405 u - 0.151 v + 0.658
    #       26.5 km/h 유지에 필요한 throttle 0.324 (측정 0.32 와 일치)
    #       40.0 km/h 유지에 필요한 throttle 0.727 <- 0.075 로는 오차 35 km/h 가 필요
    #     도달 속도 ~= 0.41 x 설정 + 9.2 km/h. 설정 40 -> 26, 원본 설정 60 -> 34.
    #     **원본도 목표에 도달한 적이 없다.** 60 이라 티가 안 났을 뿐이다.
    #
    # 0.0001 은 이 오차를 지우기에 100 배쯤 작다. 98 초를 달려 기여분이 0.05 였다
    # (속도가 25.2 -> 26.6 으로 기어오르던 것이 그 적분항이다).
    #
    # 적합한 특성 위에서 다시 고른 값 — 오버슈트가 0 인 가장 빠른 쪽이다.
    #     0.0001  도달 못함 (26.4)      0.01   19.9 s 에 38 km/h · 오버슈트  0.0%
    #     0.005   58.3 s   (39.3)      0.02   10.2 s           · 오버슈트 +6.8%
    # 판별기 학습 데이터에 오버슈트가 섞이는 것이 20 초 늦게 도달하는 것보다 나쁘다.
    # 회피 속도 제한으로 목표가 떨어졌다 돌아오는 경우도 -1.0% 로 깨끗하게 풀린다
    # (`pid.py` 의 조건부 적분이 포화 중 누적을 막아 준다).
    'i_gain': 0.01,
    'd_gain': 0.025,

    'lfd_gain': 0.65,
    'min_lfd': 2.0,
    'max_lfd': 30.0,

    # 횡방향 회피(lattice). 주변 NPC 교통을 비껴가게 한다.
    'avoid': True,
}

# 회피 파라미터. reference/morai_standard 의 config.json 과 같다. 관리 페이지는
# 켜고 끄는 것만 다루므로 여기서 더 내려오지 않는다.
LATTICE_DEFAULTS = {
    'lane_offset_ratios': [0.5, 1.0],
    'default_lane_width': 3.5,
    # 램프(횡방향으로 옮겨가는 구간) 상한. 40 km/h 에 필요한 32 m 가 들어가야 한다.
    'transition_distance': 40.0,
    'min_transition': 2.0,
    'approach_margin': 5.0,
    'max_lateral_accel': 2.5,
    'sharp_speed': 2.0,
    'sharp_lateral_accel': 5.0,
    'return_time': 2.0,
    'collision_radius': 2.5,
    'offset_cost_gain': 1.0,
    'keep_cost_gain': 2.0,
    'blocked_cost': 1000.0,
    'traffic_light_zone': 25.0,
    'wait_timeout': 3.0,
}


class SuspectDriver:
    """경로 하나를 받아 그 위를 달린다. 경로는 언제든 갈아 끼울 수 있다."""

    def __init__(self, path_points=None, params=None, traffic_light_list=None):
        self.cfg = dict(DEFAULTS)
        if params:
            self.cfg.update({k: v for k, v in params.items()
                             if k in DEFAULTS and v is not None})

        self.traffic_light_list = list(traffic_light_list or [])
        self.forward_object_detector = ForwardObjectDetector(self.traffic_light_list)
        self.adaptive_cruise_control = AdaptiveCruiseControl(
            velocity_gain=self.cfg['acc_velocity_gain'],
            distance_gain=self.cfg['acc_distance_gain'],
            time_gap=self.cfg['acc_time_gap'],
            vehicle_length=self.cfg['vehicle_length'])
        self.pid = Pid(
            sampling_time=1.0 / float(self.cfg['sampling_rate']),
            p_gain=self.cfg['p_gain'], i_gain=self.cfg['i_gain'],
            d_gain=self.cfg['d_gain'])
        self.pure_pursuit = PurePursuit(
            wheelbase=self.cfg['wheelbase'], lfd_gain=self.cfg['lfd_gain'],
            min_lfd=self.cfg['min_lfd'], max_lfd=self.cfg['max_lfd'])

        # 한 주행만 회피를 끄고 싶을 때. 설정을 고쳤다 되돌리지 않아도 같은 경로에서
        # 켠 주행과 끈 주행을 비교할 수 있어야 한다 (원본과 같은 이름을 쓴다).
        if os.environ.get('MORAI_AVOID') == '0':
            self.cfg['avoid'] = False
        self.lattice_planner = (
            LatticePlanner(sampling_rate=self.cfg['sampling_rate'],
                           **LATTICE_DEFAULTS)
            if self.cfg['avoid'] else None)

        self.path = []
        self.path_manager = None
        self.lane_map = None             # set_path 가 받는다. 없으면 회피를 안 한다
        self.target_velocity = None      # 기록용. execute() 가 매 주기 갱신한다
        self.avoid_speed_limit = None    # 회피가 **실제로 건** 상한. 해제했으면 None
        self.current_lane = None         # 같은 이유. 회피 판단의 근거를 남긴다

        if path_points:
            self.set_path(path_points)

    # ── 경로 ────────────────────────────────────────────────
    @property
    def ready(self):
        return self.path_manager is not None and len(self.path) >= 2

    def set_path(self, path_points, is_closed_path=None, lane_map=None):
        """새 경로로 갈아 끼운다. 속도 프로파일도 다시 만든다.

        경로가 바뀌면 직전 추종 상태는 뜻을 잃으므로 PathManager 를 새로 만든다.
        PID 의 적분항과 직전 측정값도 함께 턴다 — 예전 경로에서 쌓은 값이
        새 경로의 첫 프레임에 그대로 나가면 안 된다.

        `lane_map` 은 경로점 번호로 차선 정보를 주는 것이다(`mgeo/lanes.py`).
        **없으면 회피를 하지 않는다.** 원본은 이 경우 방향 제한 없이 양옆을 다
        시도하는데 (차선 정보가 없는 path.csv 경로용 폴백), 우리 구조에서 lane_map
        이 비는 경우는 ROS 2 전송뿐이다. `nav_msgs/Path` 에는 링크 id 를 실을 자리가
        없어서다. 거기서 원본 폴백이 발동하면 갓길과 반대 차로를 구분하지 못한 채
        벌리게 된다 — 원본이 한동안 회피를 꺼 두었던 바로 그 상태다.
        """
        points = [p if isinstance(p, Point) else Point(p[0], p[1])
                  for p in (path_points or [])]
        if len(points) < 2:
            raise ValueError('경로에 점이 %d 개뿐이다. 최소 2개가 필요하다' % len(points))

        closed = (self.cfg['is_closed_path'] if is_closed_path is None
                  else bool(is_closed_path))
        self.path = points
        self.lane_map = lane_map
        self.path_manager = PathManager(points, closed, self.cfg['local_path_size'])
        self.path_manager.set_velocity_profile(
            max_velocity=self.cfg['max_velocity'],
            road_friction=self.cfg['road_friction'],
            window_size=self._profile_window(len(points)))
        # 프로파일은 경로점과 1:1 이어야 한다. `get_local_path` 가 경로점 번호로
        # 바로 읽고, `_limit_deceleration` 이 같은 번호로 `self.path` 를 짚는다.
        # 원본이 또 바뀌어 이 관계가 깨지면 주행 중 IndexError 가 아니라 여기서 걸린다.
        profile = len(self.path_manager.velocity_profile)
        if profile != len(points):
            raise ValueError('속도 프로파일이 %d 개인데 경로점은 %d 개다'
                             % (profile, len(points)))
        self.pid.previous_value = None
        self.pid.integral_error = 0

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
        `_limit_deceleration` 을 들이면서 **프로파일 번호로 `self.path` 를 짚기
        시작했다.** 짧은 경로에서 IndexError 로 죽는다 — 관리 페이지에서 가까운
        두 점을 고르면 닿는 자리다.

        원본은 MGeo 전 구간을 도는 긴 경로만 써서 이 자리를 밟지 않는다. 그래서
        `path_manager.py` 를 고치지 않고 **넘기는 창 크기를 줄여서** 피한다.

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
        """제어 출력과 지금 따라가는 국소 경로를 돌려준다.

        `reference/morai_standard` 의 `AutonomousDriving.execute` 와 같다. 다른 점은
        하나 — 차선 정보가 없으면 **회피를 하지 않는다** (`set_path` 주석 참고).
        원본은 그 경우 방향 제한 없이 회피한다.
        """
        if not self.ready:
            raise RuntimeError('경로가 아직 없다. set_path() 를 먼저 부를 것')

        local_path, planned_velocity = self.path_manager.get_local_path(vehicle_state)
        self.current_lane = self._current_lane()

        self.forward_object_detector._dynamic_object_list = dynamic_object_list
        object_info_dic_list = self.forward_object_detector.detect_object(vehicle_state)

        driving_path = local_path
        avoid_objects = ()
        if self.lattice_planner is not None and self.current_lane is not None:
            # 후보 경로와 만날 수 없는 객체는 빼고 넘긴다. 넣으면 멀리 앞서가는
            # 차 한 대가 기준 경로 복귀를 영영 막는다 (`ad/obstacles.py`).
            # ACC 는 아래에서 전체 목록을 그대로 본다 — 종방향은 멀리 봐야 한다.
            avoid_objects = obstacles.for_lattice(
                self.lattice_planner, local_path, dynamic_object_list,
                vehicle_state, self.current_lane)
            driving_path = self.lattice_planner.plan(
                local_path,
                avoid_objects,
                vehicle_state,
                self.traffic_light_list, lane=self.current_lane,
                # 신호를 모르면 진행 신호가 아닌 것으로 본다. 대기줄 추월을 막는
                # 쪽이 안전하다 (고장차 앞에서 계속 기다리게 될 수는 있다).
                go_signal=bool(current_traffic_light)
                and self.adaptive_cruise_control._is_go_signal(
                    current_traffic_light[1]))

        # 선택된 경로 기준으로 판단해야 이미 비껴간 차량 때문에 불필요하게 감속하지 않는다.
        self.adaptive_cruise_control.check_object(
            driving_path, object_info_dic_list, current_traffic_light)
        target_velocity = self.adaptive_cruise_control.get_target_velocity(
            vehicle_state.velocity, planned_velocity)
        # 회피 중에는 그 기동을 감당할 수 있는 속도로 제한한다. ACC 는 선택된 경로로
        # 판단하는데 회피 경로에는 장애물이 없으므로 프로파일 속도를 그대로 내준다.
        # **이미 비켜났으면 쓰지 않는다** — 그때의 상한은 추종 오차를 0 으로 나눈
        # 값이라 다 지나간 차를 3 km/h 로 기어가게 만든다 (`ad/obstacles.py`).
        if self.lattice_planner is not None:
            limit = obstacles.speed_limit(self.lattice_planner, local_path,
                                          avoid_objects, vehicle_state)
            self.avoid_speed_limit = limit
            if limit is not None:
                target_velocity = min(target_velocity, limit)
        self.target_velocity = target_velocity

        acc_cmd = self.pid.get_output(target_velocity, vehicle_state.velocity)
        # 목표 속도가 0 이면 즉시 full brake. 원본의 `and velocity < 2` 게이트를 빼는
        # 이유는 그대로다 — P 항만으로는 속도가 줄수록 브레이크가 오히려 약해져
        # 정지 차량 앞에서 서지 못한다.
        if round(target_velocity) == 0:
            acc_cmd = -1.

        self.pure_pursuit.path = driving_path
        self.pure_pursuit.vehicle_state = vehicle_state
        steering_angle = self.pure_pursuit.calculate_steering_angle()

        return ControlInput(acc_cmd, steering_angle), driving_path

    def _current_lane(self):
        """지금 구간의 차선 정보. 차선 정보가 없으면 None.

        국소 경로 전체(기본 100점 = 50 m)에 걸쳐 AND 를 낸다. 회피 램프가 그 구간에
        걸쳐 있으므로 도중에 한 링크라도 차선 변경이 금지면 시작하지 말아야 한다.

        **창을 램프 길이(40 m)와 따로 두지 않았다.** KIAPI 에서 재 보니 25 m -> 70 m
        로 늘려도 허용 구간이 좌 100% 유지 · 우 96.9 -> 95.7% 로 거의 같고, 양쪽이
        모두 막히는 구간은 0% 다. 손잡이를 하나 더 만들 값어치가 없다. 차선 변경
        금지 링크가 많은 맵에서 회피가 이유 없이 꺼지는 것이 실측되면 그때 뗀다.
        """
        if self.lane_map is None or self.path_manager.current_waypoint is None:
            return None
        return self.lane_map.window(self.path_manager.current_waypoint,
                                    self.cfg['local_path_size'])

    # ── 상태 ────────────────────────────────────────────────
    def snapshot(self):
        """기록·표시용 현재 상태."""
        return {
            'waypoint': (self.path_manager.current_waypoint
                         if self.path_manager else None),
            'path_points': len(self.path),
            'target_velocity': self.target_velocity,
        }
