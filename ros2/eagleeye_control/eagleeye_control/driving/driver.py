"""주행 로직 조립 — 측위 결과와 객체 목록을 받아 제어 명령을 낸다.

MORAI AD 모듈(`perception` · `driving` · `control`)을 엮는다. 원본 ADModule 은
`Config` 싱글턴이 `config.json` 과 K-City 고정 `path.csv` 를 읽지만, 여기서는
경로를 인자로 받는다. 차가 서 있는 링크에서 만든 코스를 그대로 쓰기 위해서다
(`route.plan_route`). 고정 CSV 를 쓰면 차량 위치·방향이 경로와 어긋나
Pure Pursuit 조향이 처음부터 ±1 로 포화된다.
"""

import contextlib
import io
import math

from ..vendor.admodule.adaptive_cruise_control import AdaptiveCruiseControl
from ..vendor.admodule.control_input import ControlInput
from ..vendor.admodule.forward_object_detector import ForwardObjectDetector
from ..vendor.admodule.path_manager import PathManager
from ..vendor.admodule.point import Point
from .path_frame import PathFrame
from .pid import Pid
from .pure_pursuit import PurePursuit
from eagleeye_common.route import nearest_offset

# 기본값. MORAI AD 모듈 config.json 에서 가져오되 축거·최대조향각은 실측으로 덮는다.
DEFAULTS = {
    'hz': 30.0,
    'is_closed_path': True,
    'local_path_size': 50,
    'max_velocity': 40.0,      # km/h — 도로 제한속도를 따르지 않는다(2026-09-16 결정). 우리가 정한 상한이다
    # 곡선에서 쓰는 횡가속도 (m/s²). vendor 는 노면 마찰 mu 로 v = sqrt(r·g·mu) 를 내는데 그 g·mu 가 곧 횡가속도라,
    # 읽기 쉬운 쪽으로 바꿔 둔다(mu = lateral_accel / g). 예전 값 0.15 는 1.47 m/s² 로, 반경 100 m 커브가 43 km/h 에
    # 묶였다 — 순찰 평균 속도를 깎던 주 원인이다(S15P21A205-160).
    'lateral_accel': 1.47,     # m/s²
    # 추적(TRACKING) 프로파일 — 둘 다 0 보다 크면 같은 경로에 곡선 횡가속 · 상한만 넓힌 두 번째 프로파일을 만들어 두고
    # set_chasing(True) 동안 그것을 쓴다. 추적 중 목표 속도는 추종(follow.py)이 앞차 속도로 묶으므로, 여기서는 앞차가
    # 도는 곡선을 우리도 돌 수 있게 비켜 줄 뿐이다(2026-09-25 사용자 — "앞차만큼의 속도 내줄수 있어야지").
    'chase_max_velocity': 0.0,     # km/h
    'chase_lateral_accel': 0.0,    # m/s²
    # 추적 중 정속에 드는 스로틀 — 목표 속도(m/s) × 이 값을 PID 출력에 얹는다. 속도 PID 는 사실상 P 제어라(i_gain
    # 0.0001) 앞차 속도를 내려면 목표가 약 2 m/s 높아야 했고, 그만큼 추종 차간이 목표보다 4 m 넘게 벌어진 채 멈췄다
    # (2026-09-26 KIAPI 실측 — 목표 6 m 에 참값 10.9 m, 20 m/s 정속 스로틀 0.36~0.39). 0 이면 얹지 않는다.
    'chase_hold_throttle': 0.0,    # 1 / (m/s)
    'window_size': 25,
    'acc_velocity_gain': 0.5,
    'acc_distance_gain': 1.0,
    'acc_time_gap': 0.8,
    'p_gain': 0.075,
    'i_gain': 0.0001,
    'd_gain': 0.025,
    'lfd_gain': 0.65,
    # 앞보기 하한 (m). 2.0 이면 3 m/s 아래에서 횡오차 0.1 m 에 조향 8° 가 나 저속 추종 중 사행했다 — 제어 노드
    # steer.min_lookahead_m 으로 덮어쓴다(근거는 control.yaml 주석).
    'min_lfd': 4.0,
    'max_lfd': 30.0,
    # 이보다 느리면(m/s) 조향을 새로 내지 않고 직전 값을 든다. 선 채로는 조향해도 차가 돌지 않으니 오차가 줄지 않고,
    # 짧은 앞보기로 계속 감기기만 한다 — 2026-09-28 상암 v 0.08 m/s 에서 −21° 까지 감긴 채 출발해 옆으로 튀었다.
    # 0 이면 끈다.
    'steer_hold_speed': 0.5,
    'wheelbase': 2.845,        # 제어 노드 vehicle.wheelbase_m 으로 덮어쓴다
    'max_steering': 36.25,     # deg. 최대 조향각. 제어 노드 vehicle.max_steering_deg 로 덮어쓴다
    'vehicle_length': 4.667,
    # 센서 객체(LiDAR·레이더 클러스터)를 경로 위 장애물로 볼 경로 중심선 거리 (m).
    # 차체 반폭 1.08 m(GetActorState bounding_box) + 여유 0.5 m. execute 주석 참고.
    'sensor_corridor_m': 1.6,
    # 곡선 앞 감속도 한계 (m/s²). 목표 속도가 이보다 급하게 떨어지지 않게 뒤를 미리 낮춘다.
    'decel_limit': 2.0,
    # 목표 속도 미리보기 (s). 이 시간 동안 지날 구간의 최솟값을 목표로 쓴다.
    'speed_preview_sec': 1.0,
}

# 중력가속도. vendor set_velocity_profile 이 쓰는 값과 같아야 한다 —
# 곡률 제한 속도를 v = sqrt(r * g * mu) 로 내는 같은 식을 여기서도 쓴다.
GRAVITY = 9.8


class Driver:

    def __init__(self, path_points, cfg=None):
        c = dict(DEFAULTS)
        if cfg:
            c.update({k: v for k, v in cfg.items() if v is not None})
        self.cfg = c

        self.path = [Point(x, y) for x, y in path_points]
        # nearest_offset 용 (x, y) 와 점 간격. 미리보기 시간을 점 개수로 바꿀 때 쓴다.
        self.points = [(float(x), float(y)) for x, y in path_points]
        self.spacing = _mean_spacing(self.points)
        # 경로를 옆으로 민 점을 낼 때 쓴다(차선 변경 lateral_offset). 진행 방향은 여기서 한 번만 잰다.
        self.frame = PathFrame(self.points, c['is_closed_path'], self.spacing)
        self._hint = 0
        self.path_manager = PathManager(
            self.path, c['is_closed_path'], c['local_path_size'])
        # vendor 가 프로파일 전체를 print 한다. 웨이포인트가 수천 개라 기동할
        # 때마다 터미널이 통째로 밀린다. 값은 그대로 받고 출력만 삼킨다.
        # vendor 는 마찰로 받는다. 횡가속도 ÷ g 가 그 마찰이다(GRAVITY 주석).
        friction = max(0.01, float(c['lateral_accel'])) / GRAVITY
        with contextlib.redirect_stdout(io.StringIO()):
            self.path_manager.set_velocity_profile(
                max_velocity=c['max_velocity'],
                road_friction=friction,
                window_size=c['window_size'])
        self._check_profile_length(c['window_size'])
        self._fix_closed_loop_seam(
            c['window_size'], c['max_velocity'] / 3.6, friction)
        self._limit_deceleration(c['decel_limit'])
        self._profiles = {False: self.path_manager.velocity_profile}
        if float(c['chase_max_velocity']) > 0.0 and float(c['chase_lateral_accel']) > 0.0:
            chase_friction = float(c['chase_lateral_accel']) / GRAVITY
            with contextlib.redirect_stdout(io.StringIO()):
                self.path_manager.set_velocity_profile(
                    max_velocity=c['chase_max_velocity'],
                    road_friction=chase_friction,
                    window_size=c['window_size'])
            self._check_profile_length(c['window_size'])
            self._fix_closed_loop_seam(
                c['window_size'], c['chase_max_velocity'] / 3.6, chase_friction)
            self._limit_deceleration(c['decel_limit'])
            self._profiles[True] = self.path_manager.velocity_profile
            self.path_manager.velocity_profile = self._profiles[False]
        self.chasing = False
        self.chase_hold_throttle = float(c['chase_hold_throttle'])

        self.forward_object_detector = ForwardObjectDetector([])
        self.adaptive_cruise_control = AdaptiveCruiseControl(
            velocity_gain=c['acc_velocity_gain'],
            distance_gain=c['acc_distance_gain'],
            time_gap=c['acc_time_gap'],
            vehicle_length=c['vehicle_length'])
        # vendor Pid 가 아니라 driving/pid.py 를 쓴다. 클램프·anti-windup·미분킥 제거.
        self.pid = Pid(
            sampling_time=1.0 / c['hz'],
            p_gain=c['p_gain'], i_gain=c['i_gain'], d_gain=c['d_gain'])
        # vendor PurePursuit 가 아니라 driving/pure_pursuit.py 를 쓴다. 목표점을 경로점 사이에서 보간한다.
        self.pure_pursuit = PurePursuit(
            wheelbase=c['wheelbase'],
            lfd_gain=c['lfd_gain'], min_lfd=c['min_lfd'], max_lfd=c['max_lfd'])
        self.max_steering = math.radians(c['max_steering'])
        self.steer_hold_speed = float(c['steer_hold_speed'])
        self.steering = 0.0         # 직전 틱에 낸 조향각(rad). 정지 중에는 이것을 든다

        self.target_velocity = 0.0
        # 직전 틱의 ACC 전 목표 속도(곡률 · 제한속도 · speed_cap). 추월이 앞차 속도와 견준다 — ACC 가 앞차에 맞춰 낮춘
        # target_velocity 와 견주면 늘 같아져 느린 앞차를 알아볼 수 없다.
        self.planned_velocity = 0.0
        # 직전 틱에 ACC 가 잡은 객체 종류(None 이면 정속 주행). 노드 상태 줄이
        # 읽는다 — 갑자기 목표 속도가 떨어졌을 때 곡률 때문인지 앞차 때문인지
        # 구분할 수단이 이것뿐이다.
        self.acc_object_type = None
        # 직전 틱에 차체 폭 통로 안에 든 센서 객체 수. 상태 줄이 '객체 N' 옆에 찍는다.
        self.sensor_in_path = 0

    def set_chasing(self, on):
        """추적 중이면 추적 프로파일(곡선 · 상한을 넓힌 것)로, 아니면 순찰 프로파일로 바꿔 끼운다. 없으면 그대로."""
        on = bool(on) and True in self._profiles
        if on != self.chasing:
            self.chasing = on
            self.path_manager.velocity_profile = self._profiles[on]

    def _check_profile_length(self, window_size):
        """속도 프로파일 길이가 경로 길이와 정확히 같은지 확인한다.

        `get_local_path` 는 `velocity_profile[current_waypoint]` 로 목표속도를
        꺼낸다. 두 길이가 어긋나면 **엉뚱한 지점의 속도**를 쓰거나 경로 끝에서
        IndexError 로 떨어지는데, 둘 다 조용히 일어나서 "왜 여기서 감속하지"
        로만 보인다.

        vendor 의 네 구간 합은 `window_size >= 10` 이고 `len(path) > 2*window_size`
        일 때만 len(path) 와 같다(실측: 10529점·window 25 → 10529, window 9 →
        10530, len(path) 40 → 50). 지금 튜닝값은 25 · 수천 점이라 맞지만,
        어긋나면 달리기 전에 멈추는 편이 낫다.
        """
        n_prof = len(self.path_manager.velocity_profile)
        if n_prof == len(self.path):
            return
        raise RuntimeError(
            f'속도 프로파일 길이가 경로와 다르다 ({n_prof} != {len(self.path)}). '
            f'웨이포인트 {len(self.path)}개 · window_size {window_size} — '
            '경로가 너무 짧다(웨이포인트가 window_size 의 두 배를 넘어야 한다)')

    def _curve_velocity(self, i, window_size, max_velocity, road_friction):
        """i 번째 점의 곡률 제한 속도 (m/s). 인덱스를 순환으로 감는다.

        vendor set_velocity_profile 과 같은 식이다 — 앞뒤 window_size 점으로
        원을 맞춰 반경 r 을 내고 `v = sqrt(r * g * mu)` 로 제한한다. 다른 점은
        인덱스를 `% n` 으로 감는 것뿐이라, 감싸지 않는 구간에서는 vendor 와
        같은 값이 나온다(확인함).
        """
        n = len(self.path)
        a = self.path[(i - window_size) % n]
        m = self.path[i % n]
        b = self.path[(i + window_size - 1) % n]

        sx, sy = float(a.x) - float(m.x), float(a.y) - float(m.y)
        ex, ey = float(b.x) - float(m.x), float(b.y) - float(m.y)
        denom = 2.0 * (sx * ey - sy * ex)
        if abs(denom) < 1e-12:
            return max_velocity         # 세 점이 일직선 — 반경 무한대
        s2 = sx * sx + sy * sy
        e2 = ex * ex + ey * ey
        u1 = (ey * s2 - sy * e2) / denom
        u2 = (sx * e2 - ex * s2) / denom
        r = math.hypot(u1, u2)
        if not math.isfinite(r):
            return max_velocity
        return min(math.sqrt(r * GRAVITY * road_friction), max_velocity)

    def _fix_closed_loop_seam(self, window_size, max_velocity, road_friction):
        """순환 코스의 이음매 구간 목표 속도를 곡률로 다시 낸다.

        vendor 는 프로파일의 앞머리와 꼬리를 곡률과 무관하게 채운다.

            처음 window_size 점          → 제한속도 (곡률을 안 본다)
            마지막 window_size ~ 10 점   → 제한속도
            마지막 10 점                → **0.0**

        단방향 코스를 끝에서 세우려는 것이다. 순환 코스에서는 그 끝이 곧
        시작점이라 **매 바퀴 거기서 선다.**

        꼬리를 앞머리 값으로 복사하는 것만으로는 부족하다. 앞머리 자체가 곡률을
        안 본 제한속도라서, 시작점이 곡선 위에 있으면 이음매 25 m 를 제한속도로
        지나게 된다. 실측(KIAPI 순환, 시작 링크 A219AR140195): 26번째 점부터는
        7.57 m/s 인데 앞 25점·뒤 25점은 11.11 m/s 로 남는다 — 27 km/h 짜리
        곡선에 40 km/h 로 들어간다.

        그래서 양끝 window_size 점을 인덱스를 감아 다시 계산한다. 경로가
        이어져 있으므로 그 구간의 곡률은 실제로 정의된다. vendor 는 건드리지
        않는다.
        """
        if not self.cfg['is_closed_path']:
            return                      # 단방향이면 끝에서 서는 게 맞다
        prof = self.path_manager.velocity_profile
        n = len(prof)
        if n <= window_size * 2:
            return                      # 창보다 짧아 곡률을 낼 수 없다
        for i in list(range(window_size)) + list(range(n - window_size, n)):
            prof[i] = self._curve_velocity(
                i, window_size, max_velocity, road_friction)

    def _limit_deceleration(self, decel):
        """곡선 앞에서 감속도 decel 로 따라갈 수 있게 뒤쪽 목표 속도를 미리 낮춘다.

        vendor 프로파일은 점마다 곡률만 본다. 앞이 급곡선이면 목표가 몇 m 안에
        뚝 떨어진다 — K-City 861.6 → 872.7 m 에서 11.1 → 4.9 m/s, 감속도로 치면
        4.5 m/s² 다. 속도 제어가 못 따라가 곡선에 빠르게 들어갔다. 뒤에서 앞으로
        `v[i] <= sqrt(v[i+1]² + 2·decel·ds)` 를 채운다. 순환 코스는 이음매 너머까지
        번지도록 두 바퀴 돈다. 단방향 코스는 vendor 가 끝 10 점을 0 으로 두므로
        끝에서 서는 감속 구간이 저절로 생긴다.
        """
        prof = self.path_manager.velocity_profile
        n = len(prof)
        closed = self.cfg['is_closed_path']
        for _ in range(2 if closed else 1):
            for i in range(n - 1, -1, -1):
                j = i + 1
                if j == n:
                    if not closed:
                        continue
                    j = 0
                (x0, y0), (x1, y1) = self.points[i], self.points[j]
                ds = math.hypot(x1 - x0, y1 - y0)
                prof[i] = min(prof[i], math.sqrt(prof[j] ** 2 + 2.0 * decel * ds))

    def _local_path(self, vehicle_state, lateral_offset=None):
        """지역 경로와 목표 속도. vendor get_local_path 를 대신한다.

        vendor 는 **지금 선 점**의 목표 속도를 준다. 속도 제어가 따라오는 데 시간이
        걸려 곡선 입구에 늦게 선다 — K-City 880 m 곡선(반경 7.5 m)에 프로파일보다
        최대 1.5 m/s 빨리 들어가 횡오차 0.64 m 가 났다. 그래서 앞으로
        speed_preview_sec 동안 지날 구간의 최솟값을 목표로 쓴다.

        최근접 점도 vendor 는 매 틱 전 경로(수천 점)를 훑는다. 여기서는 직전 인덱스
        주변만 보는 nearest_offset 을 쓴다.

        lateral_offset(자차 앞 거리 m → 옆 거리 m, 왼쪽 +)을 주면 지역 경로 점을 그만큼 옆으로 민다 — 차선 변경
        (S15P21A205-129). 최근접 점 · 목표 속도는 순찰 경로 그대로 잰다.
        """
        pos = vehicle_state.position
        closed = self.cfg['is_closed_path']
        self._hint, _ = nearest_offset(
            self.points, float(pos.x), float(pos.y), self._hint, closed=closed)
        i, n = self._hint, len(self.path)
        size = self.cfg['local_path_size']
        idx = ([(i + k) % n for k in range(size)] if closed
               else list(range(i, min(i + size, n))))
        prof = self.path_manager.velocity_profile
        ahead = int(math.ceil(max(0.0, float(vehicle_state.velocity))
                              * self.cfg['speed_preview_sec'] / self.spacing))
        window = ([prof[(i + k) % n] for k in range(ahead + 1)] if closed
                  else prof[i:min(i + ahead + 1, n)])
        if lateral_offset is None:
            return [self.path[k] for k in idx], min(window)
        return ([Point(*self.frame.shifted(k, lateral_offset(j * self.spacing))) for j, k in enumerate(idx)],
                min(window))

    def execute(self, vehicle_state, objects, traffic_light=None, sensor_objects=(),
                speed_cap=None, min_lookahead=None, lateral_offset=None):
        """한 틱의 제어 명령. objects 는 참값 객체, sensor_objects 는 인지 객체다.

        둘은 '경로 위' 판정 기준이 다르다. vendor ACC 는 경로 중심선에서 차량
        2.5 m · 사람 4.35 m 안의 물체를 잡는데, 물체 **중심**을 주는 참값 기준이다.
        LiDAR 클러스터는 보인 표면 점들의 중심이라 같은 거리를 쓰면 길가 구조물이
        장애물이 된다 — 2026-09-13 K-City 838 m 지점에서 중심선 2.41 m 밖 물체 앞에
        목표 속도 0 으로 섰다(시뮬에 자차 말고 액터가 없었다). 그래서 센서 객체는
        차체 폭 통로(cfg sensor_corridor_m)로 먼저 거른 뒤 ACC 에 넘긴다.

        클러스터에는 크기가 없어 중심만 본다. 폭 넓은 물체가 통로에 걸쳐도 중심이
        밖이면 놓친다 — 인지가 크기를 내면 여기서 반폭을 빼 줄 것.

        speed_cap 은 목표 속도 상한(m/s), min_lookahead 는 Pure Pursuit 앞보기 거리 하한(m)이다 —
        경로 복귀(RETURN)가 쓴다. 도로 제한속도 · 곡선 감속과 겹치면 낮은 쪽을 쓴다.

        lateral_offset 은 차선 변경이 지역 경로를 옆 차로로 미는 함수다(_local_path) — 조향과 센서 객체 통로가
        모두 민 경로를 본다. 옆 차로 물체가 앞을 막으면 ACC 가 그 물체에 선다.
        """
        local_path, planned_velocity = self._local_path(vehicle_state, lateral_offset)
        if speed_cap is not None:
            planned_velocity = min(planned_velocity, max(0.0, float(speed_cap)))
        self.planned_velocity = planned_velocity

        corridor = self.cfg['sensor_corridor_m']
        in_path = [o for o in sensor_objects
                   if _distance_to_path(local_path, o.position) < corridor]
        self.sensor_in_path = len(in_path)
        self.forward_object_detector._dynamic_object_list = list(objects) + in_path
        object_info_dic_list = self.forward_object_detector.detect_object(vehicle_state)

        self.adaptive_cruise_control.check_object(
            local_path, object_info_dic_list, traffic_light)
        # vendor 가 ACC 가 걸릴 때마다 print 한다. 제어 주기마다 나오므로 노드가
        # 매초 찍는 상태 한 줄이 그 사이에 파묻힌다. 값은 그대로 받고 출력만
        # 삼키되, 무엇 때문에 감속했는지는 attribute 로 남겨 노드가 보여 준다.
        with contextlib.redirect_stdout(io.StringIO()):
            target = self.adaptive_cruise_control.get_target_velocity(
                vehicle_state.velocity, planned_velocity)
        self.acc_object_type = self.adaptive_cruise_control.object_type
        self.target_velocity = target

        acc_cmd = self.pid.get_output(target, vehicle_state.velocity)
        if self.chasing and self.chase_hold_throttle > 0.0:
            # 추적 중에는 정속 스로틀을 미리 얹는다(DEFAULTS chase_hold_throttle) — 목표 = 앞차 속도에서 P 항이 0 이어도
            # 속도가 유지되어 차간이 목표로 좁혀지고, 목표가 v 아래로 조금 내려갈 때마다 브레이크로 뒤집히던 것도 준다.
            acc_cmd = max(-1.0, min(1.0, acc_cmd + self.chase_hold_throttle * target))

        # 목표 속도가 0 이면 즉시 풀 브레이크.
        # 원본에는 `and vehicle_state.velocity < 2` 게이트가 있었는데, 2 m/s(7.2 km/h)
        # 보다 빠르면 비상 제동이 발동하지 않아 정지 차량을 들이받는다(실측 간격 0.04 m).
        # p_gain 0.075 로는 풀 브레이크에 13.3 m/s 오차가 필요해 속도가 줄수록
        # 브레이크가 오히려 약해지기 때문이다. 그래서 게이트를 뺀다.
        if round(target) == 0:
            acc_cmd = -1.0

        self.pure_pursuit.path = local_path
        self.pure_pursuit.vehicle_state = vehicle_state
        # **조향은 조향각 rad(좌측 +) 그대로 내보낸다.** ControlInput.front_steer 라는
        # 이름은 vendor 것이라 두지만 담는 값은 조향각이다. 시뮬레이터 규약은 전송
        # 경계에서 붙인다 — ROS 2 `front_steer` 는 -1~1 정규화에 부호 반대
        # (eagleeye_morai_io 의 convert.to_front_steer), gRPC `steer` 는 rad 좌측 +(SimBootstrap.drive).
        # 예전에는 여기서 ROS 2 규약으로 바꿔 두어, gRPC 로 부호가 뒤집힌 정규화값이
        # 나갔다(2026-09-13 발견).
        # 저속에서 lfd 가 하한에 걸려 최대조향각을 넘는 값이 나오므로 자른다.
        base_min_lfd = self.pure_pursuit.min_lfd
        if min_lookahead is not None:
            # 복귀(RETURN) — 경로 밖에서 붙으러 갈 때 앞보기가 짧으면(저속 하한 2 m) 가장 가까운 경로점을
            # 향해 최대 조향으로 꺾어 들어가 넘어선다. 이 틱만 하한을 올려 비스듬히 합류한다.
            self.pure_pursuit.min_lfd = max(base_min_lfd, float(min_lookahead))
        try:
            if abs(float(vehicle_state.velocity)) < self.steer_hold_speed:
                # 선 채로는 조향해도 오차가 줄지 않는다 — 감기지 않게 직전 값을 든다(DEFAULTS steer_hold_speed).
                steering = self.steering
            else:
                steering = max(-self.max_steering, min(self.max_steering,
                               self.pure_pursuit.calculate_steering_angle()))
        finally:
            self.pure_pursuit.min_lfd = base_min_lfd
        self.steering = steering

        return ControlInput(acc_cmd, steering), local_path


def _mean_spacing(points):
    """점 사이 평균 간격 (m). 점이 둘 미만이면 route.DEFAULT_SPACING 과 같은 0.5."""
    if len(points) < 2:
        return 0.5
    total = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
    return max(1e-3, total / (len(points) - 1))


def _distance_to_path(path, position):
    """경로 점 가운데 position 에 가장 가까운 거리 (m). 경로가 비면 무한대."""
    return min((p.distance(position) for p in path), default=float('inf'))
