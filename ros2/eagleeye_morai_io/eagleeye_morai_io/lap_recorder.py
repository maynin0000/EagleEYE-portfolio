# -*- coding: utf-8 -*-
"""주행 검증 기록기 — 구독만 하고 아무것도 발행하지 않는다.

완료 조건 2("경로 횡오차 <= 0.5 m, GT 대비, **구간 전체** 기록")를 실제로 재기
위한 도구다. control_node 는 상태 한 줄에 그 순간의 이탈량만 찍으므로 구간
전체의 분포(평균·최대·95%)를 남길 수 없고, 터미널 스크롤백은 근거로 붙일 수
없다.

재는 것 두 가지 —

  측위 오차     /perception/pose 와 참값의 거리. 참값은 /ego_vehicle_status 가
                살아 있으면 그것을, 끊겼으면 gRPC(GetActorState)로 직접 읽는다.
                인지가 얼마나 정확한지를 재는 유일한 수단이다.
  경로 횡오차   기준 위치와 주행 경로의 최단거리. 웨이포인트까지의 거리가 아니라
                **선분까지의 수직거리**로 잰다. 간격 1 m 경로에서 가장 가까운
                웨이포인트까지의 거리는 종방향 성분을 최대 0.5 m 섞어 넣는데,
                판정 기준이 0.5 m 라 그대로 쓰면 합격·불합격이 뒤집힌다.

경로를 어디서 얻는가 — control_node 는 global_path 를 발행하지 않는다. 같은 맵·
같은 시작 링크면 route.plan_route 가 같은 경로를 주므로 여기서 다시 만든다(제어·
판단 노드도 같은 함수를 쓴다). 따라서 **start_link 와 map_name 이 control_node 가
쓴 값과 같아야 한다.** 시작 링크는 control_node 가 경로를 만들 때 로그 한 줄에
찍는다("코스 순환 · 시작 링크 A219…(현재 위치) · 링크 46개 …"). 다른 링크를 주면
다른 경로와 대 보는 셈이라 숫자 전체가 무의미해진다.

**아무것도 발행하지 않는다.** 퍼블리셔를 만들지 않는다 — 측정 도구가 /ctrl_cmd
에 끼어들면 측정 대상을 바꾼다. (ROS 2 가 노드마다 여는 /rosout ·
/parameter_events 는 rclpy 몫이라 여기서 손댈 것이 없다.) 소켓도 열지 않는다 —
rosbridge 9090 은 sensor_bridge 몫이고 이 노드는 그쪽을 건드리지 않는다.

    ros2 run eagleeye_morai_io lap_recorder --ros-args -p start_link:=A219BS010380 -p map_name:=R_KR_PG_K-City

Ctrl+C 로 끝내면 요약표를 찍고 CSV 를 닫는다. CSV 는 기록하는 동안 계속 쓰므로
중간에 죽어도 직전까지는 남는다.

**eagleeye_morai_io 에 있는 이유** — 참값을 MORAI 에서 직접 읽는다(ROS 2
/ego_vehicle_status · gRPC GetActorState). MORAI 를 아는 패키지는 이것 하나다(명세 03
§2.4-(7)). 경로 · pose 변환은 제어 노드와 같은 코드(eagleeye_common)를 쓴다 — 기준선이
제어 노드가 따라간 선과 같아야 한다. eagleeye_control 은 import 하지 않는다.

**채점 식은 lap_metrics.py 에 있다** — 최근접 · 선분 횡오차 · 진행 · 완주 · 이동거리. ROS 없이 테스트한다.
이 파일은 ROS 배선 · 참값 출처 · CSV · 요약표만 맡는다.
"""

import csv
import math
import os
import time
import unicodedata
from datetime import datetime

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from eagleeye_common import dds_env
from eagleeye_common.odometry import PlanarPose, planar_pose
from eagleeye_common.route import (DEFAULT_SPACING, RouteError, describe_route, plan_route,
                                   seam_problem)

from . import convert
from .lap_metrics import CRITERION_CROSS_TRACK_M, Odometer, RouteTracker, Series

# 이 프로세스가 쓸 ParticipantIndex(메타 7428 · 데이터 7429) — 번호표는 dds_env 한 곳에 있다.
PARTICIPANT_INDEX = dds_env.INDEX_RECORDER

QOS = 10

# 토픽명은 노드 간 계약이다. perception_node · control_node 와 글자 그대로 같아야
# 한다. 패키지가 갈려 상수를 공유할 자리가 없어 세 곳에 적는다.
TOPIC_POSE = '/perception/pose'
TOPIC_EGO = '/ego_vehicle_status'

# 이 시간 넘게 소식이 없으면 끊긴 것으로 본다. control_node 의
# PERCEPTION_STALE_SEC 과 같은 값이다 — 같은 순간을 두 노드가 다르게 판단하면
# 기록과 주행 로그를 맞춰 볼 수 없다.
STALE_SEC = 2.0

# gRPC 참값을 다시 읽는 최소 간격. 표본(20 Hz)마다 부르지 않고 직전 값을 쓴다.
# MORAI gRPC 는 지속 부하에 약하다 — 제어 노드의 ControlVehicle 10 Hz 에 이
# 노드의 GetActorState 20 Hz 가 얹히자 5분쯤 뒤 지연이 붙기 시작해 제어 노드의
# 제어 호출이 타임아웃 났다(2026-09-13). 부하를 빼면 1~2 ms 로 바로 회복했다.
#
# 직전 값을 다시 쓰는 영향은 지표마다 다르다.
#   횡오차 · 진행 — 그 시각의 참 횡오차를 한 번 더 세는 것이라 치우치지 않는다.
#   측위 오차     — 인지 pose(지금)와 참값(최대 0.2 s 전)을 빼면 속도 × 나이만큼
#                   커진다. 8.9 m/s 에서 0.1 s 면 0.89 m 다. 그래서 나이가
#                   LOC_ERR_MAX_GT_AGE_SEC 이하인 참값하고만 뺀다.
GRPC_GT_PERIOD_SEC = 0.2
LOC_ERR_MAX_GT_AGE_SEC = 0.05

# 몇 표본마다 CSV 를 flush 할지. 20 Hz 기준 1 초치다.
FLUSH_EVERY = 20

CSV_HEADER = [
    't_sec', 'ros_sec', 'ref',
    'gt_x', 'gt_y', 'gt_yaw_deg', 'gt_v_mps',
    'pc_x', 'pc_y', 'pc_yaw_deg', 'pc_v_mps',
    'loc_err_m', 'cross_err_m',
    'path_idx', 'progress_laps', 'dist_m',
]

def display_width(text):
    """터미널에서 차지하는 칸 수. 한글은 두 칸이라 len() 으로 맞추면 표가 어긋난다."""
    return sum(2 if unicodedata.east_asian_width(ch) in 'WF' else 1 for ch in text)


def pad(text, width):
    return text + ' ' * max(0, width - display_width(text))


class LapRecorder(Node):

    def __init__(self):
        super().__init__('lap_recorder')

        # 경로는 control_node 가 쓴 것과 **같은 인자**로 만들어야 한다. map_name
        # 기본값은 control_node 의 것과 같게 둔다. 점 간격은 파라미터로 열지
        # 않는다 — route.DEFAULT_SPACING 을 양쪽이 그대로 쓰는 것이 두 경로가
        # 같음을 보장하는 방법이고, 여기서 다른 값을 고를 수 있게 하면 기준선이
        # 주행 경로와 어긋난 채 숫자만 그럴듯하게 나온다.
        self.declare_parameter('start_link', '')
        self.declare_parameter('map_name', 'R_KR_PG_K-City')
        self.declare_parameter('mgeo_dir', '')
        # 시뮬레이터가 다른 기계면 여기로 준다. 비우면 EAGLEEYE_MORAI_GRPC(sim_bootstrap).
        self.declare_parameter('grpc.endpoint', '')
        self.declare_parameter('sample_rate_hz', 20.0)
        self.declare_parameter('csv_path', '')
        # 완주 판정에 쓰는 시작점 반경. 경로 인덱스가 한 바퀴를 돌았어도 위치가
        # 시작점 근처가 아니면 완주로 세지 않는다.
        self.declare_parameter('lap.start_radius_m', 5.0)
        # 참값을 어디서 받을지. 'auto' 는 ROS 2 /ego_vehicle_status 가 살아 있으면
        # 그것을, 끊겼으면 gRPC 로 직접 읽는다. MORAI 를 gRPC 로 제어하는 동안에는
        # /ego_vehicle_status 발행자가 0 이라(2026-09-13 실측) ROS 만 보면 참값이
        # 한 건도 없고, 완료 조건 2 를 인지 pose 기준으로밖에 못 잰다.
        self.declare_parameter('gt_source', 'auto')     # 'auto' | 'ros' | 'grpc'
        self.declare_parameter('vehicle_id', 'Ego')

        self.map_name = self.get_parameter('map_name').value
        self.mgeo_dir = self.get_parameter('mgeo_dir').value or None
        self.gt_source = self.get_parameter('gt_source').value
        self.vehicle_id = self.get_parameter('vehicle_id').value
        # gRPC 연결은 처음 쓸 때 연다. prepare() 는 부르지 않는다 — 기어·제어
        # 모드를 바꿔 측정 대상을 건드린다. 읽기만 한다.
        self.boot = None
        self.gt_grpc_count = 0
        self.gt_grpc = None             # 직전 gRPC 참값
        self.gt_grpc_at = 0.0           # 그 값을 읽은 시각(monotonic)
        self.gt_age = None              # 이번 표본 참값의 나이(초) — 측위 오차 판정용
        self.lap_radius = float(self.get_parameter('lap.start_radius_m').value)
        rate = float(self.get_parameter('sample_rate_hz').value)

        # ── 수신 상태 ──
        self.gt = None                  # 참값 pose
        self.gt_at = 0.0                # 도착 시각(monotonic)
        self.perc = None                # 인지 pose
        self.perc_at = 0.0
        self.gt_count = 0
        self.perc_count = 0

        # ── 경로 · 채점 ──
        self.points = None
        self.closed = False
        self.route_info = None
        self.route_failed = False
        self.tracker = None             # 경로가 서면 RouteTracker — 최근접 · 횡오차 · 진행 · 완주
        self.odometer = Odometer()      # 이동거리는 경로가 없어도 잰다
        self.first_lap_sec = None

        # ── 누적 ──
        self.t0 = None
        self.elapsed = 0.0
        self.samples = 0
        self.ref_count = {'gt': 0, 'perc': 0}
        self.loc_err = Series()
        self.cross_err = Series()
        self.speed = Series()
        self.last_loc_err = None
        self.last_cross_err = None
        # 직전 표본이 무엇을 기준으로 잤는지. 상태 줄에 찍는다 — 참값 도착 시각만
        # 보면 gRPC 로 받은 참값을 못 알아보고 "인지" 로 찍는다.
        self.last_ref_src = None

        # start_link 를 받았으면 여기서 바로 만든다. 맵 파일이 없거나 링크가
        # 틀렸으면 기록을 시작하기 전에 알아야 한다.
        self.start_link = self.get_parameter('start_link').value
        if self.start_link:
            self._build_route()

        self.csv_path = self._csv_target()
        self.csv_file = None
        self.csv_writer = None
        self._open_csv()

        # 구독만 한다. 인지 pose 는 발행 쪽이 SensorData(BEST_EFFORT) 라 기본
        # QoS(RELIABLE)로 구독하면 매칭 자체가 되지 않고 증상은 "0건" 뿐이다.
        # 참값은 MORAI 가 Default(RELIABLE) 로 낸다.
        self.create_subscription(
            Odometry, TOPIC_POSE, self.on_pose, qos_profile_sensor_data)
        self.create_subscription(
            convert.EgoVehicleStatus, TOPIC_EGO, self.on_ego, QOS)

        self.create_timer(1.0 / rate, self.on_sample)
        self.create_timer(5.0, self.on_report)

        self.get_logger().info(
            f'기록 시작 — {rate:.0f} Hz 표본 · CSV {self.csv_path or "없음"}')

    # ── 경로 ────────────────────────────────────────────────
    def _build_route(self, pose=None):
        """control_node 가 쓴 것과 같은 경로를 만든다 — 같은 함수(route.plan_route).

        pose 는 start_link 를 안 받았을 때 시작 링크를 고를 위치다.
        """
        try:
            planned = plan_route(
                self.map_name, self.mgeo_dir, start_link=self.start_link,
                pose=None if pose is None else (pose.x, pose.y, math.degrees(pose.yaw)))
        except RouteError as exc:
            # 경로가 없어도 측위 오차는 계속 잰다.
            self.route_failed = True
            self.get_logger().error(
                f'경로 생성 실패: {exc} — 경로 횡오차는 기록하지 못한다')
            return
        if planned is None:
            self.route_failed = True
            where = '' if pose is None else f'({pose.x:.1f}, {pose.y:.1f}) '
            self.get_logger().error(
                f'{where}근처에 진행 방향이 맞는 링크가 없다 — start_link 파라미터로 직접 줄 것')
            return

        points, info = planned
        if info['link_source'] == 'pose':
            self.get_logger().warn(
                f"start_link 가 비어 있어 현재 위치에서 골랐다 — {info['start_link']}. "
                'control_node 가 고른 링크와 다르면 다른 경로와 대 보는 셈이라 '
                '횡오차가 통째로 틀어진다. 차가 출발하기 전에 띄웠을 때만 같다.')
        self.points = points
        self.closed = bool(info['closed'])
        self.route_info = info
        self.tracker = RouteTracker(points, self.closed, self.lap_radius)
        # 맵 이름을 같이 찍는다. 이 노드의 기본값(K-City)과 control.yaml 의 값
        # (KIAPI)이 다르므로, map_name 을 안 주고 띄우면 전혀 다른 맵의 경로와
        # 대 보게 된다. 증상은 "횡오차가 수백 m" 라 원인을 찾기는 쉽지만,
        # 한 줄로 확인할 수 있어야 한다.
        self.get_logger().info(
            f'경로 재구성 — 맵 {self.map_name} · {describe_route(points, info)} '
            f'(간격 {DEFAULT_SPACING} m)')
        # 완료조건 2(횡오차 0.5 m)는 그 이음매에서 반드시 깨지므로 기록 전에 알린다.
        problem = seam_problem(info)
        if problem:
            self.get_logger().warn(
                f'{problem} — 그 구간의 횡오차는 주행 성능이 아니라 경로 결함이다')
        if not self.closed:
            self.get_logger().warn(
                '순환 코스가 아니다 — 한 바퀴 완주는 판정하지 않는다')

    def _ensure_route(self, pose):
        """start_link 를 안 받았으면 지금 위치에서 고른다.

        control_node 와 같은 함수(plan_route)를 같은 인자로 부르므로, **차가
        움직이기 전에** 띄웠다면 같은 링크가 나온다. 이미 달리고 있으면 현재
        위치 기준으로 다른 링크를 골라 경로가 통째로 달라진다.
        """
        if self.points is not None or self.route_failed:
            return
        self._build_route(pose)

    # ── 수신 ────────────────────────────────────────────────
    def on_ego(self, msg):
        # 참값. 측위 오차의 기준이자 횡오차를 재는 기준 위치다.
        self.gt = PlanarPose(x=msg.position.x, y=msg.position.y,
                             yaw=convert.ego_heading_rad(msg),
                             v=convert.ego_speed(msg))
        self.gt_at = time.monotonic()
        self.gt_count += 1

    def on_pose(self, msg):
        self.perc = planar_pose(msg)
        self.perc_at = time.monotonic()
        self.perc_count += 1

    def _fresh(self, at):
        """도착 시각으로 잰다. /perception/pose 의 header.stamp 는 GPS 고정
        시각이라 이 노드의 시계와 원점이 같다는 보장이 없다."""
        return at > 0.0 and (time.monotonic() - at) <= STALE_SEC

    # ── 표본 ────────────────────────────────────────────────
    def _ground_truth(self):
        """이번 표본의 참값. ROS 2 가 살아 있으면 그것, 아니면 gRPC.

        값의 나이를 self.gt_age 에 남긴다 — 측위 오차는 같은 순간끼리만 뺀다.
        """
        if self.gt_source != 'grpc' and self._fresh(self.gt_at):
            self.gt_age = time.monotonic() - self.gt_at
            return self.gt
        if self.gt_source == 'ros':
            return None
        if self.boot is None:
            from .sim_bootstrap import SimBootstrap
            endpoint = self.get_parameter('grpc.endpoint').value
            self.boot = (SimBootstrap(vehicle_id=self.vehicle_id, endpoint=endpoint,
                                      logger=self.get_logger()) if endpoint
                         else SimBootstrap(vehicle_id=self.vehicle_id, logger=self.get_logger()))
            if not self.boot.connect():
                self.get_logger().warn('gRPC 연결 실패 — 참값은 ROS 2 로만 받는다')
        now = time.monotonic()
        if self.gt_grpc is not None and now - self.gt_grpc_at < GRPC_GT_PERIOD_SEC:
            self.gt_age = now - self.gt_grpc_at
            return self.gt_grpc
        s = self.boot.ground_truth() if self.boot.ok else None
        if s is None:
            return None
        if self.gt_grpc_count == 0:
            self.get_logger().info(
                '참값을 gRPC(GetActorState)로 받는다 — /ego_vehicle_status 미수신')
        self.gt_grpc_count += 1
        x, y, yaw, v = s
        self.gt_grpc = PlanarPose(x=x, y=y, yaw=yaw, v=v)
        self.gt_grpc_at = now
        self.gt_age = 0.0
        return self.gt_grpc

    def on_sample(self):
        now = time.monotonic()
        gt = self._ground_truth()
        perc = self.perc if self._fresh(self.perc_at) else None
        if gt is None and perc is None:
            return                      # 아직 아무것도 안 들어왔다

        # 기준 위치는 참값이 있으면 참값이다(완료 조건이 GT 대비를 요구한다).
        # 참값이 없어도 나머지는 재야 하므로 인지 pose 로 물러선다. 어느 쪽을
        # 썼는지는 표본마다 CSV 에 남긴다 — 나중에 섞어서 보면 안 된다.
        ref, ref_src = (gt, 'gt') if gt is not None else (perc, 'perc')
        self.ref_count[ref_src] += 1
        self.last_ref_src = ref_src

        if self.t0 is None:
            self.t0 = now
        self.elapsed = now - self.t0

        # 측위 오차는 같은 순간끼리만 뺀다 — GRPC_GT_PERIOD_SEC 주석. 주기 로그는
        # 마지막으로 잰 값을 계속 보여 준다.
        loc = None
        if (gt is not None and perc is not None and self.gt_age is not None
                and self.gt_age <= LOC_ERR_MAX_GT_AGE_SEC):
            loc = math.hypot(perc.x - gt.x, perc.y - gt.y)
            self.loc_err.add(loc)
            self.last_loc_err = loc

        self._ensure_route(ref)
        idx, cross = self._track(ref)
        if cross is not None:
            self.cross_err.add(cross)
        self.last_cross_err = cross

        self.odometer.advance(ref.x, ref.y)
        self.speed.add(ref.v)
        self.samples += 1
        self._write_row(ref_src, gt, perc, loc, cross, idx)

    def _track(self, ref):
        """기준 위치의 최근접 경로 인덱스와 횡오차. 진행·완주도 여기서 센다(lap_metrics.RouteTracker)."""
        if self.tracker is None:
            return None, None
        idx, cross, completed = self.tracker.track(ref.x, ref.y)
        if completed and self.first_lap_sec is None:
            self.first_lap_sec = self.elapsed
            self.get_logger().info(
                f'한 바퀴 완주 — {self.elapsed:.1f} s · {self.distance:.0f} m')
        return idx, cross

    @property
    def distance(self):
        return self.odometer.distance

    @property
    def progress(self):
        return self.tracker.progress if self.tracker is not None else 0.0

    @property
    def laps_done(self):
        return self.tracker.laps_done if self.tracker is not None else 0

    # ── CSV ─────────────────────────────────────────────────
    def _csv_target(self):
        path = self.get_parameter('csv_path').value
        if path:
            return path
        # 기본값은 /tmp 아래. 기동할 때마다 새 파일이라 앞선 기록을 덮지 않는다.
        return datetime.now().strftime('/tmp/eagleeye_lap_%Y%m%d_%H%M%S.csv')

    def _open_csv(self):
        try:
            folder = os.path.dirname(self.csv_path)
            if folder:
                os.makedirs(folder, exist_ok=True)
            self.csv_file = open(self.csv_path, 'w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(CSV_HEADER)
        except OSError as exc:
            # CSV 를 못 열어도 기록은 계속한다. 요약표는 메모리에서 나온다.
            self.csv_file = None
            self.csv_writer = None
            self.get_logger().error(f'CSV 열기 실패 ({self.csv_path}): {exc}')
            self.csv_path = ''

    def _write_row(self, ref_src, gt, perc, loc, cross, idx):
        if self.csv_writer is None:
            return
        n = len(self.points) if self.points else 0
        laps = self.progress / n if n else None
        ros_sec = self.get_clock().now().nanoseconds * 1e-9
        row = [
            f'{self.elapsed:.3f}', f'{ros_sec:.3f}', ref_src,
            _num(gt.x if gt is not None else None),
            _num(gt.y if gt is not None else None),
            _num(math.degrees(gt.yaw) if gt is not None else None),
            _num(gt.v if gt is not None else None),
            _num(perc.x if perc is not None else None),
            _num(perc.y if perc is not None else None),
            _num(math.degrees(perc.yaw) if perc is not None else None),
            _num(perc.v if perc is not None else None),
            _num(loc, 4), _num(cross, 4),
            '' if idx is None else str(idx),
            _num(laps, 4), f'{self.distance:.3f}',
        ]
        try:
            self.csv_writer.writerow(row)
            if self.samples % FLUSH_EVERY == 0:
                self.csv_file.flush()
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'CSV 기록 실패: {exc}')
            self.csv_writer = None

    def _close_csv(self):
        if self.csv_file is None:
            return
        try:
            self.csv_file.flush()
            self.csv_file.close()
        except OSError:
            pass
        self.csv_file = None
        self.csv_writer = None

    # ── 진행 보고 ───────────────────────────────────────────
    def on_report(self):
        if self.samples == 0:
            missing = []
            if not self._fresh(self.gt_at):
                missing.append(f'참값 {TOPIC_EGO}')
            if not self._fresh(self.perc_at):
                missing.append(f'인지 {TOPIC_POSE}')
            self.get_logger().warn(
                f"기록할 것이 없다 — {' · '.join(missing)} 미수신")
            return

        n = len(self.points) if self.points else 0
        loc = ('측위 미측정' if self.last_loc_err is None
               else f'측위 {self.last_loc_err:4.2f} m')
        cross = ('횡오차 미측정' if self.last_cross_err is None
                 else f'횡오차 {self.last_cross_err:4.2f} m')
        lap = f'{self.progress / n:+.2f} 바퀴' if n else '경로 없음'
        self.get_logger().info(
            f'[{self.samples:6d} 표본 · 기준 '
            f'{"참값" if self.last_ref_src == "gt" else "인지"}] '
            f'{loc} · {cross} · 진행 {lap} · {self.distance:7.1f} m · '
            f'{self.elapsed:6.1f} s')

    # ── 요약 ────────────────────────────────────────────────
    def finish(self):
        self._close_csv()
        for line in self._summary_lines():
            print(line)

    def _summary_lines(self):
        bar = '─' * 74
        out = ['', bar, ' 주행 기록 요약 — lap_recorder', bar]

        if self.samples == 0:
            out.append(_row('샘플', '0 건 — 아무것도 받지 못했다'))
            out.append(_row('받은 메시지',
                            f'참값 {self.gt_count} · 인지 {self.perc_count}'))
            out.append(bar)
            return out

        n = len(self.points) if self.points else 0
        info = self.route_info
        route = ('없음 — 경로를 만들지 못했다' if info is None else
                 f"{self.map_name} · {'순환' if info['closed'] else '단방향'} · "
                 f"웨이포인트 {n}개 · {info['meters']:.0f} m · "
                 f"간격 {DEFAULT_SPACING} m · 시작 링크 {info['start_link']}")
        out.append(_row('경로', route))
        out.append(_row('샘플',
                        f"{self.samples} 건 "
                        f"(기준 참값 {self.ref_count['gt']} · "
                        f"인지 {self.ref_count['perc']})"))
        out.append(_row('소요 시간', f'{self.elapsed:.1f} s'))
        out.append(_row('주행 거리', f'{self.distance:.1f} m'))
        out.append(_row('속도', _stat_line(self.speed, 'm/s', with_p95=False)))
        out.append(bar)

        if len(self.loc_err):
            out.append(_row('측위 오차',
                            _stat_line(self.loc_err, 'm') +
                            f'  (표본 {len(self.loc_err)})'))
        else:
            out.append(_row('측위 오차',
                            f'못 잼 — 참값({TOPIC_EGO})과 인지({TOPIC_POSE})가 '
                            '동시에 들어온 표본이 없다'))

        if len(self.cross_err):
            basis = ('참값' if self.ref_count['perc'] == 0 else
                     '참값+인지' if self.ref_count['gt'] else '인지')
            out.append(_row('경로 횡오차',
                            _stat_line(self.cross_err, 'm') + f'  (기준 {basis})'))
        else:
            out.append(_row('경로 횡오차', '못 잼 — 경로가 없다'))
        out.append(bar)
        out.append(_row('완주', self._lap_text(n)))
        out.append(_row('완료조건 2', self._criterion_text()))
        out.append(_row('CSV', self.csv_path or '남기지 못했다'))
        out.append(bar)
        return out

    def _lap_text(self, n):
        if not n:
            return '판정 불가 — 경로가 없다'
        if not self.closed:
            return '판정 불가 — 단방향 코스라 한 바퀴가 없다'
        laps = self.progress / n
        done = f'{self.laps_done} 바퀴' if self.laps_done else '미완주'
        first = ('' if self.first_lap_sec is None
                 else f' · 첫 완주 {self.first_lap_sec:.1f} s')
        back = ' · 진행이 음수다(경로를 거꾸로 탔다)' if laps < 0 else ''
        return f'{done} (진행 {laps:+.2f} 바퀴){first}{back}'

    def _criterion_text(self):
        if not len(self.cross_err):
            return ('판정 불가 — 경로 횡오차를 재지 못했다 '
                    f'(기준 {CRITERION_CROSS_TRACK_M:.2f} m)')
        worst = self.cross_err.max
        ok = worst <= CRITERION_CROSS_TRACK_M
        text = (f"{'만족' if ok else '미달'} — 최대 횡오차 {worst:.2f} m "
                f"{'<=' if ok else '>'} {CRITERION_CROSS_TRACK_M:.2f} m")
        if self.ref_count['gt'] == 0:
            text += ' (기준이 참값이 아니라 인지 pose 다 — 근거로 쓸 수 없다)'
        elif self.ref_count['perc']:
            text += (f" (표본 {self.ref_count['perc']} 건은 참값이 끊겨 "
                     '인지 pose 로 쟀다)')
        return text


def _num(value, digits=3):
    return '' if value is None else f'{float(value):.{digits}f}'


def _row(label, value):
    return f' {pad(label, 14)} {value}'


def _stat_line(series, unit, with_p95=True):
    if not len(series):
        return '표본 없음'
    text = f'평균 {series.mean:.2f} · 최대 {series.max:.2f}'
    if with_p95:
        text += f' · 95% {series.percentile(0.95):.2f}'
    return f'{text} {unit}'


def main(args=None):
    # 브리지 5 · 계기판 6 · 주행 7 · 인지 8 이 이미 쓴다. 겹치면 나중에 뜨는
    # 쪽이 "failed to create unicast sockets" 로 죽는다.
    dds_env.claim_participant_index(PARTICIPANT_INDEX)
    rclpy.init(args=args)
    node = LapRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # Ctrl+C 에서 rclpy 는 컨텍스트부터 내린다. 그 사이 실행기가 대기 집합을 만들거나 타이머가
        # publish 하면 "context is not valid" 로 던진다(2026-09-13 · 09-14 실측). 종료 중이면
        # 삼키고, 아니면 진짜 오류이므로 올린다.
        if rclpy.ok():
            raise
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
