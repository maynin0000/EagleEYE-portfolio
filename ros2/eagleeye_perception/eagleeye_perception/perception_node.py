"""인지 노드 — 센서에서 자차 pose 와 주변 물체를 만든다.

    /eagleeye/gps    ─┐
    /eagleeye/imu    ─┼─▶ [이 노드] ─▶ /perception/pose    nav_msgs/Odometry
    /eagleeye/lidar  ─┤                /perception/tracks  eagleeye_msgs/TrackedObjectArray
    /eagleeye/radar  ─┘

시뮬레이터 참값을 쓰지 않는다. `/ego_vehicle_status` 를 구독하지 않고, MORAI
제어 메시지도 만들지 않는다. **제어 노드와의 접점은 위 두 토픽뿐이다.**

**왜 주행에서 떼어냈나.** 전에는 제어 노드가 측위·클러스터링·추적을 직접 했다.
그러면 제어 로직을 건드릴 때마다 인지가 같이 재시작되고, 인지 값이 이상할 때
제어 탓인지 인지 탓인지 가릴 수 없다. 지금은 이 노드만 띄워서 값을 볼 수 있다.

    ros2 run eagleeye_perception perception_node
    ros2 topic echo /perception/pose

**LiDAR·레이더는 자차 pose 가 있어야 한다.** 센서 좌표를 맵 좌표로 바꾸려면
자차 위치·방향이 필요하다. 같은 노드 안이라 측위 결과를 바로 쓴다 — 이것이
측위를 인지 노드에 둔 이유다. 제어 노드로 보냈다가 되받아오면 한 바퀴 지연이
붙고, 그 지연만큼 물체 위치가 틀어진다.

pose 가 아직 없으면 LiDAR·레이더 결과를 내지 않는다. 원점 기준으로 변환한
좌표를 내보내면 주행 쪽에서는 그럴듯한 거짓 장애물로 보인다.

**상태 줄은 센서 처리 · 발행과 다른 스레드에서 찍는다.** 리포가 /mnt/c(WSL 9P)에 있으면
rclpy 로그 한 줄이 호출 위치를 찾느라 파일을 조회해 92 ms 걸린다(/tmp 에서는 0.28 ms ·
2026-09-14 실측). 한 스레드에서 돌리면 1 초 상태 줄마다 20 Hz 발행이 밀려
/perception/pose 간격이 1.00 s 마다 최대 123 ms 로 벌어졌다. 조회 동안 GIL 이 풀리므로
콜백 그룹을 나눠 두 스레드로 돌린다 — control_node 와 같은 방식(S15P21A205-91).
상태 줄에는 콜백별 처리 시간과 노드 안에서 잰 pose 발행 간격 최대를 싣는다 — 발행 타이머와
같은 그룹에서 도는 콜백이 길면 그만큼 pose 간격이 벌어지므로, 간격이 벌어질 때 어느 콜백
탓인지, 노드 밖(DDS · 받는 쪽) 탓인지 가른다.
"""

import functools
import math
import threading
import time

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Quaternion, Vector3
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2

from eagleeye_common import dds_env
from eagleeye_msgs.msg import TrackedObject, TrackedObjectArray

from . import morai_sensors
from .morai_topics import BRIDGE_TOPICS
from .perception.lidar_cluster import LidarClusterer, pointcloud2_to_xyz
from .perception.localization import Localization
from .perception.point_tracker import IdAllocator
from .perception.radar_tracker import RadarTracker, fuse
from .perception.track import quality_flags

# 인지 결과를 내보내는 토픽. 토픽 ICD(docs/spec/06) §(3) 의 이름을 따른다.
# pose 는 ICD 표에 자리가 없어 새로 둔다 — 측위 결과를 나를 토픽이 정의된 적이
# 없는데, 노드를 쪼개면 반드시 필요하다.
TOPIC_POSE = '/perception/pose'
TOPIC_TRACKS = '/perception/tracks'
# AI 판별용 — 같은 내용을 **센서 프레임마다 한 번**만 낸다(tracks.ai_topic 주석 참고).
TOPIC_TRACKS_AI = '/perception/tracks_ai'

# 이 시간 넘게 소식이 없으면 끊긴 것으로 본다.
SENSOR_STALE_SEC = 2.0

# 인지 결과의 수명. 이보다 오래된 물체 목록은 내보내지 않는다.
#
# 센서가 끊겼는데도 마지막 목록을 계속 재발행하면 이미 없는 차가 영원히 보이고, 받는 쪽은 그게
# 방금 본 것인지 10분 전 것인지 알 방법이 없다. 빈 목록을 내보내는 편이 낫다 —
# "아무것도 못 봤다" 는 참이고, 유령 물체는 거짓이다.
#
# **LiDAR 는 10 Hz 가 아니라 5 Hz 다**(MORAI sensorPeriod 0.2 · 실측 4.5~4.7 Hz). 0.5 s 는 두 프레임 반이라
# 한 프레임만 늦거나 버려져도(주행 중 run 당 30~74 프레임) 목록이 통째로 비었다 — 2026-09-23 실측에서
# **프레임의 44 %가 빈 목록**이었고, 그때마다 트랙 번호가 끊겨 판단이 대상을 잃었다(SAFE-05 반복).
# 1.2 s 는 5 Hz 로 여섯 프레임이라 버림 한두 번을 넘긴다. 진짜로 센서가 끊기면 SENSOR_STALE_SEC(2.0)이
# 따로 잡는다.
TRACK_MAX_AGE_SEC = 1.2

# LiDAR · 레이더 프레임이 가장 최근 IMU 자세보다 이만큼 넘게 늦으면 버린다(기본값, 파라미터
# lidar.max_lag_sec). 헤더 시각의 pose 로 옮기므로 늦은 프레임도 정지 물체는 제자리에 놓이지만,
# 늦을수록 움직이는 물체는 옛 자리에 놓인다. 자세 기록 창은 이 값 + 0.5 s 로 따라간다.
# 실측(2026-09-13) — 브리지만 돌 때 LiDAR 는 IMU 보다 0.14 s 늦고, 판단 · 제어 · 기록기까지
# 띄운 주행에서는 브리지 CPU 113% · LiDAR 4.5 Hz · 중앙 0.77 s · 95% 2.15 s 늦었다.
SENSOR_MAX_LAG_SEC = 1.9

# 상태 줄에 처리 시간을 찍는 콜백과 그 순서.
COST_KEYS = ('gps', 'imu', 'lidar', 'radar', '발행')


def header_sec(msg, fallback):
    """ROS 2 메시지 헤더의 시각(초). 0 이면 fallback.

    위치 미분으로 속도를 낼 때 수신 시각을 쓰면 안 된다. 밀린 프레임을 몰아
    처리하는 순간 콜백 간격이 1 ms 까지 좁아져 속도가 10 배로 튄다.
    """
    st = msg.header.stamp
    t = st.sec + st.nanosec * 1e-9
    return t if t else fallback


def yaw_to_quaternion(yaw):
    """yaw(rad) → 쿼터니언. roll·pitch 는 0 으로 둔다 — 평면 주행이다."""
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _timed(key):
    """콜백 처리 시간을 key 로 모은다. 상태 줄이 1 초 창의 평균 · 최대를 찍고 비운다."""
    def wrap(callback):
        @functools.wraps(callback)
        def timed(self, *args):
            started = time.perf_counter()
            try:
                return callback(self, *args)
            finally:
                self._add_cost(key, (time.perf_counter() - started) * 1000.0)
        return timed
    return wrap


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node')

        self.declare_parameter('publish.rate_hz', 20.0)
        # LiDAR 점 샘플링 간격. 크게 하면 가벼워지는 대신 **먼 물체를 놓친다.**
        # VLP-16 은 수직 2° 라 40 m 에서 링 간격이 1.4 m 다 — 승용차에 한두 링만 걸리고, 링당 점이
        # 13 개쯤이라 stride 2 면 6~13 점이 된다. min_points 8 을 오르내려 앞차가 프레임마다 깜빡였다
        # (2026-09-22 KIAPI 실측 — 35~50 m 에서 lidar 0/1 이 번갈아 나왔다). LiDAR 처리는 4.2 ms /
        # 50 ms 예산이라 1 로 두어도 넉넉하다.
        self.declare_parameter('lidar.stride', 1)
        # 이보다 늦게 온 LiDAR · 레이더 프레임은 버린다(초) — SENSOR_MAX_LAG_SEC 주석.
        self.declare_parameter('lidar.max_lag_sec', SENSOR_MAX_LAG_SEC)
        self.declare_parameter('use_lidar', True)
        self.declare_parameter('use_radar', True)
        # LiDAR 관심영역 뒤 · 앞 끝(m, 센서 기준)과 프레임 간 추적(S15P21A205-132). 뒤쪽은 차선 변경 전 옆 · 뒤 차로를 본다.
        self.declare_parameter('lidar.x_min', -40.0)
        # 앞 끝은 판단의 추종 범위(대상 앞 0~80 m)를 여유 있게 덮어야 한다. 60 m 면 앞차가 55~60 m 에서
        # 창을 드나들며 번호가 끊긴다 — 2026-09-22 KIAPI 실측: 앞차 번호 수명이 정지 때 50 s, 주행 때 4~6 s.
        # 85 m 로 늘리자 37 s 로 늘었지만 경계에서 깜빡여 SAFE-05 정지가 한 번 남았다 → 100 m.
        self.declare_parameter('lidar.x_max', 100.0)
        # 프레임 간 같은 군집으로 볼 거리(m). **군집 중심 흔들림보다 커야 한다** — 2026-09-23 실측에서
        # 25 m 앞 차의 중심이 프레임마다 ±2.5 m 움직여 2.5 로는 짝을 못 찾고 같은 차가 거의 매 프레임 새
        # 번호를 받았다(판단 로그 '번호 잇기 #538 → #539 → … → #545'). 옆 차로 중심(3.5 m)보다 크지만
        # 차로 판정은 lane_index 가 따로 하므로 여기서 섞여도 차로를 잘못 읽지 않는다.
        self.declare_parameter('lidar.track_match_m', 4.0)
        # 한 격자 묶음이 이보다 적으면 잡음으로 버린다. 내리면 먼 물체를 더 잡는 대신 길가 잡음도 는다.
        self.declare_parameter('lidar.min_points', 8)
        # 짝을 못 찾은 트랙을 이만큼 기억했다가 다시 나타나면 같은 번호를 준다. 번호가 끊기면
        # 판단 노드가 쫓던 대상을 잃는다 — 0.5 → 1.0 (S15P21A205-204) → 2.0 (2026-09-22: 40 km/h 앞차를
        # 30 m 뒤에서 따라가는데 번호가 1~4 s 마다 바뀌어 재연결 실패 → SAFE-05 정지가 되풀이됐다).
        self.declare_parameter('lidar.track_hold_sec', 2.0)
        # 레이더도 같은 이유로 연다. **기본값 0 일 때는 한 프레임만 놓쳐도 새 번호였다.**
        self.declare_parameter('radar.track_hold_sec', 0.3)
        # 맵 프레임 이름. RViz 와 TF 를 붙일 때 이 이름으로 맞춘다.
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('tracks.topic', TOPIC_TRACKS)
        # **AI 판별용 토픽 — 센서 프레임마다 한 번만 낸다.**
        #
        # 제어는 20 Hz 를 쓰지만, AI 계약(ai/configs/pipelines/active_model.yaml)은 5 Hz 다.
        # `eagleeye_ai.anomaly.streaming` 은 표본 간격이 200 ms 에서 80 ms 넘게 벗어나면
        # `MISSING_5HZ_SAMPLE` 로 창을 초기화한다. 우리 간격은 50 ms 라 |50−200| = 150 > 80 —
        # **표본마다 창이 초기화돼 추론이 한 번도 안 돌았다**(2026-09-24 실측: 차량 관측 308건 ·
        # 유효 피처 3 · 추론 0).
        #
        # LiDAR 는 실제로 5 Hz(sensorPeriod 0.2)이고 20 Hz 발행은 **마지막 측정을 다시 내는 것**
        # 이라, 센서 프레임마다 한 번 내면 정보 손실 없이 계약에 맞는다. 제어용 20 Hz 는 그대로다.
        self.declare_parameter('tracks.ai_topic', TOPIC_TRACKS_AI)

        self.lidar_stride = self.get_parameter('lidar.stride').value
        self.max_lag = float(self.get_parameter('lidar.max_lag_sec').value)
        self.use_lidar = self.get_parameter('use_lidar').value
        self.use_radar = self.get_parameter('use_radar').value
        self.frame_id = self.get_parameter('frame_id').value
        self.tracks_topic = str(self.get_parameter('tracks.topic').value)
        self.tracks_ai_topic = str(self.get_parameter('tracks.ai_topic').value).strip()
        self._ai_stamp = None               # AI 토픽에 마지막으로 실어 보낸 측정 시각

        # 자세 기록 창은 버림 한계보다 길어야 한다. 짧으면 한계 안쪽의 늦은 프레임이 기록 밖으로
        # 떨어져 가장 오래된 pose 에 묶이고, 도착 순간 pose 로 옮기던 때와 같은 틀어짐이 난다.
        self.localizer = Localization(history_sec=max(2.0, self.max_lag + 0.5))
        # 번호 발급기를 두 센서가 같이 쓴다 — 융합 목록에서 번호가 겹치면 받는 쪽이 두 물체를 하나로 본다.
        self.track_ids = IdAllocator()
        self.clusterer = LidarClusterer(
            x_range=(float(self.get_parameter('lidar.x_min').value),
                     float(self.get_parameter('lidar.x_max').value)),
            track_match_dist=float(self.get_parameter('lidar.track_match_m').value),
            track_hold_sec=float(self.get_parameter('lidar.track_hold_sec').value),
            min_points=int(self.get_parameter('lidar.min_points').value),
            ids=self.track_ids)
        self.radar = RadarTracker(
            ids=self.track_ids,
            track_hold_sec=float(self.get_parameter('radar.track_hold_sec').value))

        # 센서마다 따로 둔다. 주기가 달라(LiDAR 10 Hz · 레이더 15 Hz) 하나로
        # 묶으면 한쪽이 끊겨도 다른 쪽 시각에 가려져 늙은 줄 모른다.
        self.lidar_tracks = []
        self.radar_tracks = []
        self.lidar_stamp = 0.0
        self.lidar_header_sec = 0.0         # 마지막 LiDAR 프레임을 **센서가 찍은** 시각
        self.radar_stamp = 0.0
        self.sensor_seen = {}
        # 센서 프레임이 자세보다 몇 초 늦었는지(마지막 값) · 너무 늦어 버린 프레임 수. 상태 줄에 찍는다.
        self.lag = {'lidar': 0.0, 'radar': 0.0}
        self.dropped = {'lidar': 0, 'radar': 0}
        # 콜백별 처리 시간 [누적 ms, 최대 ms, 건수] · pose 발행 간격 최대(ms). 콜백 스레드가 쌓고
        # 상태 줄 스레드가 비우므로 잠근다.
        self.cost = {}
        self.pub_gap_max = 0.0
        self._last_pub = 0.0
        self._cost_lock = threading.Lock()

        # 콜백 그룹 — 센서 구독과 발행 타이머는 한 그룹이라 차례로 돌고, 상태 줄만 따로 돈다
        # (모듈 주석 끝 문단). 상태 줄은 값을 읽기만 한다.
        self._sensor_group = MutuallyExclusiveCallbackGroup()
        self._report_group = MutuallyExclusiveCallbackGroup()

        q = qos_profile_sensor_data
        g = self._sensor_group
        self.create_subscription(
            morai_sensors.GPSMessage, BRIDGE_TOPICS['gps'], self.on_gps, q, callback_group=g)
        self.create_subscription(
            Imu, BRIDGE_TOPICS['imu'], self.on_imu, q, callback_group=g)
        self.create_subscription(
            PointCloud2, BRIDGE_TOPICS['lidar'], self.on_lidar, q, callback_group=g)
        self.create_subscription(
            morai_sensors.RadarDetections, BRIDGE_TOPICS['radar'], self.on_radar, q,
            callback_group=g)

        self.pub_pose = self.create_publisher(Odometry, TOPIC_POSE, q)
        self.pub_tracks = self.create_publisher(TrackedObjectArray, self.tracks_topic, q)
        self.pub_tracks_ai = (self.create_publisher(TrackedObjectArray, self.tracks_ai_topic, q)
                              if self.tracks_ai_topic else None)
        self._fuse_pairs = {}               # 레이더 번호 → (LiDAR 번호, 마지막 짝 시각) — fuse() 가 번호를 잇는 기억

        rate = self.get_parameter('publish.rate_hz').value
        self.create_timer(1.0 / rate, self.on_publish_tick, callback_group=g)
        self.create_timer(1.0, self.on_report_tick, callback_group=self._report_group)

        self.get_logger().info(
            f'인지 노드 — {BRIDGE_TOPICS["gps"]} 외 3종 구독 → '
            f'{TOPIC_POSE} · {self.tracks_topic} ({rate:.0f} Hz)')

    # ── 시각 ────────────────────────────────────────────────
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _seen(self, key):
        self.sensor_seen[key] = self._now()

    def _add_cost(self, key, ms):
        with self._cost_lock:
            c = self.cost.setdefault(key, [0.0, 0.0, 0])
            c[0] += ms
            c[1] = max(c[1], ms)
            c[2] += 1

    # ── 센서 입력 ───────────────────────────────────────────
    @_timed('gps')
    def on_gps(self, msg):
        self._seen('gps')
        self.localizer.update_gps(
            *morai_sensors.gps_offsets(msg), header_sec(msg, self._now()))

    @_timed('imu')
    def on_imu(self, msg):
        self._seen('imu')
        q = msg.orientation
        self.localizer.update_imu(q.x, q.y, q.z, q.w, header_sec(msg, self._now()))

    def _frame_pose(self, key, msg):
        """센서 프레임을 맵으로 옮길 pose — **그 프레임 헤더 시각의 pose** 다. 너무 늦었으면 None.

        도착 순간의 최신 pose 를 쓰면 스캔 뒤 차가 돈 만큼 물체가 차 둘레로 돌아간다.
        교차로 우회전에서 경로 밖 기둥이 경로 안으로 옮겨져 ACC 가 섰다(pose_history.py).
        """
        stamp = header_sec(msg, 0.0)
        if not stamp:
            return self.localizer.x, self.localizer.y, self.localizer.yaw
        lag = self.localizer.lag(stamp)
        self.lag[key] = lag
        if lag > self.max_lag:
            self.dropped[key] += 1
            self.get_logger().warn(
                f'{key} 프레임이 IMU 자세보다 {lag:.2f} s 늦게 왔다 — 옮길 pose 가 없어 버린다. '
                'sensor_bridge 가 밀리는지(CPU) 볼 것', throttle_duration_sec=5.0)
            return None
        return self.localizer.pose_at(stamp)

    @_timed('lidar')
    def on_lidar(self, msg):
        self._seen('lidar')
        if not self.use_lidar or not self.localizer.ready:
            return
        pose = self._frame_pose('lidar', msg)
        if pose is None:
            return
        pts = pointcloud2_to_xyz(msg, stride=self.lidar_stride)
        # 속도 추정이 이 시각으로 나누므로 헤더 시각을 쓴다(on_radar 와 같은 이유).
        sensor_sec = header_sec(msg, self._now())
        self.lidar_tracks = self.clusterer.detect(pts, *pose, sensor_sec)
        self.lidar_stamp = self._now()
        # **센서가 찍은 시각**도 따로 들고 있는다 — AI 토픽의 표본 간격을 이걸로 잰다.
        # 도착 시각(lidar_stamp)은 rosbridge · WSL 지연이 섞여 99~351 ms 로 흔들리는데,
        # AI 계약은 200 ms ± 80 ms 를 벗어나면 창을 버린다(2026-09-24 실측 — 그래서 25개
        # 연속이 안 쌓였다). 시뮬레이터가 찍는 시각은 sensorPeriod 그대로라 일정하다.
        self.lidar_header_sec = sensor_sec

    @_timed('radar')
    def on_radar(self, msg):
        self._seen('radar')
        if not self.use_radar or not self.localizer.ready:
            return
        pose = self._frame_pose('radar', msg)
        if pose is None:
            return
        # 속도 추정이 이 시각으로 나누므로 헤더 시각을 쓴다. 수신 시각을 쓰면
        # 밀린 프레임을 몰아 처리할 때 dt 가 좁아져 속도가 튄다.
        self.radar_tracks = self.radar.detect(
            list(msg.detections), *pose, header_sec(msg, self._now()))
        self.radar_stamp = self._now()

    # ── 발행 ────────────────────────────────────────────────
    @_timed('발행')
    def on_publish_tick(self):
        if not self.localizer.ready:
            return
        # **GPS 가 끊기면 pose 를 내보내지 않는다.**
        #
        # Localization.has_gps 는 한 번 참이 되면 내려가지 않고, x·y·velocity 도
        # 마지막 값을 그대로 들고 있다. 그래서 이 게이트가 없으면 GPS 가 죽어도
        # 같은 좌표가 계속 나간다. 받는 쪽은 토픽이 계속 도착하니 살아 있다고
        # 믿고, 멈춘 좌표로 조향을 계산하면서 차는 실제로 달린다. 경로이탈
        # 판정도 같이 얼어붙어 안전장치가 통째로 마비된다.
        #
        # 발행을 멈추면 받는 쪽이 끊김을 바로 알아채고 물러설 수 있다.
        # 늙은 값을 내보내는 것보다 아무것도 안 내보내는 편이 안전하다.
        if self._now() - self.sensor_seen.get('gps', 0.0) > SENSOR_STALE_SEC:
            return
        self._publish_pose()
        self._publish_tracks()

    def _stamp(self, sec):
        """초 단위 시각을 헤더 stamp 로. builtin_interfaces/Time 은 정수 두 칸이다."""
        t = Time()
        t.sec = int(sec)
        t.nanosec = int(round((sec - int(sec)) * 1e9))
        return t

    def _publish_pose(self):
        m = Odometry()
        # **GPS 고정 시각**을 싣는다. 발행 시각이 아니다. GPS 는 10 Hz 인데
        # 발행은 그보다 잦아서, 같은 좌표가 매번 새 시각을 달고 나가면 받는
        # 쪽이 방금 측정한 값으로 오해한다. 제어가 얼마나 늙은 pose 를 쓰고
        # 있는지 알 수 있어야 한다.
        m.header.stamp = self._stamp(self.localizer.fix_stamp or self._now())
        m.header.frame_id = self.frame_id
        m.child_frame_id = 'base_link'
        m.pose.pose.position = Point(
            x=self.localizer.x, y=self.localizer.y, z=0.0)
        m.pose.pose.orientation = yaw_to_quaternion(self.localizer.yaw)
        # GPS 는 속력만 준다(위치 미분). 차량 좌표계 x 축이 진행 방향이므로
        # 종방향에 넣는다. 횡방향 속도는 추정하지 않으므로 0 으로 둔다.
        m.twist.twist.linear = Vector3(x=self.localizer.velocity, y=0.0, z=0.0)
        self.pub_pose.publish(m)
        # 발행 간격을 노드 안에서 잰다. 받는 쪽에서 잰 간격에는 DDS · 수신 프로세스 지연이 섞인다.
        now = time.perf_counter()
        with self._cost_lock:
            if self._last_pub:
                self.pub_gap_max = max(self.pub_gap_max, (now - self._last_pub) * 1000.0)
            self._last_pub = now

    def _live_tracks(self):
        """아직 살아 있는 인지 결과만. 늙은 것은 버린다.

        센서가 끊겨도 마지막 목록은 메모리에 남아 있다. 그대로 계속 내보내면
        이미 지나간 차가 영원히 앞에 서 있는 것으로 보인다. 빈 목록이 낫다.
        """
        now = self._now()
        radar = self.radar_tracks if now - self.radar_stamp <= TRACK_MAX_AGE_SEC else []
        lidar = self.lidar_tracks if now - self.lidar_stamp <= TRACK_MAX_AGE_SEC else []
        # 두 센서 중 더 최근 것이 이 목록의 나이를 대표한다. 둘 다 죽었으면
        # 목록이 비므로 시각은 의미가 없다.
        newest = max(
            self.radar_stamp if radar else 0.0,
            self.lidar_stamp if lidar else 0.0)
        return radar, lidar, (newest or now)

    def _publish_tracks(self):
        radar, lidar, stamp = self._live_tracks()
        now = self._now()

        m = TrackedObjectArray()
        # 발행 시각이 아니라 **인지한 시각**을 싣는다. 받는 쪽이 이 결과가
        # 얼마나 과거의 것인지 알아야 제어에 쓸지 판단할 수 있다.
        m.header.stamp = self._stamp(stamp)
        m.header.frame_id = self.frame_id
        m.published_at = self._stamp(now)
        m.latency_clock_valid = abs(now - stamp) <= 300.0
        m.end_to_end_latency_ms = float(max(0.0, (now - stamp) * 1000.0)) if m.latency_clock_valid else -1.0
        m.processing_latency_ms = -1.0
        m.camera_age_ms = -1.0
        m.lidar_age_ms = float(max(0.0, (now - self.lidar_stamp) * 1000.0)) if self.lidar_stamp else -1.0
        m.pose_age_ms = float(max(0.0, (now - (self.localizer.fix_stamp or now)) * 1000.0))
        m.dropped_camera_frames = 0
        m.dropped_lidar_frames = int(self.dropped['lidar'])

        for t in fuse(radar, lidar, pairs=self._fuse_pairs, now=self._now()):
            o = TrackedObject()
            # 인덱스를 번호로 쓰면 안 된다. 융합 목록의 순서는 매 프레임 바뀌어서
            # 같은 물체가 다른 번호를 받는다. 번호는 추적기가 부여한 것만 쓴다.
            o.id = t.id
            o.classification = t.classification
            o.position = Point(x=t.x, y=t.y, z=0.0)
            o.velocity = Vector3(x=t.vx, y=t.vy, z=0.0)
            o.heading = float(t.heading)
            o.source = t.source
            o.confidence = float(t.confidence)
            # 크기는 LiDAR 만 낸다. 레이더 트랙은 0 — 모른다는 뜻이다(S15P21A205-162).
            o.size = Vector3(x=t.size_long, y=t.size_short, z=t.size_height)
            o.measurement_stamp = self._stamp(stamp)
            o.position_valid = True
            # 속도 · 헤딩을 믿어도 되는지는 트랙이 안다 — track.quality_flags() 주석 참고.
            o.velocity_valid, o.heading_valid, quality_reason = quality_flags(t)
            o.measurement_accepted = True
            # 우리는 예측을 발행하지 않는다 — 센서가 준 마지막 측정을 그대로 낸다. 얼마나 지난
            # 측정인지는 measurement_stamp 에 실려 있고, 받는 쪽이 제 문턱으로 거른다
            # (AI 는 active_model.yaml 의 max_prediction_gap_seconds 0.3 s).
            o.tracking_status = 'MEASURED'
            o.measurement_age_ms = float(max(0.0, (now - stamp) * 1000.0))
            # 위치 불확실도는 아직 못 낸다 — 군집 중심 분산을 추적기가 들고 있지 않다.
            o.position_uncertainty_valid = False
            o.speed_uncertainty_valid = False
            o.quality_reason = quality_reason
            m.objects.append(o)

        self.pub_tracks.publish(m)
        # AI 토픽에는 **LiDAR 프레임이 바뀌었을 때만** 낸다.
        #
        # 키는 `stamp`(= max(radar, lidar))가 아니라 LiDAR 프레임 시각이다. 레이더가 LiDAR 보다
        # 빨라서 stamp 는 매 틱 바뀌고, 그것으로 거르면 20 Hz 가 그대로 나간다(2026-09-24 실측
        # — tracks_ai 간격이 50 ms 였다). 계약의 5 Hz 는 LiDAR · 융합 프레임 주기다.
        #
        # **시각은 센서가 찍은 것으로 갈아 끼운다.** 도착 시각으로 내면 간격이 99~351 ms 로
        # 흔들려 AI 가 25개를 못 쌓는다(같은 날 실측 — 유효 피처 77인데 추론 1). header 와
        # measurement_stamp 를 **같이** 바꿔야 한다 — 한쪽만 바꾸면 age 가 음수가 되어 통째로
        # 버려진다(stream_adapter 의 `0 <= age_ns`).
        #
        # LiDAR 가 끊기면 AI 로 아무것도 안 간다 — 새 측정이 없으니 맞다. 목록이 비어도 낸다:
        # 프레임이 왔다는 사실 자체가 정보이고, 걸러 내면 주기가 끊긴다.
        if self.pub_tracks_ai is not None and self.lidar_header_sec != self._ai_stamp:
            self._ai_stamp = self.lidar_header_sec
            # m 은 위에서 이미 발행했고 아래로 더 쓰지 않는다 — 여기서 고쳐 써도 안전하다.
            sensor_stamp = self._stamp(self.lidar_header_sec)
            m.header.stamp = sensor_stamp
            for o in m.objects:
                o.measurement_stamp = sensor_stamp
            self.pub_tracks_ai.publish(m)

    # ── 상태 ────────────────────────────────────────────────
    def _stale_sensors(self):
        now = self._now()
        return [k for k in ('gps', 'imu', 'lidar', 'radar')
                if now - self.sensor_seen.get(k, 0.0) > SENSOR_STALE_SEC]

    def _cost_text(self):
        """지난 상태 줄 이후 콜백별 처리 시간 평균/최대 · pose 발행 간격 최대(ms). 찍고 비운다."""
        with self._cost_lock:
            cost, self.cost = self.cost, {}
            gap, self.pub_gap_max = self.pub_gap_max, 0.0
        text = ' · '.join(f'{k} {cost[k][0] / cost[k][2]:.1f}/{cost[k][1]:.1f}'
                          for k in COST_KEYS if k in cost and cost[k][2])
        return (f'  처리 ms {text}' if text else '') + (f'  발행 간격 최대 {gap:.0f} ms' if gap else '')

    def on_report_tick(self):
        stale = self._stale_sensors()
        if stale:
            self.get_logger().warn(
                f"센서 미수신 {'·'.join(stale)} — sensor_bridge 가 떠 있는지, "
                'MORAI 센서의 Disconnect → Connect 를 눌렀는지 확인할 것',
                throttle_duration_sec=10.0)

        if not self.localizer.ready:
            # 어느 쪽이 없는지 밝힌다. "준비 안 됨" 만 찍으면 GPS 문제인지
            # IMU 문제인지 알 수 없어 한참 헤맨다.
            missing = []
            if not self.localizer.has_gps:
                missing.append('GPS')
            if not self.localizer.has_imu:
                missing.append('IMU')
            self.get_logger().warn(
                f"측위 준비 안 됨 — {'·'.join(missing) or '좌표 없음'}",
                throttle_duration_sec=5.0)
            return

        v = self.localizer.velocity
        dropped = ''.join(f' · {k} 버림 {n}' for k, n in self.dropped.items() if n)
        self.get_logger().info(
            f'pose ({self.localizer.x:9.2f}, {self.localizer.y:9.2f}) '
            f'yaw {math.degrees(self.localizer.yaw):7.2f}°  '
            f'{v * 3.6:5.1f} km/h ({v:4.2f} m/s)  '
            f'객체 radar {len(self.radar_tracks):2d} · lidar {len(self.lidar_tracks):2d}  '
            f"지연 lidar {self.lag['lidar']:.2f} · radar {self.lag['radar']:.2f} s{dropped}"
            f'{self._cost_text()}')


def main(args=None):
    # 브리지·주행과 겹치지 않는 ParticipantIndex. 겹치면 나중에 뜨는 쪽이
    # rmw_create_node 에서 죽는데, 메시지에 포트 충돌이라는 단서가 없다.
    dds_env.claim_participant_index(dds_env.INDEX_PERCEPTION)
    rclpy.init(args=args)
    # 스레드 둘 — 센서 · 발행 그룹 하나 · 상태 줄 하나(모듈 주석 끝 문단).
    executor = MultiThreadedExecutor(num_threads=2)
    node = PerceptionNode()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # Ctrl+C 에서 rclpy 는 컨텍스트부터 내린다. 그 사이 실행기가 대기 집합을 만들거나 타이머가
        # publish 하면 "context is not valid" 로 던진다(2026-09-13 · 09-14 실측). 종료 중이면
        # 삼키고, 아니면 진짜 오류이므로 올린다.
        if rclpy.ok():
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
