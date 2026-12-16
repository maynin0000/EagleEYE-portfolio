"""측위 — GPS + IMU 로 자차 pose 를 만든다. 참값(EgoVehicleStatus)을 쓰지 않는다.

  GPS(WGS84 위경도) ──▶ UTM 52N ──▶ 맵 원점 오프셋을 빼서 맵 좌표
  IMU(쿼터니언)     ──▶ yaw

MORAI 의 `GPSMessage` 는 위경도와 함께 맵 원점 오프셋을 준다. 이름이 경로마다
다르다 — rosbridge 는 `eastOffset`/`northOffset`, ROS 2 메시지는
`east_offset`/`north_offset` 이다. UTM
좌표에서 이 오프셋을 빼야 시뮬레이터 맵 좌표(m)가 된다. 26.R1.0 부터 가상 맵의
GPS 좌표계가 UTM 52(한국)로 통일되었다.

pyproj 를 쓰지 않고 변환식을 직접 둔다. ROS 패키지에 런타임 의존성을 하나 더
들이지 않기 위해서이고, 식이 짧아 이득이 없기 때문이다.

**음영 구간 주의** — 시뮬레이터는 GPS 음영에서 위경도를 0.0 으로 내보낸다.
그대로 변환하면 좌표가 적도 근처로 튄다. 0 이면 직전 값을 유지한다.
"""

import math

from .pose_history import PoseHistory

# WGS84 타원체
_A = 6378137.0                  # 장반경 (m)
_F = 1.0 / 298.257223563        # 편평률
_E2 = _F * (2 - _F)             # 제1이심률 제곱
_K0 = 0.9996                    # UTM 축척계수
_FALSE_EASTING = 500000.0
_FALSE_NORTHING = 0.0           # 북반구


# GPS 는 10 Hz(0.1 s)로 온다. 이 범위를 벗어난 간격으로 위치를 미분하면
# 속도가 통째로 거짓말이 된다.
#
# 아래쪽(0.03 s)이 실제로 물린다. 수신 측이 잠깐 밀리면 소켓에 쌓인 프레임을
# 몰아서 처리하는데, 그때 콜백 두 개가 1 ms 간격으로 불린다. 사이 이동거리는
# 0.1 초치(0.2 m)라서 0.2 m / 0.001 s = 200 m/s 가 나온다. 실측에서 실제
# 2.15 m/s 일 때 25.98 m/s 로 보고된 것이 이것이었다.
#
# 위쪽(1.0 s)은 반대다. 한동안 끊겼다 돌아오면 그사이 이동거리를 한 번에
# 나눠 버린다. 둘 다 위치는 멀쩡하므로 속도만 건너뛴다.
MIN_GPS_DT = 0.03
MAX_GPS_DT = 1.0


def utm_zone_center_lon(zone):
    return (zone - 1) * 6 - 180 + 3


def wgs84_to_utm(lat_deg, lon_deg, zone=52):
    """위경도 → UTM (easting, northing). 북반구 기준.

    표준 횡메르카토르 전개식. 오차는 mm 수준이라 주행 측위에 충분하다.
    """
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    lon0 = math.radians(utm_zone_center_lon(zone))

    ep2 = _E2 / (1 - _E2)

    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    tan_lat = math.tan(lat)

    nu = _A / math.sqrt(1 - _E2 * sin_lat * sin_lat)
    t = tan_lat * tan_lat
    c = ep2 * cos_lat * cos_lat
    a = cos_lat * (lon - lon0)

    # 자오선호장
    m = _A * ((1 - _E2 / 4 - 3 * _E2**2 / 64 - 5 * _E2**3 / 256) * lat
              - (3 * _E2 / 8 + 3 * _E2**2 / 32 + 45 * _E2**3 / 1024) * math.sin(2 * lat)
              + (15 * _E2**2 / 256 + 45 * _E2**3 / 1024) * math.sin(4 * lat)
              - (35 * _E2**3 / 3072) * math.sin(6 * lat))

    easting = _FALSE_EASTING + _K0 * nu * (
        a + (1 - t + c) * a**3 / 6
        + (5 - 18 * t + t * t + 72 * c - 58 * ep2) * a**5 / 120)

    northing = _FALSE_NORTHING + _K0 * (
        m + nu * tan_lat * (
            a * a / 2 + (5 - t + 9 * c + 4 * c * c) * a**4 / 24
            + (61 - 58 * t + t * t + 600 * c - 330 * ep2) * a**6 / 720))

    return easting, northing


def quaternion_to_yaw(x, y, z, w):
    """쿼터니언 → yaw (rad)."""
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


class Localization:
    """GPS + IMU 융합 측위.

    속도는 GPS 위치 미분으로 추정한다. IMU 가속도 적분은 드리프트가 커서
    쓰지 않는다. 갱신 주기가 GPS(10 Hz) 이므로 제어 주기보다 느리다.
    """

    def __init__(self, utm_zone=52, speed_alpha=0.3, antenna_xy=(1.368, 0.030),
                 history_sec=2.0):
        self.utm_zone = utm_zone
        # 헤더 시각별 위치 · yaw. LiDAR · 레이더를 그 프레임 시각의 pose 로 옮길 때 쓴다
        # (pose_history.py). 창은 부하 걸린 LiDAR 지연 실측 1.87 s 를 덮는다.
        self.history = PoseHistory(history_sec)
        self.speed_alpha = speed_alpha   # 속도 저역통과 계수
        # GPS 안테나는 차량 원점에서 앞으로 1.368 m 떨어져 있다(팀 통일 배치).
        # 빼지 않으면 그대로 위치 오차가 된다 — 실측 1.354 m 로 장착거리와 일치했다.
        self.antenna_xy = antenna_xy

        self.x = None
        self.y = None
        self.yaw = 0.0
        self.velocity = 0.0

        self._prev_x = None
        self._prev_y = None
        self._prev_t = None
        self.has_gps = False
        self.has_imu = False

    def update_gps(self, lat, lon, east_offset, north_offset, stamp_sec):
        """GPSMessage 반영. 음영 구간(0,0)이면 직전 값을 유지한다."""
        if lat == 0.0 and lon == 0.0:
            return False

        e, n = wgs84_to_utm(lat, lon, self.utm_zone)
        x = e - east_offset
        y = n - north_offset

        # 안테나 위치 → 차량 원점. IMU 가 아직 안 왔으면 yaw 0 으로 두고,
        # 다음 프레임부터 제대로 보정된다.
        ax, ay = self.antenna_xy
        if ax or ay:
            cos_y, sin_y = math.cos(self.yaw), math.sin(self.yaw)
            x -= ax * cos_y - ay * sin_y
            y -= ax * sin_y + ay * cos_y

        if self._prev_t is not None:
            dt = stamp_sec - self._prev_t
            if MIN_GPS_DT <= dt <= MAX_GPS_DT:
                v = math.hypot(x - self._prev_x, y - self._prev_y) / dt
                a = self.speed_alpha
                self.velocity = a * v + (1 - a) * self.velocity
            # 범위 밖이면 위치만 갱신하고 속도는 건드리지 않는다.
            # 이유는 MIN_GPS_DT · MAX_GPS_DT 주석에 있다.

        self.x, self.y = x, y
        self._prev_x, self._prev_y, self._prev_t = x, y, stamp_sec
        self.history.add_position(stamp_sec, x, y)
        self.has_gps = True
        return True

    def update_imu(self, qx, qy, qz, qw, stamp_sec=None):
        """IMU 자세 반영. 음영 구간에서는 w=0 으로 오므로 무시한다.

        stamp_sec 는 IMU 헤더 시각이다. 주면 자세 기록에 남아 pose_at 이 쓴다.
        """
        if qw == 0.0 and qx == 0.0 and qy == 0.0 and qz == 0.0:
            return False
        self.yaw = quaternion_to_yaw(qx, qy, qz, qw)
        if stamp_sec is not None:
            self.history.add_yaw(stamp_sec, self.yaw)
        self.has_imu = True
        return True

    def pose_at(self, stamp_sec):
        """센서 프레임 헤더 시각의 (x, y, yaw). 기록이 없으면 지금 pose.

        LiDAR · 레이더 점을 맵으로 옮길 때 지금 pose 가 아니라 이것을 쓴다. 이유는
        pose_history.py 머리 주석(교차로 기둥이 경로 안으로 옮겨진 실측)에 있다.
        """
        pose = self.history.at(stamp_sec)
        return pose if pose is not None else (self.x, self.y, self.yaw)

    def lag(self, stamp_sec):
        """그 시각이 가장 최근 IMU 자세보다 몇 초 앞서는지 — 센서 프레임이 얼마나 늦게 왔나."""
        return self.history.lag(stamp_sec)

    @property
    def fix_stamp(self):
        """마지막 GPS 고정의 시각(초). 아직 없으면 None.

        pose 를 발행할 때 이 값을 헤더에 싣는다. 발행 시각을 쓰면 안 된다 —
        GPS 는 10 Hz 인데 발행은 더 자주 하므로, 같은 좌표가 매번 새 시각을
        달고 나가 받는 쪽이 방금 측정한 값으로 오해한다.
        """
        return self._prev_t

    @property
    def ready(self):
        return self.has_gps and self.has_imu and self.x is not None
