"""시각별 자차 pose 기록 — 센서 프레임을 그 프레임이 찍힌 시각의 pose 로 맵에 옮기려고 둔다.

LiDAR 는 GPS · IMU 보다 늦게 도착한다. 도착한 순간의 최신 pose 로 점을 옮기면 스캔 뒤에
차가 돈 만큼 물체가 차 둘레로 돌아간다. K-City (108, 1184) 교차로 우회전(요레이트 약
38°/s)에서 경로 오른쪽 3.3 m 기둥이 1.4 m 로 옮겨져 제어 노드 ACC 가 섰다(S15P21A205-92).

  실측 (2026-09-13)   수신 시각 − 헤더 시각  GPS 0.075 · IMU 0.082 · LiDAR 0.224 s (부하 시 1.87 s)
  같은 프레임 대조     최신 pose 로 변환      기둥 위치 오차 최대 18.0 m · 경로 1.6 m 안 7건
                     헤더 시각 pose 로 변환  최대 4.95 m(옆 기둥) · 1.6 m 안 0건

시각은 전부 **센서 헤더 시각**(MORAI 시계)이다. 이 노드의 시계와 섞지 않는다 — 두 시계의
원점이 같다는 보장이 없고, 여기서 필요한 것은 센서끼리의 앞뒤뿐이다.
"""

import bisect
import math

# 마지막 표본 너머로 선형 연장하는 한도(초). LiDAR 헤더가 가장 최근 GPS 보다 새것일 때
# (GPS 가 LiDAR 보다 늦게 온 순간) 끝값에 묶으면 10 Hz 한 칸만큼 뒤처진다. 그 이상은
# 연장하지 않는다 — 멀리 내다볼수록 틀린다.
MAX_EXTRAPOLATE_SEC = 0.2


def wrap_angle(a):
    """각도를 (−π, π] 로."""
    return math.atan2(math.sin(a), math.cos(a))


class _Series:
    """시각이 늘어나는 값 목록. 가장 최근 표본에서 window_sec 보다 오래된 것은 버린다."""

    def __init__(self, window_sec):
        self.window = window_sec
        self.t = []
        self.v = []

    def add(self, stamp, value):
        if self.t and stamp <= self.t[-1]:
            # 같은 시각이면 새 값으로 바꾸고, 거꾸로 온 표본은 버린다. 브리지가 밀린
            # 프레임을 몰아 넘기면 순서가 뒤집힐 수 있다.
            if stamp == self.t[-1]:
                self.v[-1] = value
            return
        self.t.append(stamp)
        self.v.append(value)
        cut = bisect.bisect_left(self.t, stamp - self.window)
        if cut:
            del self.t[:cut]
            del self.v[:cut]

    @property
    def last(self):
        return self.v[-1] if self.v else None

    @property
    def newest(self):
        return self.t[-1] if self.t else None

    def at(self, stamp):
        """stamp 의 값. 사이면 선형 보간, 앞이면 가장 오래된 값, 뒤면 짧게 연장. 비었으면 None."""
        t, v = self.t, self.v
        if not t:
            return None
        if stamp <= t[0]:
            return v[0]
        if stamp >= t[-1]:
            if len(t) < 2:
                return v[-1]
            dt = min(stamp - t[-1], MAX_EXTRAPOLATE_SEC)
            rate = (v[-1] - v[-2]) / (t[-1] - t[-2])
            return v[-1] + rate * dt
        i = bisect.bisect_right(t, stamp)
        w = (stamp - t[i - 1]) / (t[i] - t[i - 1])
        return v[i - 1] + w * (v[i] - v[i - 1])


class PoseHistory:
    """GPS 위치 · IMU yaw 를 헤더 시각과 함께 담고, 임의 시각의 pose 를 보간해 준다."""

    def __init__(self, window_sec=2.0):
        self._x = _Series(window_sec)
        self._y = _Series(window_sec)
        # yaw 는 이어 붙인(unwrap) 값으로 담는다. ±π 경계에서 −3.1 → 3.1 을 그대로 보간하면
        # 가운데가 0 이 되어 차가 반 바퀴 돈 것이 된다.
        self._yaw = _Series(window_sec)

    def add_position(self, stamp, x, y):
        self._x.add(stamp, x)
        self._y.add(stamp, y)

    def add_yaw(self, stamp, yaw):
        last = self._yaw.last
        self._yaw.add(stamp, yaw if last is None else last + wrap_angle(yaw - last))

    def at(self, stamp):
        """stamp 시각의 (x, y, yaw). 위치나 자세 기록이 하나도 없으면 None."""
        x, y, yaw = self._x.at(stamp), self._y.at(stamp), self._yaw.at(stamp)
        if x is None or yaw is None:
            return None
        return x, y, wrap_angle(yaw)

    def lag(self, stamp):
        """stamp 가 가장 최근 자세 표본보다 몇 초 앞선 시각인지. 기록이 없으면 0."""
        newest = self._yaw.newest
        return 0.0 if newest is None else newest - stamp
