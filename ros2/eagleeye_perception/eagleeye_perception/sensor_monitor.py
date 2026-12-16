"""센서 모니터 — 들어오는 센서값을 실시간으로 표로 보여준다.

주행은 사람이 직접 하고, 이 도구는 **센서가 제대로 오는지만** 본다.
파싱은 실제 주행에 쓰는 모듈(`localization` · `lidar_cluster` · `radar_tracker`)을
그대로 호출하므로, 여기서 값이 맞으면 제어 노드에서도 맞다.

    ros2 run eagleeye_perception sensor_monitor
    (ROS 는 필요 없다. python3 -m eagleeye_perception.sensor_monitor 로도 된다)

띄운 뒤 MORAI Sensor Settings 에서 센서를 Disconnect → Connect 한다.
MORAI 의 센서 브리지는 끊기면 스스로 재접속하지 않으므로 순서가 중요하다.
"""

import argparse
import math
import sys
import threading
import time

from .morai_topics import MORAI_TOPICS as DEFAULT_TOPICS
from .perception.lidar_cluster import LidarClusterer, pointcloud2_json_to_xyz
from .perception.localization import Localization
from .perception.radar_tracker import RadarTracker
from .rosbridge_server import RosbridgeServer
from .sensor_json import gps_fields, imu_quat, stamp_sec


class EventLog:
    """서버가 뱉는 말을 붙잡아 둔다.

    모니터는 1초마다 화면을 통째로 지운다. 서버가 print 로 뱉는 경고는 그
    순간 같이 지워져서 화면에는 "대기 중" 만 남는다. 핸드셰이크가 실패해도
    이유를 볼 수 없었던 것이 이 때문이다. RosbridgeServer 가 기대하는
    logger 모양(info/warn)을 맞춰 두고, 최근 것만 표 아래에 같이 그린다.
    """

    def __init__(self, keep=6):
        self.keep = keep
        self.lines = []
        self.lock = threading.Lock()

    def _add(self, msg, mark):
        with self.lock:
            self.lines.append(f'{time.strftime("%H:%M:%S")} {mark} {msg}')
            del self.lines[:-self.keep]

    def info(self, msg, **_):
        self._add(msg, ' ')

    def warn(self, msg, **_):
        self._add(msg, '!')

    def recent(self):
        with self.lock:
            return list(self.lines)


class Rate:
    """최근 N 건의 도착 간격으로 Hz 를 낸다. 누적 평균은 끊김을 못 보여준다."""

    def __init__(self, window=30):
        self.window = window
        self.times = []
        self.total = 0
        self.last = None

    def tick(self):
        now = time.time()
        self.total += 1
        self.last = now
        self.times.append(now)
        if len(self.times) > self.window:
            self.times.pop(0)

    @property
    def hz(self):
        if len(self.times) < 2:
            return 0.0
        span = self.times[-1] - self.times[0]
        return (len(self.times) - 1) / span if span > 1e-6 else 0.0

    @property
    def stale(self):
        """1초 넘게 소식이 없으면 끊긴 것으로 본다."""
        return self.last is None or (time.time() - self.last) > 1.0


class Monitor:

    def __init__(self, port=9090, topics=None, lidar_stride=4):
        self.topics = dict(DEFAULT_TOPICS)
        if topics:
            self.topics.update(topics)
        self.lidar_stride = lidar_stride

        self.localizer = Localization()
        self.clusterer = LidarClusterer()
        self.radar = RadarTracker()

        self.rate = {k: Rate() for k in self.topics}
        self.detail = {k: '—' for k in self.topics}
        # 지연 = 지금 - 헤더 시각. "화면이 굼뜬 것" 과 "값이 과거 것" 을 가른다.
        # 이게 없으면 어디가 밀리는지 추측밖에 못 한다.
        self.lag = {k: None for k in self.topics}
        self.lock = threading.Lock()
        self.started = time.time()

        self.events = EventLog()
        self.bridge = RosbridgeServer(port=port, logger=self.events)
        for key, (topic, msg_type) in self.topics.items():
            self.bridge.subscribe(topic, msg_type, self._make(key))

    def _make(self, key):
        handler = getattr(self, f'_on_{key}')

        def cb(msg):
            t = stamp_sec(msg, 0.0)
            age = (time.time() - t) if t else None
            with self.lock:
                self.lag[key] = age
                self.rate[key].tick()
                try:
                    self.detail[key] = handler(msg)
                except Exception as exc:  # noqa: BLE001 — 모니터가 죽지 않게
                    self.detail[key] = f'파싱 오류: {type(exc).__name__}'
        return cb

    # ── 센서별 해석 ─────────────────────────────────────────
    def _on_gps(self, msg):
        # 수신 시각이 아니라 헤더 시각으로 미분한다. 수신이 몰리면 콜백 간격이
        # 1 ms 까지 좁아져서 속도가 10 배로 튄다.
        now = stamp_sec(msg, time.time())
        ok = self.localizer.update_gps(*gps_fields(msg), now)
        if not ok:
            return '음영 구간 (위경도 0)'
        # km/h 를 앞에 둔다. MORAI 계기판과 눈으로 바로 대볼 수 있어야 한다.
        # m/s 도 같이 남긴다 — 제어 코드가 쓰는 단위가 그쪽이라, 화면에서
        # km/h 만 보면 코드의 임계값(예: 목표 속도)과 비교가 안 된다.
        v = self.localizer.velocity
        return (f'맵좌표 ({self.localizer.x:9.2f}, {self.localizer.y:9.2f})  '
                f'속도 {v * 3.6:6.1f} km/h ({v:5.2f} m/s)')

    def _on_imu(self, msg):
        ok = self.localizer.update_imu(*imu_quat(msg))
        if not ok:
            return '자세 없음 (쿼터니언 0)'
        return f'yaw {math.degrees(self.localizer.yaw):7.2f}°'

    def _on_lidar(self, msg):
        pts = pointcloud2_json_to_xyz(msg, stride=self.lidar_stride)
        if pts.shape[0] == 0:
            return f"{msg.get('width', 0)}점 · 디코딩 0"
        # `detect` 가 아니라 `cluster` 까지만 부른다. 맵 좌표로 옮기면 GPS 가
        # 잡히기 전에는 전부 원점 근처로 붙고, 자차를 잡았는지 노면을 잡았는지
        # 가르는 데 필요한 앞·옆 거리와 점 개수도 `Track` 에는 남지 않는다.
        kept = self.clusterer.filter_points(pts)
        clusters = self.clusterer.cluster(kept)
        # 최근접이 0 m 로 찍히는 일이 있다. 거리 0 이면 이미 충돌이므로 실제
        # 장애물일 리 없고, 자기 차체를 잡았는지 노면을 잡았는지 구분하려면
        # 거리만으로는 부족하다. 어느 방향인지 같이 본다.
        nearest = min(clusters, key=lambda c: math.hypot(c[0], c[1]), default=None)
        if nearest is None:
            near_txt = '  없음'
        else:
            near_txt = (f'{math.hypot(nearest[0], nearest[1]):5.1f} m '
                        f'(앞 {nearest[0]:5.1f}, 옆 {nearest[1]:5.1f}, {nearest[2]:4d}점)')
        return (f'{pts.shape[0]:6d}점(1/{self.lidar_stride}) → 관심 {kept.shape[0]:5d} · '
                f'클러스터 {len(clusters):2d} · 최근접 {near_txt}')

    def _on_radar(self, msg):
        dets = msg.get('detections') or []
        valid = [d for d in dets if (d.get('amplitude') or 0) > 0]
        if not valid:
            return f'유효 0 / {len(dets)}'
        # 측위 전에는 자차를 원점에 둔다. 그러면 맵 좌표가 아니라 차량 기준
        # 좌표가 나올 뿐이고, 거리·속도를 보는 데는 지장이 없다. pose 를
        # 기다리면 GPS 가 잡히기 전까지 레이더가 오는지조차 못 본다.
        ex = self.localizer.x if self.localizer.x is not None else 0.0
        ey = self.localizer.y if self.localizer.y is not None else 0.0
        # `merge` 가 아니라 `detect` 를 부른다. 속도는 프레임 간 추적에서만
        # 나오고, 그 추적 상태는 호출마다 이어지므로 한 프레임에 한 번만
        # 불러야 한다. 병합 그룹 하나당 Track 하나라 개수는 그대로 쓴다.
        # 시각도 헤더 것을 준다 — dt 로 나누는 자리라 수신 시각을 쓰면
        # 몰아 처리되는 순간 속도가 통째로 거짓이 된다(GPS 와 같은 이유).
        tracks = self.radar.detect(dets, ex, ey, self.localizer.yaw,
                                   stamp_sec(msg, time.time()))
        nearest = min(tracks, key=lambda t: math.hypot(t.x - ex, t.y - ey),
                      default=None)
        if nearest is None:
            near_txt = '없음 (관심영역 밖)'
        else:
            # confidence 0.9 는 직전 프레임과 매칭돼 속도가 채워진 것이다.
            # 갓 나타난 물체는 vx·vy 가 아직 0 이라, 그대로 적으면 서 있는
            # 차로 읽힌다. 없는 값과 0 km/h 는 화면에서 갈라 둔다.
            near_txt = f'{math.hypot(nearest.x - ex, nearest.y - ey):5.1f} m(차량 기준)'
            near_txt += (f' · {nearest.speed * 3.6:5.1f} km/h'
                         if nearest.confidence > 0.5 else ' · 속도 추정 중')
        return (f'유효 {len(valid):3d} / {len(dets)} · 병합 {len(tracks):2d} · '
                f'최근접 {near_txt}')

    def _on_image(self, msg):
        raw = msg.get('data') or ''
        # base64 문자열 길이에서 원본 바이트를 어림한다
        size = int(len(raw) * 3 / 4) if isinstance(raw, str) else len(raw)
        return f"{msg.get('format', '?')} · {size / 1024:7.1f} KB"

    # ── 출력 ────────────────────────────────────────────────
    def render(self):
        el = time.time() - self.started
        conn = '연결됨' if self.bridge.connected else '대기 중'
        lines = [
            '',
            f'  EagleEye 센서 모니터   경과 {el:6.1f}s   rosbridge {conn}',
            '  ' + '─' * 96,
            f"  {'센서':<8}{'토픽':<26}{'수신':>7}{'Hz':>7}{'지연':>8}   최근값",
            '  ' + '─' * 96,
        ]
        with self.lock:
            for key in ('gps', 'imu', 'lidar', 'radar', 'image'):
                if key not in self.topics:
                    continue
                topic = self.topics[key][0]
                r = self.rate[key]
                mark = ' ' if not r.stale else '!'
                lag = self.lag[key]
                lag_txt = f'{lag * 1000:6.0f}ms' if lag is not None else '     —'
                lines.append(
                    f'{mark} {key:<8}{topic:<26}{r.total:>7}{r.hz:>7.1f}{lag_txt:>8}'
                    f'   {self.detail[key]}')
        lines.append('  ' + '─' * 96)
        if not self.bridge.connected:
            lines.append('  MORAI Sensor Settings 에서 센서를 Disconnect → Connect 하세요.')
        else:
            lines.append("  ! 표시는 1초 이상 수신이 끊긴 센서입니다.   Ctrl+C 종료")

        # 서버 쪽 사건을 표와 같이 그린다. 이게 없으면 화면 지우기에 묻혀서
        # 접속이 왜 안 됐는지 알 방법이 없다.
        events = self.events.recent()
        if events:
            lines.append('')
            lines.append('  서버 기록')
            lines.extend(f'    {e}' for e in events)
        return '\n'.join(lines)

    def run(self, duration=None, interval=1.0, plain=False):
        self.bridge.start()
        try:
            while duration is None or (time.time() - self.started) < duration:
                out = self.render()
                if plain:
                    print(out, flush=True)
                else:
                    # 화면 지우고 맨 위로 — 한 화면에서 갱신된다
                    sys.stdout.write('\033[2J\033[H' + out + '\n')
                    sys.stdout.flush()
                time.sleep(interval)
        except KeyboardInterrupt:
            pass
        finally:
            self.bridge.stop()
            print('\n' + self.render())


def main(argv=None):
    ap = argparse.ArgumentParser(description='MORAI 센서 실시간 모니터')
    ap.add_argument('--port', type=int, default=9090)
    ap.add_argument('--duration', type=float, default=None, help='초. 생략하면 무한')
    ap.add_argument('--interval', type=float, default=1.0, help='갱신 주기 (초)')
    ap.add_argument('--plain', action='store_true',
                    help='화면을 지우지 않고 계속 덧붙인다 (로그로 남길 때)')
    ap.add_argument('--lidar-stride', type=int, default=4,
                    help='LiDAR 점 샘플링 간격. 크게 하면 가벼워진다')
    a = ap.parse_args(argv)

    Monitor(port=a.port, lidar_stride=a.lidar_stride).run(
        duration=a.duration, interval=a.interval, plain=a.plain)


if __name__ == '__main__':
    main()
