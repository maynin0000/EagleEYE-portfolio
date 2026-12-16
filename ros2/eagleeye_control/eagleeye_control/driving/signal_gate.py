"""신호 교차로 정지 판정 — 경로 앞 정지선에서 설지, 선다면 목표 속도 상한. ROS 없이 돈다(S15P21A205-100).

정지선은 경로를 만들 때 한 번 구해 둔다(eagleeye_common.traffic_light · route info['stop_lines']). 제어 노드는
매 틱 경로 위 위치 · 속도 · 받은 신호 상태로 update 를 부르고, 나온 상한을 driver.execute 의 speed_cap 으로
넘긴다. vendor ACC 의 traffic_light 입력은 쓰지 않는다 — 진행 신호를 16 · 48 두 값으로만 봐서 황색 + 직진
녹색(20)에 서고, 진행 방향 · 입력 끊김 · 황색 딜레마를 모른다.

  넘어도 되나      그 링크의 진행 방향(related_signal)으로 정한다. 황색이 같이 켜져 있어도 그 방향 녹색이 켜져
                   있으면 넘는다 — 좌회전 녹색이 끝날 때 48 → 20(황 + 직진 녹)이 온다(2026-09-14 실측).
                     left               좌회전 녹색
                     left_unprotected   좌회전 녹색 또는 직진 녹색
                     그 밖              직진 녹색 — straight · right · right_unprotected · 방향 정보 없음
  서는 곳          앞범퍼(pose + front_m)가 정지선 margin_m 앞. 상한은 sqrt(2 · decel · (남은 거리 − margin_m −
                   속도 · lead_sec)) — 속도 제어가 늦게 따라오는 만큼 앞당겨 줄인다. 다 서면 같은 자리다.
  입력 끊김        그 신호 상태가 stale_sec 넘게 없으면 넘으면 안 되는 색으로 본다 — 교차로 앞에 선다.
  딜레마           넘어도 되던 신호가 바뀐 틱(끊김 포함)이나 처음 본 틱에 hard_decel 로도 정지선 앞에 못 서면
                   지나간다. 이미 선 차(stop_speed_mps 이하)는 지나가지 않는다.
  비보호 우회전    right_unprotected 는 넘으면 안 되는 색이면 앞범퍼가 정지선 stop_zone_m 안에서 hold_sec 동안
                   섰다가 지나간다 — 적색 신호 우회전 일시정지(도로교통법 시행규칙). 녹색이면 서지 않는다.
  지나간 정지선    넘어도 될 때 앞범퍼가 정지선에 닿으면 그 정지선은 지나간 것으로 본다 — 교차로 안에서 신호가
                   바뀌어도 서지 않는다. 적색에 조금 넘어 섰으면(pass_m 안) 계속 선다.
"""

import collections
import math
from dataclasses import dataclass

from eagleeye_common.traffic_light import GREEN, LEFT, RED, YELLOW

RIGHT_UNPROTECTED = 'right_unprotected'

# MGeo related_signal → 로그에 찍는 말.
TURN_NAMES = {'straight': '직진', 'left': '좌회전', 'right': '우회전',
              'left_unprotected': '비보호 좌회전', RIGHT_UNPROTECTED: '비보호 우회전'}


def may_go(color, turn):
    """이 색이면 그 방향으로 정지선을 넘어도 되나. 색을 모르면(None) 안 된다."""
    if color is None:
        return False
    if turn == 'left':
        return bool(color & LEFT)
    if turn == 'left_unprotected':
        return bool(color & (LEFT | GREEN))
    return bool(color & GREEN)


def stop_speed_cap(distance, decel, margin):
    """앞범퍼에서 정지선까지 distance(m) 남았을 때 margin 앞에 서기 위한 속도 상한 (m/s)."""
    room = distance - margin
    return 0.0 if room <= 0.0 else math.sqrt(2.0 * decel * room)


def color_name(color):
    """로그 · 상태 줄용 — 20 → '황+녹'. 입력이 없으면(None) '없음'."""
    if color is None:
        return '없음'
    lit = [name for bit, name in ((RED, '적'), (YELLOW, '황'), (GREEN, '녹'), (LEFT, '좌'))
           if color & bit]
    return '+'.join(lit) or str(color)


def summarize(stops):
    """정지선 목록 한 줄 — '직진 8 · 비보호 우회전 3 · 좌회전 3'. 경로를 만들 때 로그에 찍는다."""
    counts = collections.Counter(TURN_NAMES.get(stop.turn, stop.turn or '방향 없음') for stop in stops)
    return ' · '.join(f'{name} {n}' for name, n in counts.items())


@dataclass(frozen=True)
class SignalConfig:
    horizon_m: float = 80.0         # 앞범퍼 앞 이만큼 안의 정지선을 본다 — 40 km/h 를 2 m/s² 로 세우는 거리 31 m 의 두 배 남짓
    stale_sec: float = 1.0          # 신호 상태가 이만큼 없으면 끊긴 것
    decel: float = 2.0              # 정지 감속도 (m/s²) — 곡선 앞 감속(driver decel_limit)과 같다
    lead_sec: float = 0.5           # 상한을 속도 × 이 시간만큼 앞당긴다 — 속도 제어 지연
    hard_decel: float = 4.0         # 딜레마 판정 감속도 — 이것으로도 정지선 앞에 못 서면 지나간다
    margin_m: float = 1.5           # 앞범퍼를 정지선 이만큼 앞에 세운다
    front_m: float = 3.7            # pose 원점 → 앞범퍼 (m). GetActorState bounding_box 중심 전방 1.33 + 반길이 2.33
    pass_m: float = 5.0             # 앞범퍼가 정지선을 이만큼 넘을 때까지 그 정지선을 본다
    stop_speed_mps: float = 0.3     # 이하면 선 것
    stop_zone_m: float = 5.0        # 비보호 우회전 — 앞범퍼가 정지선 이 안에서 서야 일시정지로 친다
    hold_sec: float = 1.0           # 비보호 우회전 일시정지 시간


@dataclass(frozen=True)
class SignalCommand:
    stop: object                    # eagleeye_common.traffic_light.StopLine
    distance_m: float               # 앞범퍼 → 정지선 (m). 넘었으면 음수
    color: object                   # 신호 색 비트. 입력이 끊겼으면 None
    speed_cap_mps: object           # 목표 속도 상한 (m/s). 서지 않아도 되면 None
    reason: str


class _StopState:
    """정지선 하나를 지나갈 때까지 들고 있는 판정 상태."""

    __slots__ = ('was_go', 'passing', 'stopped_at')

    def __init__(self):
        self.was_go = None          # 직전 틱에 넘어도 됐나. 처음 보면 None
        self.passing = False        # 지나간다 — 넘어도 될 때 정지선에 닿았거나 딜레마 · 일시정지를 마쳤다
        self.stopped_at = None      # 비보호 우회전 — 정지선 앞에 서기 시작한 시각


def _stop_reason(color):
    if color is None:
        return '신호 입력 없음'
    if color & RED:
        return '적색'
    if color & YELLOW:
        return '황색'
    return '진행 신호 아님'


class SignalGate:
    """경로 위 정지선 → 틱마다 정지 판정. 순환 경로면 한 바퀴 길이로 감아 본다."""

    def __init__(self, stops, length_m, closed, config=None):
        self.stops = list(stops)
        self.length = float(length_m)
        self.closed = bool(closed)
        self.cfg = config or SignalConfig()
        self._states = {}           # 보고 있는 정지선 → _StopState

    def ahead(self, ego_s):
        """앞범퍼 기준 [-pass_m, horizon_m] 안의 정지선과 거리 — 가까운 순. ego_s 는 pose 원점의 경로 위 거리."""
        c = self.cfg
        front = ego_s + c.front_m
        found = []
        for stop in self.stops:
            d = stop.s - front
            if self.closed and self.length > 0.0:
                d = (d + c.pass_m) % self.length - c.pass_m
            if -c.pass_m <= d <= c.horizon_m:
                found.append((d, stop))
        found.sort(key=lambda item: item[0])
        return [(stop, d) for d, stop in found]

    def update(self, now, ego_s, ego_v, states):
        """이번 틱의 판정. states 는 {신호 id: (색 비트, 받은 시각)} 이고 now 와 같은 시계다.

        보는 정지선이 없으면 None. 여럿이면(교차로 둘이 가깝다) 모두 판정해 상한이 가장 낮은 것을 돌려준다 —
        상한이 없으면 가장 가까운 것. 판정 상태는 정지선이 보는 범위를 벗어나면 버린다.
        """
        ego_v = max(0.0, float(ego_v))
        seen = self.ahead(ego_s)
        self._states = {stop: self._states.get(stop) or _StopState() for stop, _ in seen}
        best = None
        for stop, d in seen:
            cmd = self._judge(self._states[stop], stop, d, now, ego_v, states)
            if best is None or (cmd.speed_cap_mps is not None and (
                    best.speed_cap_mps is None or cmd.speed_cap_mps < best.speed_cap_mps)):
                best = cmd
        return best

    def _judge(self, st, stop, d, now, ego_v, states):
        c = self.cfg
        got = states.get(stop.light_id)
        color = None if got is None or now - got[1] > c.stale_sec else got[0]
        if st.passing:
            return SignalCommand(stop, d, color, None, '지나간다')
        if may_go(color, stop.turn):
            st.was_go, st.stopped_at = True, None
            if d <= 0.0:
                st.passing = True       # 넘어도 될 때 정지선에 닿았다 — 교차로 안에서 신호가 바뀌어도 서지 않는다
            return SignalCommand(stop, d, color, None, '진행')
        if (st.was_go is not False and ego_v > c.stop_speed_mps
                and ego_v * ego_v / (2.0 * c.hard_decel) > d):
            st.passing = True
            return SignalCommand(stop, d, color, None, '서기엔 가깝다 — 지나간다')
        st.was_go = False
        reason = _stop_reason(color)
        if stop.turn == RIGHT_UNPROTECTED:
            if ego_v <= c.stop_speed_mps and d <= c.stop_zone_m:
                if st.stopped_at is None:
                    st.stopped_at = now
                if now - st.stopped_at >= c.hold_sec:
                    st.passing = True
                    return SignalCommand(stop, d, color, None, f'{reason} — 비보호 우회전 일시정지 뒤 진행')
            else:
                st.stopped_at = None
            reason = f'{reason} — 비보호 우회전 일시정지'
        cap = stop_speed_cap(d - ego_v * c.lead_sec, c.decel, c.margin_m)
        return SignalCommand(stop, d, color, cap, reason)
