"""정지 장애물 회피 — 경로 차로를 막고 선 물체를 차로 안에서 비껴가고, 안 되면 차선 변경을 요청하고, 둘 다 안 되면 선다.
ROS 없이 돈다(S15P21A205-131).

제어 노드가 매 틱 update 를 부른다. 차로 안 비껴가기는 돌려받은 옆 거리 함수를 차선 변경 옆 거리에 더해 주행기에 넘기고,
차선 변경은 돌려받은 요청을 LaneChange.request 로 넘긴다. 서는 것은 주행기 ACC 몫이다.

  막힘       경로 차로 앞 look_ahead_m 안에서 물체 중심이 차로 안(차로 반폭 안 — 차로 밖 연석 · 가드레일은 뺀다)이고, 속도를 믿는
             트랙이 still_mps 아래로 still_sec 넘게 서 있다. 부르는 쪽이 신호 대기 줄(정지선 앞 queue_zone_m)이라고 하면 뺀다.
             보행자로 분류된 물체는 비껴가지 않는다 — 카메라 분류가 붙어야 나온다(지금 LiDAR 는 장애물 · 레이더는 차량)
  비껴가기    물체 반폭 + 단계 측면 여유 + 자차 반폭만큼 물체 반대쪽으로 옮겨도 자차가 차로 안에 남으면 차로 안에서 비껴간다.
             코사인 램프를 물체 approach_m 앞에서 끝내고(하한 min_nudge_m), 그 길이에서 단계 최대 횡가속을 넘지 않는 속도로
             묶는다. 물체가 자차 뒤로 차 길이 + pass_m 지나거나 lost_sec 동안 안 보이면 차로 가운데로 되돌린다
  차선 변경   차로 안에서 안 되면 'left'(왼쪽 구간이 없으면 'right')를 요청한다. 옮기기 전에 그만두면(구간 부족 · 옆 차로 막힘)
             retry_sec 동안 서서 기다렸다 다시 본다. 옆 차로에서 물체를 지나면 'return' 을 한 번 요청한다
  서기       비껴갈 곳이 없으면 retry_sec 마다 다시 본다 — 그동안 ACC 가 물체 앞에 선다

참고 스택 LatticePlanner(S15P21A205-74, 참값 기반)의 생각 — 차선 폭 안의 옆 후보 · 횡가속 가능성 · 시작한 기동은 끝까지 ·
신호 대기 줄 제외 · 보행자 제외 — 을 센서 트랙 입력으로 옮겼다. 그 코드는 고치지 않는다.
"""

import collections
import dataclasses
import math

from .lane_change import IDLE as LANE_IDLE
from .lane_change import KEEP as LANE_KEEP
from .lane_change import SHIFT as LANE_SHIFT
from .lane_shift import Ramp, shift_length

IDLE, NUDGE, LANE, WAIT = 'IDLE', 'NUDGE', 'LANE', 'WAIT'
STATE_NAMES = {IDLE: '회피 없음', NUDGE: '차로 안 비껴가기', LANE: '회피 차선 변경', WAIT: '막힘 — 서서 기다림'}
CLASS_PEDESTRIAN = 2                    # TrackedObject.CLASS_PEDESTRIAN — 메시지를 import 하지 않아 ROS 없이 돈다

# track — lane_occupancy.Track. rel — 자차 원점에서 경로를 따라 앞 거리(m). lateral — 경로에서 옆 거리(m, 왼쪽 +).
Obstacle = collections.namedtuple('Obstacle', 'track rel lateral')
# offset — 자차 앞 거리 → 차로 안 옆 거리(m) 또는 None. speed_cap — 목표 속도 상한. lane_request — LaneChange 요청.
AvoidCommand = collections.namedtuple('AvoidCommand', 'offset speed_cap lane_request state')


@dataclasses.dataclass(frozen=True)
class AvoidConfig:
    look_ahead_m: float = 40.0          # 앞 이만큼 안 물체를 본다
    lane_half_width_m: float = 1.75     # 경로 차로 반폭
    obstacle_half_width_m: float = 0.9  # 물체 반폭 — 인지가 크기를 안 내므로 승용차로 본다
    ego_half_width_m: float = 0.95      # 자차 반폭(GV70 폭 1.9 m)
    still_mps: float = 0.5              # 이보다 느리면 선 것
    still_sec: float = 3.0              # 이만큼 서 있으면 막힘
    queue_zone_m: float = 30.0          # 신호 정지선 앞 이 안의 물체는 신호 대기 줄(부르는 쪽이 판정)
    approach_m: float = 3.0             # 물체 앞 이만큼에서 다 옮긴다
    pass_m: float = 3.0                 # 물체가 자차 뒤로 차 길이 + 이만큼 지나면 되돌린다
    min_nudge_m: float = 6.0            # 옮기는 길이 하한 — 서 있을 때도 조향 한계(반경 약 4 m) 안
    retry_sec: float = 3.0              # 비껴갈 곳이 없거나 차선 변경을 못 했으면 이만큼 기다렸다 다시 본다
    lost_sec: float = 1.5               # 물체를 이만큼 못 보면 지난 것으로 본다


def find_obstacle(tracks, frame, hint, cfg, front_m, target_id=None):
    """중심이 경로 차로 안(차로 반폭 안)인 가장 가까운 앞 물체 → Obstacle. target_id 를 주면 그 번호를 차로 · 앞뒤 가리지 않고 찾는다.

    차로 밖 물체(연석 · 가드레일 · 가로수)는 막힘으로 보지 않는다 — 차로 가장자리 너머 물체까지 비껴가면 길을 따라 늘어선
    구조물마다 옆으로 흔들리고 차선 변경을 요청한다. LiDAR 클러스터 중심은 보인 면이라 차로에 걸친 차는 대개 차로 안에 잡힌다.
    """
    band = cfg.lane_half_width_m
    best = None
    for t in tracks:
        if target_id is not None and t.id != target_id:
            continue
        p = frame.project(t.x, t.y, hint, back_m=5.0 if target_id is None else 60.0,
                          ahead_m=front_m + cfg.look_ahead_m)
        if p is None:
            continue
        rel, lateral, _ = p
        if target_id is None and (rel <= front_m or abs(lateral) > band):
            continue
        if best is None or rel < best.rel:
            best = Obstacle(t, rel, lateral)
    return best


def nudge_offset(lateral, profile, cfg):
    """물체(경로에서 옆 거리 lateral) 반대쪽으로 비껴갈 옆 거리(m). 0 이면 그대로 지나갈 수 있고, 차로를 벗어나면 None."""
    need = cfg.obstacle_half_width_m + profile.avoid_side_clearance_m + cfg.ego_half_width_m
    d = min(0.0, lateral - need) if lateral >= 0.0 else max(0.0, lateral + need)
    return d if abs(d) + cfg.ego_half_width_m <= cfg.lane_half_width_m else None


def nudge_speed_cap(amplitude, length, profile):
    """길이 length(m)에 amplitude(m)를 코사인으로 옮길 때 단계 최대 횡가속을 넘지 않는 속도 — (A/2)(πv/L)² ≤ a."""
    if amplitude == 0.0 or length <= 0.0:
        return None
    return length / math.pi * math.sqrt(2.0 * profile.max_lateral_accel_mps2 / abs(amplitude))


class Avoidance:

    def __init__(self, route_length=0.0, closed=False, cfg=None):
        self.cfg = cfg or AvoidConfig()
        self.route_length, self.closed = float(route_length), bool(closed)
        self.state = IDLE
        self.still_since = {}           # 트랙 번호 → 서 있기 시작한 시각
        self.target_id = self.target_seen = None
        self.nudge, self.ramp = 0.0, Ramp.hold(0.0)
        self.moved = self.return_sent = False
        self.wait_until = 0.0
        self._s = None                  # 펼친 경로 위 거리 — 순환 경로 이음매에서도 램프가 이어진다
        self._last_text = None
        self.events = collections.deque(maxlen=50)

    def update(self, now, s, v, obstacle, lane, profile, is_queue=lambda rel: False, length_m=4.667):
        """이번 틱 AvoidCommand. s — 경로 위 거리(path_hint × 간격). obstacle — find_obstacle(회피 중이면 target_id 로).

        lane — LaneChange(state · find_span). is_queue(rel) — 그 앞 거리의 물체가 신호 대기 줄인가.
        """
        raw, s = s, self._unwrap(s)
        if obstacle is not None:
            self._note_still(now, obstacle)
            if obstacle.track.id == self.target_id:
                self.target_seen = now
        if self.state == NUDGE:
            return self._nudge(now, s, v, obstacle, profile, length_m)
        if self.state == LANE:
            return self._lane(now, obstacle, lane, length_m)
        if self.state == WAIT:
            if now < self.wait_until:
                return AvoidCommand(None, None, None, WAIT)
            self.state = IDLE
        return self._start(now, raw, s, v, obstacle, lane, profile, is_queue, length_m)

    def _unwrap(self, s):
        if not self.closed or self.route_length <= 0.0:
            return s
        if self._s is None:
            self._s = s
            return s
        u = self._s - self._s % self.route_length + s
        if u < self._s - self.route_length / 2.0:
            u += self.route_length
        elif u > self._s + self.route_length / 2.0:
            u -= self.route_length
        self._s = u
        return u

    def _note_still(self, now, obstacle):
        t = obstacle.track
        if t.velocity_known and math.hypot(t.vx, t.vy) < self.cfg.still_mps:
            self.still_since.setdefault(t.id, now)
        else:
            self.still_since.pop(t.id, None)
        if len(self.still_since) > 100:
            self.still_since = {t.id: self.still_since[t.id]} if t.id in self.still_since else {}

    def _start(self, now, raw, s, v, obstacle, lane, profile, is_queue, length_m):
        if obstacle is None or obstacle.rel <= 0.0 or obstacle.track.classification == CLASS_PEDESTRIAN:
            return AvoidCommand(None, None, None, IDLE)                 # 없음 · 이미 지나감 · 보행자
        t = obstacle.track
        since = self.still_since.get(t.id)
        if since is None or now - since < self.cfg.still_sec or is_queue(obstacle.rel):
            return AvoidCommand(None, None, None, IDLE)
        d = nudge_offset(obstacle.lateral, profile, self.cfg)
        if d == 0.0:
            return AvoidCommand(None, None, None, IDLE)            # 비껴 서 있어 그대로 지나간다
        self.target_id, self.target_seen = t.id, now
        if d is not None:
            length = max(self.cfg.min_nudge_m, min(shift_length(v, d, profile), obstacle.rel - self.cfg.approach_m))
            self.nudge, self.ramp, self.state = d, Ramp(s, 0.0, s + length, 1.0), NUDGE
            self._event(now, f'#{t.id} {obstacle.rel:.0f} m 앞 정지 — 차로 안에서 {d:+.2f} m 비껴간다({length:.0f} m)')
            return self._nudge(now, s, v, obstacle, profile, length_m)
        if lane.state == LANE_IDLE:
            for side in ('left', 'right'):
                span, _ = lane.find_span(raw, side)
                if span is not None:
                    self.state, self.moved, self.return_sent = LANE, False, False
                    self._event(now, f'#{t.id} {obstacle.rel:.0f} m 앞 정지 — 차로 안에서 못 비껴가 {side} 차선 변경 요청')
                    return AvoidCommand(None, None, side, LANE)
        return self._wait(now, f'#{t.id} {obstacle.rel:.0f} m 앞 정지 — 비껴갈 곳이 없어 선다')

    def _nudge(self, now, s, v, obstacle, profile, length_m):
        passed = (obstacle is not None and obstacle.track.id == self.target_id
                  and obstacle.rel <= -(length_m + self.cfg.pass_m))
        lost = self.target_seen is None or now - self.target_seen > self.cfg.lost_sec
        if self.ramp.a1 == 1.0 and (passed or lost):
            a = self.ramp.at(s)
            back = max(self.cfg.min_nudge_m, shift_length(v, a * self.nudge, profile))
            self.ramp = Ramp(s, a, s + back, 0.0)
            self._event(now, '물체를 지났다 — 차로 가운데로 돌아간다' if passed else '물체를 놓쳤다 — 차로 가운데로 돌아간다')
        elif self.ramp.a1 == 0.0 and self.ramp.done(s):
            return self._finish(now, '비껴가기 끝')
        ramp, d = self.ramp, self.nudge
        cap = None if ramp.done(s) else nudge_speed_cap(abs(ramp.a1 - ramp.a0) * d, ramp.s1 - ramp.s0, profile)
        return AvoidCommand(lambda ahead: d * ramp.at(s + ahead), cap, None, NUDGE)

    def _lane(self, now, obstacle, lane, length_m):
        if lane.state in (LANE_SHIFT, LANE_KEEP):
            self.moved = True
        if lane.state == LANE_IDLE:
            if self.moved:
                return self._finish(now, '차선 변경 회피 끝')
            return self._wait(now, '차선 변경을 못 했다 — 서서 기다렸다 다시 본다')
        passed = (obstacle is not None and obstacle.track.id == self.target_id
                  and obstacle.rel <= -(length_m + self.cfg.pass_m))
        lost = self.target_seen is None or now - self.target_seen > self.cfg.lost_sec
        if lane.state == LANE_KEEP and not self.return_sent and (passed or lost):
            self.return_sent = True
            self._event(now, '물체를 지났다 — 경로 차로로 복귀 요청' if passed else '물체를 놓쳤다 — 경로 차로로 복귀 요청')
            return AvoidCommand(None, None, 'return', LANE)
        return AvoidCommand(None, None, None, LANE)

    def _wait(self, now, text):
        self._event(now, text)
        self.state, self.wait_until = WAIT, now + self.cfg.retry_sec
        self.target_id = self.target_seen = None
        return AvoidCommand(None, None, None, WAIT)

    def _finish(self, now, text):
        self._event(now, text)
        self.state, self.nudge, self.ramp = IDLE, 0.0, Ramp.hold(0.0)
        self.target_id = self.target_seen = None
        self.moved = self.return_sent = False
        return AvoidCommand(None, None, None, IDLE)

    def _event(self, now, text):
        """같은 문장이 되풀이되면(서서 기다리며 다시 볼 때) 한 번만 남긴다."""
        if text != self._last_text:
            self._last_text = text
            self.events.append((now, text))
