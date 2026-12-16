"""옆 차로 점유 판정 — 인지 트랙으로 목표 차로의 앞 빈 거리 · 옆 · 뒤차 TTC 를 본다. ROS 없이 돈다(S15P21A205-129).

차선 변경 기동(lane_change.py)이 옮기기 전과 옮기는 동안 매 틱 부른다. 추월 · 회피도 같은 판정을 쓴다. 입력은 센서
트랙뿐이다 — 참값 객체를 쓰지 않는다(센서 기반 원칙).

  목표 차로  경로에서 옆 거리가 그 자리 차로 중심 ± band_m 안인 물체. 경로 차로로 돌아갈 때는 중심이 0 이다
  앞        자차 앞범퍼에서 물체까지가 공격성 단계 lane_front_gap_m 보다 가깝다
  옆        물체가 자차 앞범퍼 + side_margin_m ~ 뒤범퍼 − side_margin_m 사이에 있다
  뒤        다가오는 속도(물체의 경로 방향 속도 − 자차 속도)로 잰 TTC 가 lane_rear_ttc_sec 보다 짧다.
            속도를 모르는 트랙(처음 잡힌 검출)은 뒤범퍼에서 unknown_rear_m 안이면 막힌 것으로 본다
  보는 범위  뒤 rear_range_m(인지 LiDAR 뒤쪽 관심영역 40 m) · 앞 lane_front_gap_m. 그 밖은 모른다 — 빈 것으로 친다

물체 위치는 트랙 중심이다. LiDAR 클러스터 중심은 보인 면의 중심이라 차 한 대 길이만큼 어긋날 수 있다 — 앞 · 뒤 거리를
중심으로 재는 것은 그만큼 느슨하고, 옆 여유(side_margin_m)가 그 몫을 받는다.
"""

import collections
import dataclasses

# 제어 노드가 TrackedObject 에서 옮겨 담는다. 위치 · 속도는 맵 좌표계(m · m/s).
# velocity_known — 속도를 믿을 수 있는가(프레임 간 연관이 된 트랙). 처음 잡힌 검출은 속도가 0 으로 온다.
# classification — TrackedObject.classification(회피가 보행자를 가린다). 모르면 기본값 0.
Track = collections.namedtuple('Track', 'x y vx vy id source velocity_known classification', defaults=(0,))

# 막은 트랙과 근거. zone '앞' · '옆' · '뒤', gap 은 범퍼에서 물체까지(m), ttc 는 뒤차만(s).
Blocker = collections.namedtuple('Blocker', 'zone track rel lateral gap ttc')
# 옆 차로 앞 트랙과 이만큼은 늘 떨어져 들어간다 (m) — 순찰 추종 하한(follow.min_gap_m)과 같은 눈금이다.
FRONT_MIN_GAP_M = 8.0

# 이보다 느리게 다가오면 TTC 를 재지 않는다(m/s) — 추적 속도 잡음.
MIN_CLOSING_MPS = 0.3


@dataclasses.dataclass(frozen=True)
class OccupancyConfig:
    band_m: float = 1.6             # 차로 중심에서 옆으로 이만큼 안이면 그 차로 물체 — 차 반폭 0.95 + 클러스터 중심 어긋남
    side_margin_m: float = 3.0      # 옆 — 앞 · 뒤범퍼에서 이만큼 더
    rear_range_m: float = 40.0      # 뒤로 이만큼까지 본다 — 인지 LiDAR 뒤쪽 관심영역
    unknown_rear_m: float = 20.0    # 속도를 모르는 뒤 물체는 이 안이면 막힌 것
    front_m: float = 3.7            # pose 원점 → 앞범퍼 (GetActorState bounding_box · signal_gate 와 같다)
    length_m: float = 4.667         # 차 길이 — 뒤범퍼는 원점에서 length_m − front_m 뒤


def blockers(tracks, frame, hint, v_ego, lane_center, profile, cfg):
    """목표 차로를 막는 트랙 → [Blocker] (범퍼에서 가까운 순).

    frame        경로 좌표(path_frame.PathFrame). hint 는 자차가 선 웨이포인트 번호다
    v_ego        자차 속력(m/s)
    lane_center  rel(자차에서 경로를 따라 잰 앞뒤 거리) → 그 자리 목표 차로 중심의 옆 거리(m). 모르면 None
    profile      공격성 단계 기준치(aggressiveness.ManeuverProfile) — lane_front_gap_m · lane_rear_ttc_sec
    """
    rear_m = cfg.length_m - cfg.front_m
    out = []
    for t in tracks:
        p = frame.project(t.x, t.y, hint, back_m=rear_m + cfg.rear_range_m,
                          ahead_m=cfg.front_m + profile.lane_front_gap_m)
        if p is None:
            continue
        rel, lateral, (hx, hy) = p
        center = lane_center(rel)
        if center is None or abs(lateral - center) > cfg.band_m:
            continue
        if rel > cfg.front_m + cfg.side_margin_m:
            gap = rel - cfg.front_m
            if gap >= profile.lane_front_gap_m:
                continue
            ttc = None
            if t.velocity_known and gap >= FRONT_MIN_GAP_M:
                # **앞 트랙은 다가가는 속도로 따진다.** 같이 달리거나 멀어지는 차는 앞 공간이 줄지 않는다 —
                # 최소 간격만 지키면 그 뒤로 들어가도 된다. 전에는 속도와 상관없이 lane_front_gap_m(20~30 m)
                # 안이면 막힘이라, 추월 뒤 경로 차로 26 m 앞의 레이더 헛트랙(번호가 1 초마다 바뀌는)에
                # 복귀가 20 초 넘게 묶였다(2026-09-25 KIAPI 실측). 사람 눈에는 「안전거리가 과하다」 로 보였다.
                closing = v_ego - (t.vx * hx + t.vy * hy)
                if closing < MIN_CLOSING_MPS:
                    continue
                ttc = gap / closing
                if ttc >= profile.lane_rear_ttc_sec:
                    continue
            out.append(Blocker('앞', t, rel, lateral, gap, ttc))
        elif rel >= -(rear_m + cfg.side_margin_m):
            out.append(Blocker('옆', t, rel, lateral, 0.0, None))
        else:
            gap = -rel - rear_m
            if gap > cfg.rear_range_m:
                continue
            if not t.velocity_known:
                if gap < cfg.unknown_rear_m:
                    out.append(Blocker('뒤', t, rel, lateral, gap, None))
                continue
            closing = t.vx * hx + t.vy * hy - v_ego
            if closing >= MIN_CLOSING_MPS and gap / closing < profile.lane_rear_ttc_sec:
                out.append(Blocker('뒤', t, rel, lateral, gap, gap / closing))
    return sorted(out, key=lambda b: b.gap)


def describe(blocker):
    """'뒤 lidar#12 18.0 m · TTC 3.0 s' — 로그 · 상태 줄에 찍는다."""
    t = blocker.track
    ttc = f' · TTC {blocker.ttc:.1f} s' if blocker.ttc is not None else ''
    return f'{blocker.zone} {t.source or "track"}#{t.id} {blocker.gap:.1f} m{ttc}'
