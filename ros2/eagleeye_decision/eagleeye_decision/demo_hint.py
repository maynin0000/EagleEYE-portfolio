"""시연 추적 힌트 — 시나리오가 「지금 이 자리의 차를 쫓아라」 를 알려 오면 인지 트랙 하나를 고른다. ROS 없이 돈다.

시연 시나리오(eagleeye_scenario)는 이상주행 주입 구간이 끝나는 때에 SUSPECT 의 **참값** 위치를 보낸다. 판단은 그 자리에
있는 **인지 트랙**을 골라 REPORT 로 바로 들어가고(patrol_fsm.PatrolFsm.force_report), 다음 틱에 TRACKING 이 된다.
참값은 「어느 차인가」 를 지목하는 데만 쓴다 — 쫓는 것은 여전히 인지 트랙이다. 그래도 참값을 보는 길이라
**demo_hint.enabled 를 켰을 때만** 구독한다(기본 꺼짐 · 켜면 기동 로그에 경고).

    토픽   /scenario/track_hint · std_msgs/String(JSON)
    QoS    RELIABLE · VOLATILE · depth 10 — 판단이 늦게 떴을 때 지난 힌트가 배달되면 엉뚱한 차를 잡는다(/comm/command 와 같다)
    본문   {"hint_id": "uuid", "x": 712.3, "y": -566.1, "vx": -6.1, "vy": 4.7, "sent_at": 1790482728.21,
            "zone": 1, "map_name": "R_KR_PR_Sangam_NoBuildings"}

    x · y      SUSPECT 위치 — MGeo 맵 좌표(m). 인지 트랙과 같은 좌표계다
    vx · vy    SUSPECT 속도(m/s). 빼면 0 — 받은 뒤 흐른 시간만큼 위치를 밀어 예측하는 데 쓴다
    sent_at    보낸 시각(epoch s, 같은 PC 의 벽시계). 빼면 받은 때로 본다
    hint_id    결과(/decision/track_hint_result)를 짝짓는 번호. 빼도 된다
    zone · map_name   기록용. map_name 이 판단 맵과 다르면 받지 않는다

    결과   /decision/track_hint_result · std_msgs/String(JSON) · RELIABLE · VOLATILE
           {"hint_id": "...", "ok": true, "track_id": 17, "distance_m": 2.1, "reason": "", "state": "REPORT"}

**시연 힌트만 추적을 연다**(exclusive · 기본 켬). 켜 두면 상태 머신이 룰 위험도로 관찰(OBSERVE)에 들어가지 않는다
(PatrolFsm.hint_only) — 관찰이 추적으로 가는 유일한 자연 입구라, 막으면 힌트 말고는 추적이 걸릴 길이 없다. 시연에서
지나가는 다른 차를 쫓지 않으려는 것이다. 위험도는 그대로 세어 관제 주변 차량 정보에 싣는다.

**참값 대상(truth_target · 기본 켬 · S15P21A205-238)** — 인지 트랙을 고르지 않고 대상 번호를 suspect_fix.TRUTH_ID 로 둔다.
그 번호의 자리 · 속도는 힌트 뒤 시나리오가 30 Hz 로 보내는 SUSPECT 참값(/scenario/suspect_fix)을 지금 시각으로 민 것이고,
판단 · 제어 모두 그것을 대상으로 쫓는다. 인지 트랙을 쫓으면 번호가 0.2~1 s 마다 바뀌고 SUSPECT 가 몇 초씩 인지에서 빠져
시연 중에 놓쳤다(2026-09-27 상암 sc_test6 — SAFE-05 소실 10 s). 힌트가 추종 범위 안이면 곧바로 REPORT 에 들어간다.
참값이 끊기면(suspect_fix.FRESH_SEC) 대상을 못 본 것으로 두고, SAFE-05 가 평소대로 순찰로 돌려보낸다.

**고르는 규칙**(truth_target 을 끈 때) — 힌트 자리를 속도로 민 곳에서 match_m 안 · 순찰 경로 추종 범위 안 · (둘 다 움직이면) 진행 방향 45° 안인
가장 가까운 트랙. 추종 범위 밖 트랙을 잡으면 SAFE-05 로 곧 놓으므로 받지 않는다. 받은 틱에 없으면 hold_sec 동안 틱마다 다시
찾는다 — 인지가 한두 프레임 놓치는 사이에 힌트가 들어올 수 있다.
"""

import collections
import dataclasses
import json
import math

TOPIC = '/scenario/track_hint'
TOPIC_RESULT = '/decision/track_hint_result'

Hint = collections.namedtuple('Hint', 'hint_id x y vx vy sent_at zone map_name')
# number — 트랙 번호. state — target.TrackState(x y vx vy). followable — 순찰 경로 추종 범위 안인가.
Candidate = collections.namedtuple('Candidate', 'number state followable')
Pick = collections.namedtuple('Pick', 'track_id distance_m')


@dataclasses.dataclass(frozen=True)
class HintRules:
    enabled: bool = False
    exclusive: bool = True          # 켜면 힌트 말고는 추적이 안 열린다 — 룰 위험도 관찰(OBSERVE)을 막는다
    # 예측 자리에서 이만큼 안의 트랙만. **옆 차로 중심(3.5 m)보다 좁게** — SUSPECT 가 인지에서 잠깐 빠진 사이 옆 차로
    # 차를 지목하면 시연이 망가진다. 실측 SUSPECT 는 1.8 m 에 잡혔다(2026-09-27 상암). 못 잡으면 hold_sec 동안 다시 찾는다.
    match_m: float = 3.0
    hold_sec: float = 3.0           # 받은 뒤 이만큼 틱마다 다시 찾는다
    max_age_sec: float = 1.0        # sent_at 이 이만큼 넘게 지난 힌트는 버린다
    heading_deg: float = 45.0       # 둘 다 움직이면 진행 방향이 이만큼 안이어야 같은 차
    min_speed_mps: float = 2.0      # 이보다 느리면 진행 방향을 보지 않는다(target.TargetConfig 와 같다)
    # **참값 대상**(S15P21A205-238 · 머리말) — 인지 트랙을 고르지 않고 SUSPECT 참값을 대상 자체로 쫓는다(대상 번호
    # suspect_fix.TRUTH_ID). 끄면 위 규칙으로 인지 트랙을 고르던 예전 동작이다.
    truth_target: bool = True
    # 참값 자리(뒤축)에서 뒷범퍼까지(m) — 갭(SAFE-02)에서 뺀다. 제어 chase_lock.truth_rear_m 과 같은 값을 준다
    # (eagleeye_common.suspect_fix.TRUTH_REAR_M 주석 — G80 rear_overhang).
    truth_rear_m: float = 1.14


class HintError(ValueError):
    """힌트로 읽을 수 없는 글."""


def parse(text):
    """JSON 글 → Hint. 읽을 수 없으면 HintError."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise HintError(f'JSON 이 아니다 — {exc}') from exc
    if not isinstance(data, dict):
        raise HintError('JSON 객체가 아니다')
    try:
        x, y = float(data['x']), float(data['y'])
    except KeyError as exc:
        raise HintError(f'{exc.args[0]} 가 없다') from exc
    except (TypeError, ValueError) as exc:
        raise HintError(f'위치가 숫자가 아니다 — {exc}') from exc
    if not (math.isfinite(x) and math.isfinite(y)):
        raise HintError('위치가 유한한 수가 아니다')
    try:
        vx, vy = float(data.get('vx') or 0.0), float(data.get('vy') or 0.0)
        sent_at = None if data.get('sent_at') is None else float(data['sent_at'])
    except (TypeError, ValueError) as exc:
        raise HintError(f'속도 · 시각이 숫자가 아니다 — {exc}') from exc
    return Hint(str(data.get('hint_id') or ''), x, y, vx, vy, sent_at,
                data.get('zone'), str(data.get('map_name') or ''))


def predict(hint, dt):
    """받은 뒤 dt 초가 지난 지금 SUSPECT 가 있을 자리."""
    dt = max(0.0, float(dt))
    return hint.x + hint.vx * dt, hint.y + hint.vy * dt


def pick_track(hint, candidates, dt, rules):
    """(Pick, '') 또는 (None, 못 고른 이유).

    candidates — Candidate 목록. dt — 힌트를 보낸 뒤 흐른 시간(s).
    """
    px, py = predict(hint, dt)
    hint_speed = math.hypot(hint.vx, hint.vy)
    best, nearest = None, None
    for c in candidates:
        st = c.state
        d = math.hypot(st.x - px, st.y - py)
        if nearest is None or d < nearest[1]:
            nearest = (c, d)
        if d > rules.match_m or not c.followable:
            continue
        speed = math.hypot(st.vx, st.vy)
        if hint_speed >= rules.min_speed_mps and speed >= rules.min_speed_mps:
            turn = math.degrees(math.atan2(st.vy, st.vx) - math.atan2(hint.vy, hint.vx))
            if abs((turn + 180.0) % 360.0 - 180.0) > rules.heading_deg:
                continue
        if best is None or d < best[1]:
            best = (c, d)
    if best is not None:
        return Pick(best[0].number, round(best[1], 2)), ''
    if nearest is None:
        return None, '트랙이 하나도 없다'
    c, d = nearest
    if d > rules.match_m:
        return None, f'가장 가까운 트랙 #{c.number} 이 {d:.1f} m — {rules.match_m:g} m 밖'
    if not c.followable:
        return None, f'트랙 #{c.number} ({d:.1f} m) 이 순찰 경로 추종 범위 밖'
    return None, f'트랙 #{c.number} ({d:.1f} m) 의 진행 방향이 {rules.heading_deg:g}° 넘게 다르다'


def result_text(hint_id, ok, track_id=0, distance_m=None, reason='', state=''):
    """결과 토픽 본문."""
    return json.dumps({'hint_id': hint_id, 'ok': bool(ok), 'track_id': int(track_id or 0),
                       'distance_m': distance_m, 'reason': reason, 'state': state}, ensure_ascii=False)
