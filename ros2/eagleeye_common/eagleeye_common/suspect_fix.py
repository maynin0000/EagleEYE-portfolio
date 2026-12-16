# -*- coding: utf-8 -*-
"""시연 추적 중 SUSPECT 참값 위치 — 쫓는 트랙이 정말 SUSPECT 인지 확인하는 기준. ROS 없이 돈다.

시연 시나리오(eagleeye_scenario)가 추적 힌트를 보낸 뒤로 SUSPECT 참값 위치를 주행 루프마다(30 Hz) 계속 낸다. 판단(대상 번호)과
제어(chase_lock)가 **같은 판정으로** 이 위치 둘레의 트랙만 대상으로 받는다 — 인지가 번호를 바꾸거나 SUSPECT 를 잠깐
놓친 사이 옆 차로의 동행 차량으로 옮겨 가던 것을 막는다(2026-09-27 상암 — 판단은 #147, 제어는 옆 5.7 m 의 #210).

**주행은 여전히 인지 트랙으로 한다.** 참값은 「어느 트랙이 SUSPECT 인가」 를 가르는 데만 쓴다. 판단 · 제어 모두
demo_hint 를 켠 시연에서만 구독한다.

    토픽   /scenario/suspect_fix · std_msgs/String(JSON) · RELIABLE · VOLATILE · depth 10
    본문   {"x": 712.3, "y": -566.1, "vx": -6.1, "vy": 4.7, "a": -3.2, "sent_at": 1790482728.21}
           (맵 좌표 m · m/s · 진행 방향 가속도 m/s² — 빼면 0 · epoch s)

**같은 차인가**는 SUSPECT 진행 방향 기준으로 옆 · 앞뒤를 따로 본다. 옆 차로 차는 3.5 m 옆이라 옆 게이트(2 m)에
걸리고, 인지 트랙 중심과 참값 중심의 차이 · 지연은 주로 앞뒤로 나와 앞뒤 게이트(5 m)는 넓게 둔다. SUSPECT 가 느리면
(방향을 믿기 어려우면) 원 하나로 본다.

**참값 대상**(TRUTH_ID · S15P21A205-238) — 판단이 힌트로 추적에 들어갈 때 대상 번호를 인지 트랙이 아니라 이 번호로
준다. 이 번호의 자리 · 속도는 참값을 지금 시각으로 민 것이다(FixHolder.state). 인지 번호는 0.2~1 s 마다 바뀌고 SUSPECT 를
몇 초씩 못 보기도 해서(2026-09-27 상암 sc_test6 — 60 s 에 대상 번호 30 번 넘게 바뀜 · SAFE-05 소실 10 s), 트랙을 확인하는
것만으로는 시연 중 놓쳤다. 인지 트랙은 SUSPECT 둘레의 중복을 ACC · AEB · 옆 차로 점유에서 빼는 데만 쓴다.
"""

import collections
import json
import math

TOPIC = '/scenario/suspect_fix'

# a — 진행 방향 가속도(m/s², 감속이 음수). 제어가 SUSPECT 감속에 맞춰 붙는 속도 · 제동을 정한다. 옛 글에는 없어 0 이다.
Fix = collections.namedtuple('Fix', 'x y vx vy sent_at a', defaults=(0.0,))

LAT_M = 2.0             # 옆 — 옆 차로 중심(3.5 m)보다 좁게
LON_M = 5.0             # 앞뒤 — 트랙 중심 · 지연 오차를 받는다
SLOW_MPS = 2.0          # 이보다 느리면 방향을 보지 않고 원(LAT_M 과 LON_M 사이)으로 본다
FRESH_SEC = 1.0         # 이보다 늙은 위치는 기준으로 쓰지 않는다

# 참값 대상 번호 — 인지 번호(수백대)와 제어의 LEGACY_ID_OFFSET(1,000,000)과 겹치지 않는다. FollowTarget.target_id 는 uint32.
# 시나리오 쪽(eagleeye_scenario runtime)은 이 모듈을 못 읽는 자리(윈도우 파이썬)에서도 돌아 같은 값을 따로 적는다.
TRUTH_ID = 900_000
TRUTH_SOURCE = 'suspect_truth'      # 참값 대상 트랙의 source — 받는 쪽이 뒤축 자리 → 뒷범퍼를 고친다
# 참값 자리에서 뒷범퍼까지(m) — 차간 · 갭을 잴 때 뺀다. **참값 자리는 차 중심이 아니라 뒤축이다**(MORAI transform · 자차
# 인지 pose 와 같은 점 — 정차 중 3 cm 안으로 일치, 2026-09-27 상암). 그래서 뒷범퍼까지는 rear_overhang 이다 — SUSPECT
# G80 의 GetVehicleSpec rear_overhang 1.14 m(tools/morai-grpc-tester/runs/20260909-132900-collect/meta.json).
# 차 중심으로 보고 전장 절반(2.5 m)을 뺐더니 차간이 1.4 m 작게 나와, 신호 앞에서 붙는 순간 차간이 음수로 읽혀 제동이
# 풀렸다(2026-09-27 sc_test6 추돌). SUSPECT 차종을 바꾸면 그 차의 rear_overhang 으로 바꾼다.
TRUTH_REAR_M = 1.14


class FixError(ValueError):
    """위치로 읽을 수 없는 글."""


def parse(text):
    """JSON 글 → Fix. 읽을 수 없으면 FixError."""
    try:
        data = json.loads(text)
        x, y = float(data['x']), float(data['y'])
        vx, vy = float(data.get('vx') or 0.0), float(data.get('vy') or 0.0)
        a = float(data.get('a') or 0.0)
        sent_at = None if data.get('sent_at') is None else float(data['sent_at'])
    except (TypeError, ValueError, KeyError, AttributeError) as exc:
        raise FixError(f'SUSPECT 위치를 읽을 수 없다 — {exc}') from exc
    if not all(math.isfinite(v) for v in (x, y, vx, vy, a)):
        raise FixError('SUSPECT 위치가 유한한 수가 아니다')
    return Fix(x, y, vx, vy, sent_at, a)


def predict(fix, dt):
    """보낸 뒤 dt 초 지난 지금 SUSPECT 가 있을 자리."""
    dt = max(0.0, float(dt))
    return fix.x + fix.vx * dt, fix.y + fix.vy * dt


def offsets(fix, dt, x, y):
    """(앞뒤, 옆) — (x, y) 가 SUSPECT 예측 자리에서 진행 방향으로 얼마나 앞 · 옆인가. 느리면 (거리, 거리)."""
    px, py = predict(fix, dt)
    dx, dy = x - px, y - py
    speed = math.hypot(fix.vx, fix.vy)
    if speed < SLOW_MPS:
        d = math.hypot(dx, dy)
        return d, d
    hx, hy = fix.vx / speed, fix.vy / speed
    return dx * hx + dy * hy, -dx * hy + dy * hx


def matches(fix, dt, x, y, lat_m=LAT_M, lon_m=LON_M):
    """(x, y) 가 SUSPECT 로 볼 자리인가."""
    lon, lat = offsets(fix, dt, x, y)
    if math.hypot(fix.vx, fix.vy) < SLOW_MPS:
        return lon <= 0.5 * (lat_m + lon_m)
    return abs(lat) <= lat_m and abs(lon) <= lon_m


def distance(fix, dt, x, y):
    """SUSPECT 예측 자리까지 거리(m) — 로그용."""
    px, py = predict(fix, dt)
    return math.hypot(x - px, y - py)


class FixHolder:
    """마지막 위치와 받은 시각. 받은 시각은 받는 쪽 단조 시계, 보낸 뒤 흐른 시간은 벽시계로 잰다(같은 PC)."""

    def __init__(self, fresh_sec=FRESH_SEC):
        self.fresh_sec = float(fresh_sec)
        self.fix = None
        self.at = None          # 받은 단조 시각
        self.age = 0.0          # 받을 때 이미 흐른 시간(보낸 → 받음)

    def receive(self, fix, mono_now, wall_now):
        self.fix, self.at = fix, float(mono_now)
        self.age = 0.0 if fix.sent_at is None else max(0.0, float(wall_now) - fix.sent_at)

    def current(self, mono_now):
        """(Fix, 보낸 뒤 흐른 시간) — 늙었으면 None."""
        if self.fix is None or mono_now - self.at > self.fresh_sec:
            return None
        return self.fix, self.age + (mono_now - self.at)

    def state(self, mono_now):
        """(x, y, vx, vy) — SUSPECT 가 지금 있을 자리와 속도. 늙었으면 None."""
        got = self.current(mono_now)
        if got is None:
            return None
        fix, dt = got
        x, y = predict(fix, dt)
        return x, y, fix.vx, fix.vy
