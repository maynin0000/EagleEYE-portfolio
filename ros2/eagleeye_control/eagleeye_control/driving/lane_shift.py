"""차선 변경 경로 모양 — 경로 위 거리에 따라 옆 차로 쪽으로 옮긴 정도(0~1)와 옮기는 길이. ROS 없이 돈다(S15P21A205-129).

옆 거리 = 옆 차로 중심 옆 거리(lane_spans 구간 offsets) × 옮긴 정도. 옮긴 정도는 경로 위 거리에 대한 코사인 램프다 — 양 끝
기울기가 0 이라 옮기기 시작과 끝에서 조향이 튀지 않는다. 옆 차로 폭이 구간 안에서 바뀌어도(K-City 2.5~4.2 m) 그 중심을
그대로 따라간다.

  옮기는 길이  속도 × 공격성 단계 lane_change_sec. 코사인 램프의 최대 횡가속은 (Δd/2)(π v / L)² 이라 단계 최대 횡가속을
              넘지 않게 L ≥ π v √(Δd / 2a) 로 늘린다. 저속에서도 MIN_SHIFT_M 보다 짧게 두지 않는다 — 12 m 에 3.5 m 를 옮기면
              가장 급한 곳이 반경 8.3 m 로 조향 한계(반경 약 4 m) 안이다
  순환 경로   위치는 웨이포인트 번호 × 간격이라 한 바퀴마다 0 으로 돌아간다. 기동은 한 구간 안에서 하므로 구간 좌표
              (in_span_frame)로 옮겨 잰다 — 이음매에 걸친 구간은 start 가 음수다
"""

import math

MIN_SHIFT_M = 12.0


class Ramp:
    """경로 위 거리 s0 에서 a0, s1 에서 a1 — 사이는 코사인. s0 앞은 a0, s1 뒤는 a1 이다."""

    def __init__(self, s0, a0, s1, a1):
        self.s0, self.a0, self.s1, self.a1 = float(s0), float(a0), float(s1), float(a1)

    @classmethod
    def hold(cls, a):
        """어디서나 a."""
        return cls(0.0, a, 0.0, a)

    def at(self, s):
        if s <= self.s0:
            return self.a0
        if s >= self.s1:
            return self.a1
        u = (s - self.s0) / (self.s1 - self.s0)
        return self.a0 + (self.a1 - self.a0) * (1.0 - math.cos(math.pi * u)) / 2.0

    def done(self, s):
        return s >= self.s1


def shift_length(v, delta_m, profile, min_shift_m=MIN_SHIFT_M):
    """옆으로 delta_m 옮기는 데 쓸 경로 길이(m). v 는 옮기는 동안 낼 속력(m/s)이다."""
    v, d = max(0.0, float(v)), abs(float(delta_m))
    by_time = v * profile.lane_change_sec
    by_accel = math.pi * v * math.sqrt(d / (2.0 * profile.max_lateral_accel_mps2)) if d > 0.0 else 0.0
    return max(min_shift_m, by_time, by_accel)


def in_span_frame(span, s, length, closed):
    """경로 위 거리 s → 구간 좌표. 순환 경로면 한 바퀴 앞 · 뒤 가운데 구간에 가장 가까운 값을 고른다."""
    if not closed or length <= 0.0:
        return s

    def away(c):
        return max(span.start - c, 0.0, c - span.end)

    return min((s, s - length, s + length), key=away)


def lateral_offset(span, ramp, s):
    """구간 좌표 s 의 옆 거리(m, 왼쪽 +) — 옆 차로 중심 × 옮긴 정도. 구간 밖은 가까운 끝의 차로 중심을 쓴다."""
    a = ramp.at(s)
    if a == 0.0:
        return 0.0
    return a * span.offset_at(min(max(s, span.start), span.end))
