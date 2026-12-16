"""lap_metrics — 기록기 채점 식. 한 변 100 m 정사각형 순환 경로(0.5 m 간격)로 본다. ROS 없이 돈다."""

import math

import pytest

from eagleeye_morai_io.lap_metrics import (MAX_STEP_M, RESEARCH_M, Odometer, RouteTracker, Series,
                                           segment_distance)

SPACING = 0.5
CORNERS = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]


def square(closed=True):
    points = []
    sides = 4 if closed else 3
    for k in range(sides):
        (ax, ay), (bx, by) = CORNERS[k], CORNERS[(k + 1) % 4]
        for i in range(int(100.0 / SPACING)):
            t = i * SPACING / 100.0
            points.append((ax + (bx - ax) * t, ay + (by - ay) * t))
    if not closed:
        points.append(CORNERS[3])
    return points


def outside(points, offset):
    """각 점을 사각형 바깥쪽으로 offset 만큼 밀어낸 궤적(코너는 대각선으로)."""
    out = []
    for x, y in points:
        dx = -1.0 if x < 50.0 else 1.0
        dy = -1.0 if y < 50.0 else 1.0
        sx = offset if abs(x - 50.0) > 49.9 else 0.0
        sy = offset if abs(y - 50.0) > 49.9 else 0.0
        out.append((x + dx * sx, y + dy * sy))
    return out


def test_segment_distance_perpendicular_and_endpoints():
    assert segment_distance(5.0, 3.0, 0.0, 0.0, 10.0, 0.0) == pytest.approx(3.0)
    assert segment_distance(-4.0, 3.0, 0.0, 0.0, 10.0, 0.0) == pytest.approx(5.0)   # 선분 밖 → 끝점
    assert segment_distance(1.0, 1.0, 2.0, 2.0, 2.0, 2.0) == pytest.approx(math.sqrt(2))   # 길이 0


def test_series_percentile_interpolates():
    s = Series()
    assert (s.mean, s.max, s.percentile(0.95)) == (None, None, None)
    for v in (1.0, 2.0, 3.0, 4.0):
        s.add(v)
    assert (s.mean, s.max, len(s)) == (2.5, 4.0, 4)
    assert s.percentile(0.5) == 2.5 and s.percentile(0.95) == pytest.approx(3.85)


def test_odometer_ignores_teleport_and_jitter():
    o = Odometer()
    o.advance(0.0, 0.0)
    o.advance(1.0, 0.0)
    o.advance(1.0005, 0.0)                     # 1 mm 미만 흔들림
    o.advance(1.0 + MAX_STEP_M + 1.0, 0.0)     # 순간이동 — 더하지 않고 기준만 옮긴다
    o.advance(1.0 + MAX_STEP_M + 2.0, 0.0)
    assert o.distance == pytest.approx(2.0)


def test_cross_track_is_perpendicular_not_waypoint_distance():
    tr = RouteTracker(square(), closed=True)
    # 두 웨이포인트 사이(x 10.25)에 횡 0.3 m — 최근접 점까지는 0.39 m 지만 선분까지는 0.3 m
    idx, cross, done = tr.track(10.25, -0.3)
    assert idx in (20, 21) and cross == pytest.approx(0.3) and done is False


def test_full_lap_completes_once_and_wraps_seam():
    tr = RouteTracker(square(), closed=True, lap_radius_m=5.0)
    path = outside(square(), 0.3)
    laps, crosses = [], []
    for k in range(len(path) + 40):            # 한 바퀴 넘게 — 이음매를 지나 다시 시작점 근처
        _, cross, done = tr.track(*path[k % len(path)])
        crosses.append(cross)
        if done:
            laps.append(k)
    assert laps == [len(path)]                 # 시작점으로 돌아온 표본에서 딱 한 번
    assert tr.laps_done == 1 and tr.progress_laps == pytest.approx(1.05, abs=0.01)
    assert max(c for c in crosses[5:] if c) <= 0.3 * math.sqrt(2) + 1e-6   # 코너는 대각선 0.42


def test_reverse_driving_counts_negative_and_never_completes():
    tr = RouteTracker(square(), closed=True)
    path = list(reversed(square()))
    for p in path + path[:10]:
        _, _, done = tr.track(*p)
        assert done is False
    assert tr.progress_laps < -0.9 and tr.laps_done == 0


def test_far_jump_triggers_global_research():
    tr = RouteTracker(square(), closed=True)
    tr.track(0.0, 0.0)
    idx, cross, _ = tr.track(100.0, 60.0)      # 창(-50~+250 점 = 125 m) 밖으로 점프
    assert idx == 200 + 120 and cross == pytest.approx(0.0)
    assert math.hypot(100.0 - 0.0, 60.0 - 0.0) > RESEARCH_M


def test_open_route_has_no_lap_and_no_seam():
    tr = RouteTracker(square(closed=False), closed=False)
    idx, cross, done = tr.track(0.0, 100.0)      # 끝점
    assert idx == tr.n - 1 and cross == pytest.approx(0.0) and done is False
    # 끝점 너머 — 순환이면 시작점으로 이어지는 선분이 있지만 단방향은 끝점까지의 거리다
    _, cross, _ = tr.track(0.0, 105.0)
    assert cross == pytest.approx(5.0)
