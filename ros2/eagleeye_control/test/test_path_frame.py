"""PathFrame — 맵 위 점 → 경로 기준 (앞뒤, 옆) · 옆으로 민 경로 점 (S15P21A205-129)."""

import math

import pytest

from eagleeye_control.driving.path_frame import PathFrame

SPACING = 0.5


def straight(length=200.0):
    return PathFrame([(i * SPACING, 0.0) for i in range(int(length / SPACING) + 1)], False, SPACING)


def circle(circumference=200.0):
    r = circumference / (2.0 * math.pi)
    n = int(round(circumference / SPACING))
    pts = [(r * math.cos(i * SPACING / r), r * math.sin(i * SPACING / r)) for i in range(n)]
    return PathFrame(pts, True, SPACING), r


def test_project_ahead_and_behind_on_a_straight_path():
    f = straight()
    rel, lateral, heading = f.project(10.3, 2.0, hint=0)
    assert rel == pytest.approx(10.3) and lateral == pytest.approx(2.0) and heading == pytest.approx((1.0, 0.0))
    rel, lateral, _ = f.project(40.0, -3.0, hint=100)                  # 자차 x 50 m · 물체 10 m 뒤 오른쪽
    assert rel == pytest.approx(-10.0) and lateral == pytest.approx(-3.0)


def test_project_outside_the_window_is_none():
    f = straight()
    assert f.project(150.0, 0.0, hint=0, ahead_m=100.0) is None
    assert f.project(-5.0, 0.0, hint=0) is None                        # 단방향 경로 시작 앞


def test_project_wraps_across_the_seam_of_a_closed_path():
    f, r = circle()
    n = len(f.points)
    ang = 3.0 / r                                                      # 이음매 너머 3 m 앞, 바깥쪽 1 m
    rel, lateral, _ = f.project((r + 1.0) * math.cos(ang), (r + 1.0) * math.sin(ang), hint=n - 4)
    assert rel == pytest.approx(5.0, abs=0.05) and lateral == pytest.approx(-1.0, abs=0.01)   # 반시계라 바깥이 오른쪽


def test_shifted_points_move_left_of_travel():
    f = straight()
    assert f.shifted(20, 3.0) == pytest.approx((10.0, 3.0))
    c, r = circle()
    x, y = c.shifted(0, 2.0)                                           # 반시계로 돌면 왼쪽이 안쪽
    assert math.hypot(x, y) == pytest.approx(r - 2.0, abs=1e-3)
    assert c.length == pytest.approx(200.0)


def test_sharp_turns_find_where_a_curve_begins():
    pts = [(k * 0.5, 0.0) for k in range(201)]                                  # 직선 100 m
    pts += [(100.0 + 20.0 * math.cos(-math.pi / 2 + t * 0.5 / 20.0), 20.0 + 20.0 * math.sin(-math.pi / 2 + t * 0.5 / 20.0))
            for t in range(1, 63)]                                              # 반경 20 m 로 90°
    pts += [(120.0, 20.0 + k * 0.5) for k in range(1, 201)]                    # 직선 100 m
    turns = PathFrame(pts, False, SPACING).sharp_turns()
    assert len(turns) == 1 and 84.0 <= turns[0] <= 96.0
    assert straight().sharp_turns() == []
