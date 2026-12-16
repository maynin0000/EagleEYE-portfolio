"""추종 대상 — 경로 앞 추종 범위(갭 · 옆 거리 · 방향 · 순환 경로) · 번호 다시 잇기."""

import math

from eagleeye_decision.target import TargetConfig, TargetKeeper, TrackState, follow_view

SPACING = 0.5
LINE = [(k * SPACING, 0.0) for k in range(801)]              # x 0~400 m 직선 경로
CFG = TargetConfig()


def view(x, y, vx, vy=0.0, ego=20):
    return follow_view(LINE, False, SPACING, ego, x, y, vx, vy, CFG)


def test_target_ahead_on_route_is_followable():
    v = view(50.0, 0.5, 10.0)
    assert math.isclose(v.gap, 80 * SPACING - CFG.ego_front_m)
    assert math.isclose(v.offset, 0.5) and math.isclose(v.along_speed, 10.0)


def test_behind_far_off_route_or_opposite_is_not_followable():
    assert view(12.0, 0.0, 10.0) is None                    # 앞범퍼보다 뒤
    assert view(100.0, 0.0, 10.0) is None                   # 80 m 넘게 앞
    assert view(50.0, 6.0, 10.0) is None                    # 경로에서 5 m 넘게
    assert view(50.0, 0.0, -10.0) is None                   # 마주 온다
    assert view(50.0, 0.0, 1.0, 1.5) is not None            # 느리면 방향을 보지 않는다


def test_closed_route_counts_gap_across_the_seam():
    loop = [(k * SPACING, 0.0) for k in range(200)]
    v = follow_view(loop, True, SPACING, 190, 10.0, 0.0, 10.0, 0.0, CFG)
    assert math.isclose(v.gap, 30 * SPACING - CFG.ego_front_m)


def test_keeper_reattaches_new_number_near_predicted_position():
    k = TargetKeeper(CFG)
    k.start(5, TrackState(50.0, 0.0, 10.0, 0.0), 0.0)
    assert k.update(0.1, {5: TrackState(51.0, 0.0, 10.0, 0.0)}) is None
    tracks = {9: TrackState(53.2, 0.4, 0.0, 0.0), 4: TrackState(53.0, 3.6, 10.0, 0.0)}
    assert k.update(0.3, tracks) is None                    # 빠진 지 0.2 s — 유예(reattach_after_sec) 안이라 기다린다
    # 0.6 s 뒤 — 움직이는 후보(#4)는 진행 방향이 어긋나 걸러지고, 남은 것이 갓 잡혀 속도 0 인 #9 뿐이라 잇는다.
    # 움직이는 후보가 있으면 그쪽이 이긴다(test_keeper_prefers_a_moving_candidate).
    assert k.update(0.7, tracks) == (5, 9)
    assert k.target == 9 and k.update(0.8, {9: TrackState(54.0, 0.4, 10.0, 0.0)}) is None


def test_keeper_ignores_opposite_far_or_late_tracks():
    """거부 기준은 셋이다 — 마주 오는 것 · 창 밖 · 너무 늦은 것.

    창과 시간 한도는 S15P21A205-204 에서 넓어졌다(3 m 고정 · 1 s → 시간 비례 · 2 s).
    여기 수치는 그 기준으로 다시 잡은 것이다.
    """
    k = TargetKeeper(CFG)
    k.start(5, TrackState(50.0, 0.0, 10.0, 0.0), 0.0)
    assert k.update(0.2, {6: TrackState(52.0, 0.0, -10.0, 0.0)}) is None     # 마주 온다
    # 0.4 s 예측은 54 m, 창은 3 + 3×0.4 = 4.2 m. 62 m 는 8 m 밖이라 거부한다
    assert k.update(0.4, {7: TrackState(62.0, 0.0, 10.0, 0.0)}) is None
    assert k.update(2.1, {8: TrackState(71.0, 0.0, 10.0, 0.0)}) is None      # 2 s 넘게 못 봤다
    assert k.target == 5
    k.clear()
    assert k.update(2.2, {5: TrackState(72.0, 0.0, 10.0, 0.0)}) is None and k.target == 0


def test_risky_track_gets_a_wider_window():
    """**이상주행일수록 추종 범위에서 빠지던 것을 막는다.**

    사행하는 차는 옆으로 밀려 나가고 속도 벡터가 경로 방향에서 크게 틀어지는데, 그게 바로
    「따라갈 수 없다」 판정에 걸린다 — 2026-09-25 KIAPI 실측에서 룰이 위험도를 100(최대)까지
    올린 트랙이 `추종범위 밖` 으로 후보에서 빠져 관찰이 한 번도 안 열렸다.
    """
    cfg = TargetConfig()
    pts = [(i * 0.5, 0.0) for i in range(400)]

    # 옆으로 6.5 m — 보통은 밖(5 m), 위험하면 안(8 m)
    assert follow_view(pts, False, 0.5, 20, 40.0, 6.5, 10.0, 0.0, cfg) is None
    assert follow_view(pts, False, 0.5, 20, 40.0, 6.5, 10.0, 0.0, cfg, relaxed=True) is not None

    # 진행 방향 60° 틀어짐 — 보통은 밖(45°), 위험하면 안(90°)
    import math as _m
    vx, vy = 10.0 * _m.cos(_m.radians(60)), 10.0 * _m.sin(_m.radians(60))
    assert follow_view(pts, False, 0.5, 20, 40.0, 1.0, vx, vy, cfg) is None
    assert follow_view(pts, False, 0.5, 20, 40.0, 1.0, vx, vy, cfg, relaxed=True) is not None


def test_relaxing_does_not_touch_distance_or_direction_of_travel():
    """앞 거리와 갭은 그대로다 — SAFE 판정의 근거라 건드리면 안 된다. 뒤로 가는 것도 안 본다."""
    cfg = TargetConfig()
    pts = [(i * 0.5, 0.0) for i in range(400)]
    # 앞 거리 밖(범위 80 m) — 완화해도 안 잡힌다
    assert follow_view(pts, False, 0.5, 0, 190.0, 0.0, 10.0, 0.0, cfg, relaxed=True) is None
    # 자차 뒤 — 완화해도 안 잡힌다
    assert follow_view(pts, False, 0.5, 100, 10.0, 0.0, 10.0, 0.0, cfg, relaxed=True) is None
    # 반대 방향(180°) — 90° 를 넘으므로 완화해도 안 잡힌다
    assert follow_view(pts, False, 0.5, 20, 40.0, 1.0, -10.0, 0.0, cfg, relaxed=True) is None


def test_risky_track_beside_or_just_behind_is_still_a_candidate():
    """**지나쳤다고 놓으면 다시는 못 잡는다.**

    의심 차량이 우리 차로를 비키면 자차가 가속해 그냥 지나쳐 버린다 — 2026-09-25 실측에서
    위험도 34 인 트랙이 `앞 -1 m · 옆 +1.5 m · 방향차 -21°` 였다. 옆 거리도 방향도 멀쩡한데
    「앞」이 아니라 후보에서 빠졌다.
    """
    cfg = TargetConfig()
    pts = [(i * 0.5, 0.0) for i in range(400)]
    # 자차(ego_index 20 → 10 m)보다 살짝 뒤 — 보통은 밖, 위험하면 안
    assert follow_view(pts, False, 0.5, 20, 8.0, 1.0, 10.0, 0.0, cfg) is None
    v = follow_view(pts, False, 0.5, 20, 8.0, 1.0, 10.0, 0.0, cfg, relaxed=True)
    assert v is not None and v.gap < 0.0

    # 너무 뒤(risky_back_gap_m 15 m 밖)는 완화해도 안 잡는다
    assert follow_view(pts, False, 0.5, 60, 8.0, 1.0, 10.0, 0.0, cfg, relaxed=True) is None
