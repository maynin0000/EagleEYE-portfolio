"""FollowController — 갭 제어 · SAFE-02 · SAFE-03 · 대상 소실 (S15P21A205-98).

차량은 1차 지연(시정수 1 s) · 가감속 한계로 흉내 낸다. 실제 속도 PID 보다 낙관적이라
수치 기준은 로직 확인용이고, 실차 기준은 시뮬 시험에서 본다.
"""

import math

import pytest

from eagleeye_control.driving.follow import FollowConfig, FollowController, along_speed, path_gap, project

DT = 1.0 / 30.0
ROAD = 11.1                             # 40 km/h


def drive(ctrl, lead_speed, gap0, ego_v0, seconds, accel=3.0, decel=6.0, tau=1.0):
    """자차 · 앞차를 한 줄 위에서 굴린다. (최소 갭, 위반 최대 지속 s, 마지막 갭, 마지막 자차 속도)."""
    t, gap, ego_v = 0.0, gap0, ego_v0
    min_gap, worst_violation = math.inf, 0.0
    for _ in range(int(seconds / DT)):
        lead_v = lead_speed(t)
        cmd = ctrl.update(t, 7, ego_v, gap=gap, target_v=lead_v)
        target = min(cmd.speed_cap_mps, ROAD)
        dv = (target - ego_v) * DT / tau
        dv = max(-decel * DT, min(accel * DT, dv))
        ego_v = max(0.0, ego_v + dv)
        gap += (lead_v - ego_v) * DT
        t += DT
        min_gap = min(min_gap, gap)
        worst_violation = max(worst_violation, cmd.violation_sec)
    return min_gap, worst_violation, gap, ego_v


def test_settles_behind_steady_lead_without_violation():
    ctrl = FollowController()
    min_gap, worst, gap, ego_v = drive(ctrl, lambda t: 8.0, gap0=60.0, ego_v0=8.0, seconds=120)
    assert worst == 0.0
    assert min_gap >= 8.0                       # 순찰 SAFE-02 문턱
    # 순찰 목표는 max(min_gap 15, THW 1.2 × 8 m/s) = 15 m. 범위(±2 m) 안에 들면 손을 뗀다
    assert abs(gap - 15.0) <= 2.5 and abs(ego_v - 8.0) < 0.2


def test_far_target_is_approached_at_most_margin_faster():
    """순찰 접근 여유는 +3.0 m/s (2026-09-23 · 명세 +1.0 으로는 40~55 m 에서 15 m 까지 25~40 s)."""
    cmd = FollowController().update(0.0, 7, ego_v=8.0, gap=100.0, target_v=8.0)
    assert cmd.speed_cap_mps == pytest.approx(11.0)


# ── 추격 여유 속도 (S15P21A205-164) ─────────────────────────


def test_tracking_closes_a_long_gap_faster_than_observing():
    """관찰은 +3 m/s 로 천천히, 추적은 chase_margin_mps 로 좁힌다."""
    ctrl = FollowController()
    watch = ctrl.update(0.0, 7, ego_v=8.0, gap=100.0, target_v=8.0)
    chase = ctrl.update(0.0, 7, ego_v=8.0, gap=100.0, target_v=8.0, chasing=True)
    assert watch.speed_cap_mps == pytest.approx(11.0)
    assert chase.speed_cap_mps == pytest.approx(12.0)


def test_chase_margin_does_not_override_the_gap_error_near_the_target_gap():
    """목표 갭 부근에서는 갭 오차 항이 그대로 깎는다 — 붙는 구간이 거칠어지면 안 된다."""
    ctrl = FollowController()
    # 추적 목표 갭은 max(5, 0.45 × 0) = 5 m. 거기서 5 m 더 벌어져 있으면 0.3 × 5 = +1.5 m/s —
    # 추격 여유(+8)보다 작으므로 이 값이 이긴다
    chase = ctrl.update(0.0, 7, ego_v=0.0, gap=10.0, target_v=8.0, chasing=True)
    assert chase.speed_cap_mps == pytest.approx(9.5)


def test_chase_still_obeys_safe02_and_no_overtaking():
    ctrl = FollowController()
    # SAFE-02(추적) — 갭이 2 m 아래면 추격이어도 대상보다 느리게 잡는다(상한 v_target − 2.0).
    close = ctrl.update(0.0, 7, ego_v=8.0, gap=1.5, target_v=8.0, chasing=True)
    assert close.speed_cap_mps <= 6.0 + 1e-9
    # SAFE-03 — 대상이 앞에 없으면 앞지르지 않게 대상보다 느리게 — **서지는 않는다**
    beside = ctrl.update(1.0, 7, ego_v=8.0, gap=-1.0, target_v=8.0, chasing=True)
    assert 0.0 < beside.speed_cap_mps <= 6.0 + 1e-9


def test_chase_margin_is_a_parameter():
    ctrl = FollowController(FollowConfig(chase_margin_mps=8.0))
    cmd = ctrl.update(0.0, 7, ego_v=8.0, gap=200.0, target_v=8.0, chasing=True)
    assert cmd.speed_cap_mps == pytest.approx(16.0)


def test_lead_hard_brake_never_closes_to_stop_gap():
    ctrl = FollowController()

    def lead(t):                         # 10 m/s 로 가다 30 s 부터 3 m/s² 로 2 m/s 까지
        return 10.0 if t < 30.0 else max(2.0, 10.0 - 3.0 * (t - 30.0))

    min_gap, worst, _, _ = drive(ctrl, lead, gap0=30.0, ego_v0=10.0, seconds=60)
    assert min_gap > ctrl.cfg.stop_gap_m        # 순찰 정지 갭 4 m
    assert worst < 3.0                   # SAFE-02 ABORT(3 s 연속) 전에 회복한다


def test_violation_caps_below_target_speed_and_counts_time():
    ctrl = FollowController()
    # 순찰 SAFE-02 는 8 m · THW 0.8 s — 갭 6 m 면 위반이다(예전 20 m 는 이제 정상)
    ctrl.update(10.0, 7, ego_v=8.0, gap=6.0, target_v=8.0)
    cmd = ctrl.update(11.0, 7, ego_v=8.0, gap=6.0, target_v=8.0)
    assert cmd.speed_cap_mps <= 6.0 + 1e-9
    assert cmd.violation_sec == pytest.approx(1.0)
    ok = ctrl.update(12.0, 7, ego_v=8.0, gap=40.0, target_v=8.0)
    assert ok.violation_sec == 0.0


def test_low_time_headway_is_a_violation_even_with_long_gap():
    # 순찰 SAFE-02 는 8 m · THW 0.8 s. 갭 15 m 는 넉넉해 보여도 20 m/s 에서 THW 0.75 s 라 위반이다
    cmd = FollowController().update(0.0, 7, ego_v=20.0, gap=15.0, target_v=20.0)
    assert cmd.speed_cap_mps <= 18.0 + 1e-9


@pytest.mark.parametrize('gap, note', [(-1.0, '옆 · 뒤'), (0.0, '옆 · 뒤'), (3.0, '너무 가깝다')])
def test_target_beside_behind_or_touching_falls_back_without_stopping(gap, note):
    """**SAFE-03 은 앞지르지 말라는 것이지 서라는 것이 아니다.**

    2026-09-25 KIAPI 실측 — 대상이 칼치기해 옆 차로에 나란히 오자 상한 0 으로 도로 한가운데 섰다
    (`추종 갭 -2.9 m · 상한 0.0 · brk 1.00`). 대상 속도보다 조금 늦게 가면 저절로 뒤로 붙는다.
    """
    cmd = FollowController().update(0.0, 7, ego_v=5.0, gap=gap, target_v=8.0)
    assert note in cmd.note
    assert 0.0 < cmd.speed_cap_mps <= 8.0 - 2.0 + 1e-9, '대상보다 느려야 하고, 서면 안 된다'


def test_a_stopped_target_still_brings_the_car_to_a_stop():
    """대상이 서면 같이 선다 — 늦추는 기준이 대상 속도라 저절로 0 이 된다."""
    cmd = FollowController().update(0.0, 7, ego_v=5.0, gap=1.0, target_v=0.0, chasing=True)
    assert cmd.speed_cap_mps == 0.0


def test_lost_target_keeps_last_command_briefly_then_gives_up():
    ctrl = FollowController()
    first = ctrl.update(0.0, 7, ego_v=8.0, gap=40.0, target_v=8.0)
    brief = ctrl.update(0.3, 7, ego_v=8.0)
    assert brief.speed_cap_mps == first.speed_cap_mps and '안 보임' in brief.note
    assert ctrl.update(1.4, 7, ego_v=8.0) is not None             # lost_sec 1.5 안 — 직전 상한을 든다
    assert ctrl.update(1.6, 7, ego_v=8.0) is None


def test_unseen_target_from_the_start_is_lost():
    assert FollowController().update(0.0, 7, ego_v=0.0) is None


def test_new_target_resets_violation_timer():
    ctrl = FollowController()
    ctrl.update(0.0, 7, ego_v=8.0, gap=20.0, target_v=8.0)
    ctrl.update(2.0, 7, ego_v=8.0, gap=20.0, target_v=8.0)
    cmd = ctrl.update(2.1, 8, ego_v=8.0, gap=20.0, target_v=8.0)
    assert cmd.violation_sec == 0.0


def test_zero_target_id_means_no_target():
    assert FollowController().update(0.0, 0, ego_v=8.0, gap=40.0, target_v=8.0) is None


def test_decision_desired_gap_and_speed_are_respected():
    ctrl = FollowController()
    cmd = ctrl.update(0.0, 7, ego_v=5.0, gap=35.0, target_v=8.0, desired_gap=40.0, desired_speed=5.0)
    assert cmd.gap_desired_m == 40.0
    assert cmd.speed_cap_mps <= 5.0


def test_gap_desired_grows_with_speed():
    """순찰 목표는 max(15 m, THW 1.2 × v) — 20 m/s(72 km/h)면 24 m 로 저절로 넓어진다."""
    cmd = FollowController(FollowConfig()).update(0.0, 7, ego_v=20.0, gap=60.0, target_v=20.0)
    assert cmd.gap_desired_m == pytest.approx(24.0)
    slow = FollowController(FollowConfig()).update(0.0, 7, ego_v=5.0, gap=60.0, target_v=5.0)
    assert slow.gap_desired_m == pytest.approx(15.0)        # 느리면 하한이 이긴다


def test_path_gap_wraps_on_closed_loop_only():
    assert path_gap(95.0, 5.0, 100.0, closed=True) == pytest.approx(10.0)
    assert path_gap(5.0, 95.0, 100.0, closed=True) == pytest.approx(-10.0)
    assert path_gap(95.0, 5.0, 100.0, closed=False) == pytest.approx(-90.0)


def test_along_speed_is_the_path_direction_component():
    points = [(i * 0.5, 0.0) for i in range(10)]
    assert along_speed(points, 3, 3.0, 4.0, closed=False) == pytest.approx(3.0)
    assert along_speed(points, 3, -2.0, 0.0, closed=False) == pytest.approx(-2.0)
    assert along_speed(points, 9, 1.0, 0.0, closed=False) == pytest.approx(1.0)   # 끝점


def test_project_returns_waypoint_distance_and_offset():
    points = [(i * 0.5, 0.0) for i in range(100)]
    idx, s, offset = project(points, 10.1, 0.8, hint=0, closed=False, spacing=0.5)
    assert idx == 20 and s == pytest.approx(10.0) and offset == pytest.approx(math.hypot(0.1, 0.8))


@pytest.mark.parametrize('thw, expected', [(2.5, 50.0), (1.0, 20.0), (0.5, 16.0)])      # 하한은 SAFE-02 0.8 s
def test_given_thw_sets_the_desired_gap_with_the_safe02_floor(thw, expected):
    """부르는 쪽이 THW 를 주면 그것을 쓰되, 순찰 SAFE-02 하한(0.8 s)보다 짧게는 안 내려간다.

    2026-09-22 부터 제어 노드는 THW 를 넘기지 않는다 — 차간은 모드가 정한다. 이 경로는 판단이
    FollowTarget 으로 차간을 지시할 때를 위해 남아 있다.
    """
    cmd = FollowController().update(0.0, 7, ego_v=20.0, gap=60.0, target_v=20.0, thw_sec=thw)
    assert cmd.gap_desired_m == pytest.approx(expected)


def test_loss_beyond_lost_sec_returns_none_but_keeps_the_last_command():
    """소실이 lost_sec 안이면 직전 명령을 그대로, 넘으면 None 이다.

    None 을 받은 제어 노드는 **자기가 들고 있던 마지막 상한**으로 달린다 — 상한을 놓아 버리면
    순찰 최고 속도로 가속해 대상을 지나친다(2026-09-22 KIAPI 실측: 22.2 m/s 로 가속해 대상이
    31 m 뒤로 갔고, 뒤는 인지가 못 봐 그대로 소실됐다). 여기 last 는 대상 번호가 바뀌면
    reset 이 지우므로 노드가 따로 든다.
    """
    ctrl = FollowController(FollowConfig(lost_sec=1.5))
    first = ctrl.update(0.0, 7, ego_v=12.0, gap=40.0, target_v=11.0)
    assert first is not None
    assert ctrl.update(1.4, 7, ego_v=12.0) is not None          # 창 안 — 직전 명령을 그대로
    assert ctrl.update(3.0, 7, ego_v=12.0) is None              # 창 밖
    assert ctrl.last.speed_cap_mps == first.speed_cap_mps       # 그래도 상한은 남아 있다


def test_target_behind_is_safe03_not_a_safe02_violation():
    """대상이 자차 뒤에 있으면(갭 음수) SAFE-03 이 받는다 — SAFE-02 위반으로 세지 않는다.

    2026-09-22 KIAPI 실측에서 자차가 대상을 지나쳤다. 음수 갭을 위반으로 세면 상태 줄에 엉뚱한
    'SAFE-02 위반 N s' 가 쌓인다.
    """
    ctrl = FollowController()
    cmd = ctrl.update(0.0, 7, ego_v=10.0, gap=-28.0, target_v=8.0)
    assert cmd.speed_cap_mps <= 6.0 + 1e-9
    assert '옆 · 뒤' in cmd.note
    assert cmd.violation_sec == 0.0


# ── 갭을 범위로 잡는다 (2026-09-22) ───────────────────────────


def test_gap_is_held_as_a_band_after_settling():
    """목표에 닿으면 손을 뗀다 — 범위(±band) 안에서는 앞차 속도만 따라가고, 벗어나면 다시 목표까지 좁힌다."""
    ctrl = FollowController(FollowConfig(min_gap_m=5.0, gap_band_m=2.0, gap_settle_m=0.5, thw_sec=0.45,
                                         safe_gap_m=2.0, safe_thw_sec=0.2, stop_gap_m=2.0))
    v = 11.0                                                        # 40 km/h
    # 멀리서 온다 — 범위 위쪽(7 m)에서 멈추지 않고 목표(5 m)까지 좁힌다
    assert ctrl.update(0.0, 7, ego_v=v, gap=6.5, target_v=v, chasing=True).speed_cap_mps > v
    # 목표 ± 0.5 m 에 들면 손을 뗀다
    assert ctrl.update(0.1, 7, ego_v=v, gap=5.2, target_v=v, chasing=True).speed_cap_mps == pytest.approx(v)
    # 범위 안에서 흔들리는 동안은 그대로 앞차 속도
    assert ctrl.update(0.2, 7, ego_v=v, gap=6.8, target_v=v, chasing=True).speed_cap_mps == pytest.approx(v)
    assert ctrl.update(0.3, 7, ego_v=v, gap=3.4, target_v=v, chasing=True).speed_cap_mps == pytest.approx(v)
    # 범위를 벗어나면(7.5 m) 다시 좁힌다
    assert ctrl.update(0.4, 7, ego_v=v, gap=7.5, target_v=v, chasing=True).speed_cap_mps > v
    # 너무 붙으면(2.5 m) 벌린다
    assert ctrl.update(0.5, 7, ego_v=v, gap=2.5, target_v=v, chasing=True).speed_cap_mps < v


def test_cap_drops_no_faster_than_cap_decel():
    """상한이 뚝 떨어지면 브레이크가 된다 — 관찰 진입(앞차+1) · 대상 번호 교체(속도 0)에서 실측 brk 0.92.
    내려갈 때는 cap_decel_mps2 로 기울이고, 올라갈 때는 그대로 따른다. SAFE-02 · 정지 갭은 예외."""
    ctrl = FollowController(FollowConfig(cap_decel_mps2=2.0))
    # 멀리서 추적 중 — 상한 앞차 8 + 4 = 12 m/s
    first = ctrl.update(0.0, 7, ego_v=12.0, gap=100.0, target_v=8.0, chasing=True)
    assert first.speed_cap_mps == pytest.approx(12.0)
    # 같은 번호가 잠깐 속도 0 으로 온다 → 순진하게는 0 + 4 = 4 m/s. 0.5 s 뒤라 12 − 2×0.5 = 11 까지만 내린다
    second = ctrl.update(0.5, 7, ego_v=12.0, gap=100.0, target_v=0.0, chasing=True)
    assert second.speed_cap_mps == pytest.approx(11.0)
    # 올라갈 때는 그대로
    third = ctrl.update(0.6, 7, ego_v=12.0, gap=100.0, target_v=8.0, chasing=True)
    assert third.speed_cap_mps == pytest.approx(12.0)
    # 정지 갭 안이면 기울기 제한 없이 곧바로 대상보다 느리게 — 0 으로 박지는 않는다
    assert ctrl.update(0.7, 7, ego_v=12.0, gap=1.0, target_v=8.0, chasing=True).speed_cap_mps == pytest.approx(6.0)


def test_first_follow_tick_starts_the_cap_from_ego_speed():
    """75 km/h 로 달리다 관찰에 들어가며 상한이 '앞차 + 1' 로 한 번에 떨어지면 브레이크 1.0 이다 — 자차 속도에서
    cap_decel_mps2 로 내려간다."""
    ctrl = FollowController(FollowConfig(cap_decel_mps2=2.0))
    first = ctrl.update(0.0, 7, ego_v=20.0, gap=60.0, target_v=10.0)          # 관찰: 앞차 + 1 = 11
    assert first.speed_cap_mps == pytest.approx(20.0, abs=0.01)             # 첫 틱은 자차 속도
    later = ctrl.update(1.0, 7, ego_v=19.0, gap=55.0, target_v=10.0)
    assert later.speed_cap_mps == pytest.approx(18.0, abs=0.01)             # 1 s 뒤 2 m/s 만 내려감


# ── 참값 대상에 붙는 속도 (approach · S15P21A205-238) ─────────
from eagleeye_control.driving.follow import approach_speed  # noqa: E402


def test_approach_speed_matches_the_target_at_the_desired_gap():
    assert abs(approach_speed(4.0, 4.0, 10.0, 0.0, 2.0) - 10.0) < 1e-9       # 목표 차간 — 앞차 속도
    assert abs(approach_speed(12.0, 4.0, 10.0, 0.0, 2.0) - (100 + 32) ** 0.5) < 1e-9
    assert approach_speed(3.0, 4.0, 10.0, 0.0, 2.0) < 10.0                    # 너무 가깝다 — 벌린다
    assert approach_speed(1.0, 4.0, 0.0, 0.0, 2.0) == 0.0                     # 선 앞차 뒤 목표보다 가깝다


def test_approach_speed_drops_when_the_target_brakes_hard():
    """SUSPECT 가 신호 앞에서 −6 m/s² 로 서면 그 정지 거리만큼만 믿는다."""
    cruising = approach_speed(8.0, 4.0, 10.0, 0.0, 2.0)
    braking = approach_speed(8.0, 4.0, 10.0, -6.0, 2.0)
    assert braking < cruising and abs(braking - (2 * 2 * 4 + 100 / 3) ** 0.5) < 1e-9


def test_approach_caps_the_chase_start_instead_of_full_throttle():
    """sc_test6 추적 시작 — 차간 13.6 m · 앞차 12.2 m/s · 자차 8.4 m/s 에서 상한 17.1 m/s 로 풀 스로틀이었다."""
    ctl = FollowController(FollowConfig(chase_min_gap_m=4.0, chase_thw_sec=0.3, chase_margin_mps=8.0, gap_gain=0.5))
    plain = ctl.update(0.0, 1, 8.4, gap=13.6, target_v=12.2, chasing=True)
    ctl = FollowController(FollowConfig(chase_min_gap_m=4.0, chase_thw_sec=0.3, chase_margin_mps=8.0, gap_gain=0.5))
    capped = ctl.update(0.0, 1, 8.4, gap=13.6, target_v=12.2, chasing=True, approach=(0.0, 2.0, 2.5))
    assert plain.speed_cap_mps > 16.0
    assert abs(capped.speed_cap_mps - (8.4 + 2.5)) < 1e-6 and '붙는 속도' in capped.note


def test_approach_is_not_held_up_by_the_cap_decel_limit():
    """멀리서 다가오는 동안 상한 하강 제한(cap_decel_mps2)이 앞차 감속을 늦게 따라갔다 — approach 는 그 뒤에 건다."""
    cfg = FollowConfig(chase_min_gap_m=4.0, chase_thw_sec=0.3, chase_margin_mps=8.0, gap_gain=0.5, cap_decel_mps2=2.0)
    ctl = FollowController(cfg)
    ctl.update(0.0, 1, 10.0, gap=12.0, target_v=10.0, chasing=True, approach=(0.0, 2.0, 2.5))
    cmd = ctl.update(0.1, 1, 10.0, gap=11.0, target_v=4.0, chasing=True, approach=(-6.0, 2.0, 2.5))
    assert cmd.speed_cap_mps <= approach_speed(11.0, cmd.gap_desired_m, 4.0, -6.0, 2.0) + 1e-6
