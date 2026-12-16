"""ChaseLock — 추적 대상을 번호가 아니라 물체로 쥔다.

2026-09-26 KIAPI 실측에서 대상 번호가 #1099 → #1110 → #1116 으로 바뀌는 사이 제어가 대상을 1 s 놓쳤고,
그동안 ACC 가 같은 앞차의 새 번호를 남의 차로 보고 브레이크 1.0 을 냈다(28.6 → 16.5 m/s).
"""

import math

from eagleeye_control.driving.chase_lock import ChaseLock, ChaseLockConfig
from eagleeye_control.driving.lane_occupancy import Track


def car(x, tid, vx=20.0, y=0.0, known=True, source='radar'):
    return Track(x, y, vx, 0.0, tid, source, known)


def drive(lock, t0, t1, x0, tid, decision=None, dt=0.05, vx=20.0):
    """t0 ~ t1 동안 대상 한 대가 vx 로 달리는 트랙을 넣는다 — 마지막 시각을 돌려준다."""
    t = t0
    while t <= t1 + 1e-9:
        lock.update(t, decision or tid, [car(x0 + vx * (t - t0), tid, vx=vx)])
        t += dt
    return t - dt


def test_takes_the_decision_target_and_filters_its_speed():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    est = lock.estimate(end)
    assert est.id == 7
    assert abs(est.x - (50.0 + 20.0 * end)) < 0.5
    assert abs(est.vx - 20.0) < 0.5
    assert lock.serial == 1


def test_a_new_number_at_the_predicted_spot_is_the_same_car():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    serial = lock.serial
    # 판단은 아직 7 을 쥐고 있는데 인지는 같은 차를 11 로 낸다
    t = end + 0.05
    got = lock.update(t, 7, [car(50.0 + 20.0 * t, 11)])
    assert got is not None and got.id == 11
    assert lock.relinks == 1
    # 판단이 뒤늦게 11 로 바꿔도 같은 차다 — 추종을 다시 시작하지 않는다
    t += 0.05
    lock.update(t, 11, [car(50.0 + 20.0 * t, 11)])
    assert lock.serial == serial
    assert lock.estimate(t).id == 11


def test_keeps_its_car_when_the_decision_jumps_to_a_lagging_duplicate():
    """판단이 같은 차의 중복 번호(#134)로 갈아탔는데 그 번호가 처진다 — 우리가 쥔 차를 계속 쫓는다(2026-09-26)."""
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 132)
    serial = lock.serial
    t = end
    for k in range(10):
        t += 0.05
        x = 50.0 + 20.0 * t
        lagging = 50.0 + 20.0 * end + 12.0 * (t - end) - 1.0      # 중복 번호는 점점 처진다
        lock.update(t, 134, [car(x, 132), car(lagging, 134, vx=12.0)])
    assert lock.serial == serial
    assert lock.estimate(t).id == 132
    assert abs(lock.estimate(t).x - (50.0 + 20.0 * t)) < 0.6


def test_relinks_to_the_real_car_when_its_number_goes_astray():
    """쥔 번호가 엉뚱한 자리로 튀고 진짜 차는 새 번호로 나온다 — 튄 번호가 아니라 새 번호로 잇는다."""
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    t = end + 0.05
    got = lock.update(t, 7, [car(50.0 + 20.0 * t - 9.0, 7, vx=15.0), car(50.0 + 20.0 * t, 21)])
    assert got.id == 21
    assert lock.rejected == 0


def test_a_far_new_decision_target_is_a_different_car():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    serial = lock.serial
    t = end + 0.05
    lock.update(t, 30, [car(50.0 + 20.0 * t, 7), car(150.0, 30)])
    assert lock.serial == serial + 1
    assert lock.estimate(t).id == 30


def test_a_single_jump_is_rejected_and_a_lasting_one_is_taken():
    lock = ChaseLock(ChaseLockConfig(jump_confirm=3))
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    t = end + 0.05
    # 늦게 온 LiDAR 자리로 한 번 8 m 뒤로 튄다 — 받지 않는다
    lock.update(t, 7, [car(50.0 + 20.0 * t - 8.0, 7)])
    assert abs(lock.center(t)[0] - (50.0 + 20.0 * t)) < 0.6
    assert lock.rejected == 1
    # 같은 자리가 이어지면 정말 거기 있는 것이다
    for _ in range(3):
        t += 0.05
        lock.update(t, 7, [car(50.0 + 20.0 * t - 8.0, 7)])
    assert abs(lock.center(t)[0] - (50.0 + 20.0 * t - 8.0)) < 0.6


def test_does_not_hop_to_a_parked_object_when_the_car_is_lost():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    t = end + 0.3
    parked = car(50.0 + 20.0 * t + 1.0, 44, vx=0.0)
    assert lock.update(t, 7, [parked]) is None
    assert lock.bound_id == 7


def test_does_not_hop_to_a_slower_car_it_is_passing():
    """대상이 옆 차로의 느린 차(40 km/h)를 지나치는 순간 번호가 끊겨도 그 차로 갈아타지 않는다."""
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7, vx=19.4)
    t = end + 0.1
    slow = car(50.0 + 19.4 * t, 88, vx=11.0, y=3.8)
    assert lock.update(t, 7, [slow]) is None
    assert lock.bound_id == 7


def test_keeps_predicting_for_a_while_then_lets_go():
    cfg = ChaseLockConfig(estimate_sec=1.0, hold_sec=2.0)
    lock = ChaseLock(cfg)
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    assert lock.estimate(end + 0.8) is not None
    assert abs(lock.estimate(end + 0.8).x - (50.0 + 20.0 * (end + 0.8))) < 0.6
    assert lock.estimate(end + 1.2) is None
    assert lock.center(end + 1.5) is not None
    assert lock.center(end + 2.5) is None


def test_near_ids_cover_the_duplicate_of_the_same_car():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    x = 50.0 + 20.0 * end
    tracks = [car(x, 7), car(x - 2.5, 233, source='lidar'), car(x + 30.0, 9)]
    assert lock.near_ids(tracks, end) == {7, 233}


def test_clears_when_the_decision_lets_go():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    assert lock.update(end + 0.05, 0, [car(80.0, 7)]) is None
    assert lock.estimate(end + 0.05) is None
    assert lock.near_ids([], end + 0.05) == set()


# ── 시연 — SUSPECT 참값 위치로 확인 (anchor) ──────────────
from eagleeye_common.suspect_fix import Fix  # noqa: E402


def fix_at(x, y=0.0, vx=20.0):
    return Fix(x, y, vx, 0.0, None), 0.0


def test_anchor_keeps_the_target_at_the_suspect_spot():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    t = end + 0.05
    x = 50.0 + 20.0 * t
    got = lock.update(t, 7, [car(x, 7)], anchor=fix_at(x + 1.0))
    assert got.id == 7 and lock.anchor_moves == 0


def test_anchor_moves_off_a_parallel_car_onto_the_suspect():
    """판단 · 예측이 옆 차로(3.6 m)의 차를 쥐고 있어도 SUSPECT 자리의 트랙으로 옮긴다(2026-09-27 상암 #147 · #210)."""
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 210, vx=20.0)             # 나란히 달리는 차를 쥐고 있었다
    serial = lock.serial
    t = end + 0.05
    x = 50.0 + 20.0 * t
    suspect = car(x + 12.0, 147, y=0.0)
    parallel = car(x, 210, y=0.0)
    got = lock.update(t, 210, [parallel, suspect], anchor=fix_at(x + 12.5))
    assert got.id == 147 and lock.anchor_moves == 1
    assert lock.serial == serial + 1                            # 다른 차로 바뀌었다 — 추종이 새로 잡는다
    assert abs(lock.estimate(t).x - (x + 12.0)) < 0.5          # 옛 차 자리를 붙들지 않는다


def test_anchor_rejects_the_next_lane():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    t = end + 0.05
    x = 50.0 + 20.0 * t
    # 인지가 SUSPECT 를 놓쳤고 3.6 m 옆 차로에 차가 있다 — 받지 않고 못 본 것으로 둔다.
    got = lock.update(t, 7, [car(x, 9, y=3.6)], anchor=fix_at(x))
    assert got is None and lock.anchor_misses == 1


def test_without_anchor_nothing_changes():
    lock = ChaseLock()
    end = drive(lock, 0.0, 1.0, 50.0, 7)
    t = end + 0.05
    got = lock.update(t, 7, [car(50.0 + 20.0 * t, 7)])
    assert got.id == 7 and lock.anchor_moves == lock.anchor_misses == 0


# ── 참값 대상 (suspect_fix.TRUTH_ID · S15P21A205-238) ────────
from eagleeye_common import suspect_fix  # noqa: E402
from eagleeye_control.driving.chase_lock import truth_brake  # noqa: E402

TRUTH = suspect_fix.TRUTH_ID


def truth_lock(x=100.0, vx=10.0, dt=0.0):
    """참값 SUSPECT 가 x 에서 vx 로 달린다(보낸 뒤 dt 초). 판단 대상은 TRUTH_ID."""
    lock = ChaseLock()
    state = {'anchor': (suspect_fix.Fix(x, 0.0, vx, 0.0, None), dt)}
    lock.truth_source = lambda: state['anchor']
    return lock, state


def test_truth_target_follows_the_truth_without_any_track():
    """인지 트랙이 하나도 없어도 참값 자리를 대상으로 준다 — 지금 시각으로 민 자리."""
    lock, _ = truth_lock(x=100.0, vx=10.0, dt=0.2)
    got = lock.update(0.0, TRUTH, [])
    assert got is not None and got.id == TRUTH and got.source == suspect_fix.TRUTH_SOURCE
    est = lock.estimate(5.0)                       # 트랙이 안 와도 이어진다
    assert est is not None and abs(est.x - 102.0) < 1e-6 and lock.velocity_known and lock.truth


def test_truth_target_ignores_a_parallel_car():
    """옆 차로 차가 가깝게 있어도 대상은 참값이다 — 인지 트랙으로 옮겨 가지 않는다."""
    lock, _ = truth_lock(x=100.0)
    lock.update(0.0, TRUTH, [])
    got = lock.update(0.05, TRUTH, [car(100.5, 210, vx=10.0, y=3.6), car(101.0, 147, vx=10.0, y=0.2)])
    assert got.id == TRUTH and lock.estimate(0.05).y == 0.0


def test_truth_target_is_lost_when_the_truth_stops():
    lock, state = truth_lock()
    lock.update(0.0, TRUTH, [])
    state['anchor'] = None                         # FixHolder 가 늙은 참값을 None 으로 준다
    assert lock.estimate(1.0) is None and lock.center(1.0) is None


def test_truth_target_hides_the_suspect_duplicates_from_acc_and_aeb():
    lock, _ = truth_lock(x=100.0)
    lock.update(0.0, TRUTH, [])
    near = lock.near_ids([car(101.0, 147, y=0.3), car(99.0, 150), car(120.0, 9)], 0.0)
    assert {147, 150} <= near and 9 not in near


def test_leaving_the_truth_target_starts_fresh_on_a_perception_track():
    lock, _ = truth_lock()
    lock.update(0.0, TRUTH, [])
    serial = lock.serial
    got = lock.update(0.1, 7, [car(50.0, 7)])
    assert got.id == 7 and not lock.truth and lock.serial == serial + 1
    assert lock.update(0.2, 0, []) is None and lock.estimate(0.2) is None


BEHIND = 3.667 + suspect_fix.TRUTH_REAR_M        # 자차 앞범퍼 + 대상 뒷범퍼 — 뒤축끼리 나란한 자리


def brake(gap, lat=0.0, target_v=5.0, ego_v=5.0):
    return truth_brake(gap, lat, target_v, ego_v, 2.0, 0.8, BEHIND)


def test_truth_brake_on_a_short_gap_or_ttc():
    assert brake(1.5)                                       # 갭이 2 m 아래
    assert brake(4.0, target_v=0.0, ego_v=8.0)              # 4 m 앞에서 섰다 · 8 m/s 로 다가감 → TTC 0.5 s
    assert not brake(5.0, target_v=10.0, ego_v=10.0)        # 같은 속도로 5 m 뒤 — 추종 중
    assert not brake(None)


def test_truth_brake_holds_when_the_cars_overlap_in_our_lane():
    """sc_test6 추돌 — 신호 앞에서 붙는 순간 갭이 음수가 되자 「옆 · 뒤」로 보고 제동을 풀었다. 차로 폭 안이면 건다."""
    assert brake(-0.5, lat=0.3, target_v=2.0, ego_v=7.0)
    assert brake(-3.0, lat=-1.0, target_v=0.0, ego_v=4.0)


def test_truth_brake_skips_a_car_beside_or_behind():
    assert not brake(-1.0, lat=3.5)                         # 옆 차로에 나란하다
    assert not brake(-BEHIND - 1.0, lat=0.2)                # 대상 뒤축이 자차 뒤축보다 뒤 — 뒤에 있다


def test_truth_body_gap_is_measured_in_the_ego_frame():
    """경로 투영이 아니라 자차 좌표 — 앞범퍼 → 대상 뒷범퍼 · 옆 거리 · 자차 진행 방향 속도."""
    from eagleeye_control.driving.chase_lock import TruthTrack, truth_body_gap
    t = TruthTrack(10.0, 1.0, 6.0, 0.0, TRUTH, suspect_fix.TRUTH_SOURCE, True)
    gap, lat, v = truth_body_gap(0.0, 0.0, 0.0, 3.667, t, 1.14)
    assert abs(gap - (10.0 - 3.667 - 1.14)) < 1e-9 and abs(lat - 1.0) < 1e-9 and abs(v - 6.0) < 1e-9
    gap, lat, v = truth_body_gap(0.0, 0.0, math.pi / 2, 3.667, t, 1.14)    # 자차가 +y 로 향한다
    assert abs(lat + 10.0) < 1e-9 and abs(v) < 1e-9


def test_truth_rear_is_the_rear_overhang_not_half_the_length():
    """참값 자리는 뒤축이다 — 정차 중 두 차 뒤축 거리 4.92 m 에서 맞닿았다(sc_test6). 뒷범퍼까지는 rear_overhang 1.14 m."""
    gap = 4.92 - 3.667 - suspect_fix.TRUTH_REAR_M
    assert 0.0 < gap < 0.2


# ── 참값 대상 앞 감속 제동 (truth_decel_brake) ────────────────
from eagleeye_control.driving.chase_lock import truth_decel_brake  # noqa: E402


def decel(gap, v_e, v_t, a_t=0.0, lat=0.0):
    return truth_decel_brake(gap, lat, v_t, a_t, v_e, 2.5, 1.5, 6.0, BEHIND)


def test_decel_brake_stays_off_while_following_steadily():
    assert decel(4.0, 10.0, 10.0)[0] == 0.0
    assert decel(10.0, 11.0, 10.0)[0] == 0.0                # 조금 좁혀 온다 — PID 몫


def test_decel_brake_starts_early_when_the_suspect_stops_for_a_light():
    """sc_test6 — 범퍼 9.7 m · 자차 10 m/s · SUSPECT 8 m/s 로 −2 m/s² 감속 중. 전에는 3.5 m 에서 처음 브레이크였다."""
    brake, need, why = decel(9.7, 10.0, 8.0, -2.0)
    assert 0.2 < brake < 0.6 and need > 1.5 and '감속 필요' in why
    brake, _, _ = decel(6.8, 10.0, 7.0, -3.0)
    assert brake > 0.5


def test_decel_brake_toward_a_stopped_suspect():
    brake, need, _ = decel(10.0, 10.0, 0.0)                  # 앞 10 m 에 서 있다 — 7.5 m 에 서려면 6.7 m/s²
    assert brake == 1.0 and abs(need - 100 / 15) < 1e-6


def test_decel_brake_skips_a_car_beside_or_behind():
    assert decel(3.0, 10.0, 0.0, lat=3.5)[0] == 0.0
    assert decel(-BEHIND - 1.0, 10.0, 0.0)[0] == 0.0


def test_truth_track_carries_the_suspect_acceleration():
    lock, state = truth_lock()
    state['anchor'] = (suspect_fix.Fix(100.0, 0.0, 10.0, 0.0, None, -3.5), 0.0)
    lock.update(0.0, TRUTH, [])
    assert lock.estimate(0.0).a == -3.5
