"""TrackLinker — 대상이 되기 전에도 번호가 바뀐 트랙을 잇는다(2026-09-23). ROS 없이 돈다.

위험도 · 차로 획득이 번호별이라 인지가 같은 차를 새 번호로 내면 점수가 0 부터였다 — KIAPI 실측에서
앞차 번호가 100 s 에 세 번 바뀌어 OBSERVE(25)에 닿지 못했다. TargetKeeper 와 같은 규칙으로 잇는다.
"""

from eagleeye_decision.target import TargetConfig, TrackLinker, TrackState

CFG = TargetConfig(reattach_m=3.0, reattach_growth_m_per_sec=3.0, reattach_max_m=8.0, reattach_sec=2.0)


def moving(x, y, vx=10.0, vy=0.0):
    return TrackState(x, y, vx, vy)


def test_new_number_at_the_predicted_spot_is_linked():
    lk = TrackLinker(CFG)
    assert lk.update(0.0, {7: moving(0.0, 0.0)}) == []
    assert lk.update(0.5, {7: moving(5.0, 0.0)}) == []
    # #7 이 빠지고 0.5 s 뒤 예측 자리(10 m) 근처에 #9 가 나타났다
    assert lk.update(1.0, {9: moving(10.4, 0.2)}) == [(7, 9)]


def test_far_or_opposite_heading_is_not_linked():
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0)})
    assert lk.update(0.5, {9: moving(30.0, 0.0)}) == []                      # 반경 밖
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0)})
    assert lk.update(0.5, {9: moving(5.0, 0.0, vx=-10.0)}) == []             # 마주 오는 차


def test_same_number_returning_is_not_a_link():
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0)})
    lk.update(0.5, {})
    assert lk.update(1.0, {7: moving(10.0, 0.0)}) == []
    assert 7 not in lk.lost


def test_lost_numbers_expire_after_reattach_sec():
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0)})
    lk.update(0.1, {})
    assert lk.update(2.5, {9: moving(25.0, 0.0)}) == []                     # 2.4 s 뒤 — 창(2.0 s) 밖


def test_allow_filters_new_numbers():
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0)})
    assert lk.update(0.5, {9: moving(5.2, 0.0)}, allow=lambda n: n != 9) == []


def test_closest_lost_number_wins_and_is_consumed():
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0), 8: moving(0.0, 3.0)})
    links = lk.update(0.5, {9: moving(5.1, 2.9)})
    assert links == [(8, 9)]
    assert 8 not in lk.lost and 7 in lk.lost


def test_a_moving_track_is_not_linked_to_a_stationary_newcomer():
    """9회차 실측 — 속도 0 인 막 생긴 트랙(길가)을 예측 자리 안이라고 이었다가 사라져 SAFE-05 가 났다."""
    lk = TrackLinker(CFG)
    lk.update(0.0, {7: moving(0.0, 0.0)})
    assert lk.update(0.5, {9: TrackState(5.0, 0.0, 0.0, 0.0)}) == []
    assert lk.update(0.6, {10: moving(6.0, 0.0)}) == [(7, 10)]           # 움직이는 후보는 잇는다


def test_keeper_prefers_a_moving_candidate_over_a_stationary_one():
    """9회차 실측 — 속도 0 인 막 생긴 트랙으로 갈아탔다가 그것이 사라져 SAFE-05 가 났다.

    다만 **아예 막으면** 갓 잡혀 속도가 아직 0 인 진짜 앞차도 놓친다(11회차 위험도 48 → 23).
    움직이는 후보가 있으면 그쪽, 하나도 없으면 선 후보를 받는다.
    """
    from eagleeye_decision.target import TargetKeeper
    kp = TargetKeeper(CFG)
    kp.start(7, moving(0.0, 0.0), 0.0)
    # 둘 다 예측 자리(10 m) 안 — 선 #9 가 더 가까워도 움직이는 #10 을 고른다
    assert kp.update(1.0, {9: TrackState(10.0, 0.0, 0.0, 0.0), 10: moving(10.6, 0.2)}) == (7, 10)

    kp = TargetKeeper(CFG)
    kp.start(7, moving(0.0, 0.0), 0.0)
    assert kp.update(1.0, {9: TrackState(10.0, 0.0, 0.0, 0.0)}) == (7, 9)   # 선 것뿐이면 받는다


def test_velocity_spike_does_not_drag_the_prediction():
    """10회차 실측 — 마지막 프레임 속도가 15.5 → 21.4 m/s 로 튀어 예측 자리가 앞으로 밀렸다."""
    from eagleeye_decision.target import TargetKeeper
    cfg = TargetConfig(reattach_m=3.0, reattach_growth_m_per_sec=3.0, reattach_max_m=8.0, reattach_sec=3.0,
                       max_accel_mps2=5.0)
    kp = TargetKeeper(cfg)
    kp.start(7, moving(0.0, 0.0, vx=15.0), 0.0)
    kp.update(0.2, {7: moving(3.0, 0.0, vx=15.0)})
    kp.update(0.4, {7: moving(6.0, 0.0, vx=40.0)})            # 튄 값 — 5 m/s² × 0.2 s = 1 m/s 만 허용
    assert abs(kp.last.vx - 16.0) < 1e-6
    # 1.0 s 뒤 진짜 자리(6 + 15 = 21 m) 근처의 새 번호를 잇는다 — 40 m/s 로 밀었다면 46 m 를 기대해 놓쳤을 것
    assert kp.update(1.4, {9: moving(21.5, 0.3, vx=15.0)}) == (7, 9)


def test_linker_also_limits_velocity_jumps():
    lk = TrackLinker(TargetConfig(reattach_m=3.0, reattach_growth_m_per_sec=3.0, reattach_max_m=8.0,
                                  reattach_sec=3.0, max_accel_mps2=5.0))
    lk.update(0.0, {7: moving(0.0, 0.0, vx=15.0)})
    lk.update(0.2, {7: moving(3.0, 0.0, vx=40.0)})
    assert abs(lk.known[7][0].vx - 16.0) < 1e-6
