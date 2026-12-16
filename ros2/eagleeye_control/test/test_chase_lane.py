"""ChaseLane — 추적 대상의 칼치기를 따라 차로를 옮기는 판정.

2026-09-25 KIAPI 실측에서 대상이 옆 차로로 칼치기해도 우리는 원래 차로에 남았고, 대상이 돌아온 뒤에야
옮겨 반대로 간 것처럼 보였다. 판단 노드를 거치면 5 초 넘게 늦었기 때문이다.
"""

from eagleeye_control.driving.chase_lane import ChaseLane, ChaseLaneConfig, lane_of, request_for
from eagleeye_control.driving.lane_change import URGENT_LEAD_SEC


def test_lane_of_uses_half_lane_with_margin():
    assert lane_of(0.3, 2.0) == 0
    assert lane_of(3.6, 2.0) == 1
    assert lane_of(-3.6, 2.0) == -1
    assert lane_of(1.9, 2.0) == 0               # 차선을 밟기만 한 것은 아직 우리 차로다


def test_request_moves_toward_the_target_lane():
    assert request_for(1, 0) == 'left'
    assert request_for(-1, 0) == 'right'
    assert request_for(0, 1) == 'return'
    assert request_for(-1, 1) == 'return'       # 반대쪽 — 일단 경로 차로로 돌아온 뒤 다시 옮긴다
    assert request_for(1, 1) is None
    assert request_for(1, None) is None         # 옮기는 중에는 새로 걸지 않는다


def test_follows_a_cut_to_the_left_after_debounce():
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    assert cl.update(0.0, 3.6, 0) is None       # 막 옮겼다 — 아직 기다린다
    assert cl.update(0.2, 3.6, 0) is None
    assert cl.update(0.35, 3.6, 0) == 'left'
    assert cl.update(0.4, 3.6, 0) is None       # 같은 요청을 매 틱 내지 않는다


def test_a_brief_line_touch_does_not_move_us():
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    cl.update(0.0, 2.5, 0)
    assert cl.update(0.1, 0.5, 0) is None       # 금방 돌아왔다
    assert cl.update(0.5, 0.5, 0) is None


def test_follows_the_target_back_to_the_route_lane():
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    cl.update(0.0, 3.6, 0)
    assert cl.update(0.4, 3.6, 0) == 'left'
    cl.update(1.0, 3.6, 1)                      # 우리도 왼쪽에 들어왔다
    cl.update(2.0, 0.2, 1)                      # 대상이 돌아간다
    assert cl.update(2.4, 0.2, 1) == 'return'


def test_the_same_lane_can_be_requested_again_after_it_was_reached():
    """왼쪽 → 경로 → 다시 왼쪽. 두 번째 왼쪽을 '이미 보냈다' 로 삼키면 안 된다."""
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    cl.update(0.0, 3.6, 0)
    assert cl.update(0.4, 3.6, 0) == 'left'
    cl.update(1.0, 3.6, 1)
    cl.update(2.0, 0.2, 1)
    assert cl.update(2.4, 0.2, 1) == 'return'
    cl.update(3.0, 0.2, 0)
    cl.update(4.0, 3.6, 0)
    assert cl.update(4.4, 3.6, 0) == 'left'


def test_urgent_signal_is_short():
    assert URGENT_LEAD_SEC <= 1.0


def test_a_one_tick_jump_to_another_track_is_ignored():
    # 대상 번호가 길가 물체 · 중복 트랙으로 잠깐 넘어가 옆 거리가 +7.6 m 로 튄 것(2026-09-25 실측) — 따라가지 않는다
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    out = [cl.update(k * 0.05, 0.2, 0) for k in range(10)]
    out += [cl.update(0.5 + k * 0.05, 7.6, 0) for k in range(8)]           # 0.4 s 동안 튐
    out += [cl.update(0.9 + k * 0.05, 0.2, 0) for k in range(20)]
    assert all(r is None for r in out) and cl.rejected == 8


def test_a_real_cut_moves_gradually_and_is_followed():
    # 칼치기는 1~2 초에 걸쳐 옆으로 3.5 m — 튐이 아니다
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    out = [cl.update(k * 0.05, min(3.6, 0.2 + 0.15 * k), 0) for k in range(40)]
    assert 'left' in out and cl.rejected == 0


def test_a_jump_that_stays_is_accepted_after_confirm():
    # 한동안 못 보다 다시 잡은 대상이 정말 옆 차로에 있으면 confirm_sec 뒤 받아들인다
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3, confirm_sec=0.6))
    cl.update(0.0, 0.2, 0)
    out = [cl.update(0.1 + k * 0.05, 3.6, 0) for k in range(24)]           # 0.1 ~ 1.25 s
    first = out.index('left')
    assert 0.1 + first * 0.05 >= 0.6 + 0.3 - 1e-9                           # confirm 뒤 debounce


def test_hovering_near_the_line_after_a_cut_does_not_flip_back():
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    [cl.update(k * 0.05, min(3.6, 0.2 + 0.2 * k), 0) for k in range(30)]
    out = [cl.update(1.5 + k * 0.05, 1.6 + 0.4 * (k % 2), 1) for k in range(20)]   # 1.6 ~ 2.0 m 오르내림
    assert all(r is None for r in out)                                        # 1.3 m 안으로 와야 돌아온다
    assert lane_of(1.6, 2.0, prev=1, back_m=1.3) == 1 and lane_of(1.0, 2.0, prev=1, back_m=1.3) == 0
    assert lane_of(-1.5, 2.0, prev=1, back_m=1.3) == 0 and lane_of(-2.5, 2.0, prev=1, back_m=1.3) == -1


def test_a_stopped_target_is_not_followed_across_lanes():
    # 대상이 선 물체(길가 구조물)로 넘어가면 옆 차로로 따라가지 않는다
    cl = ChaseLane(ChaseLaneConfig(debounce_sec=0.3))
    out = [cl.update(k * 0.05, 3.6, 0, target_speed_mps=0.3) for k in range(20)]
    assert all(r is None for r in out)
    assert cl.update(1.0, 3.6, 0, target_speed_mps=18.0) is None               # 처음 받은 값 — debounce 부터
    assert cl.update(1.35, 3.6, 0, target_speed_mps=18.0) == 'left'
