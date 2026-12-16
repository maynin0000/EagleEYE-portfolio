"""PatrolFsm — PATROL→ABORT(geofence · 경로 이탈 · 과속) · ABORT→RETURN(섰고 3 s) · RETURN→PATROL(합류 2 s) ·
PATROL→OBSERVE→REPORT · SAFE-02 · SAFE-05 · SAFE-06."""

import math

import pytest

from eagleeye_decision.patrol_fsm import (Limits, Mode, Observation, PatrolFsm, ReturnRules, State, Suspect,
                                         TrackingRules)

LIMITS = Limits(path_offset_m=6.0, speed_mps=30.0, geofence_m=500.0)
RULES = ReturnRules()


def ok(offset=0.2, speed=8.0, t=0.0, heading=0.0, suspect=None, command=''):
    return Observation(route_ready=True, offset_m=offset, speed_mps=speed, heading_err_deg=heading, now=t,
                       suspect=suspect, command=command)


def sus(risk=30.0, codes=1, followable=True, gap=40.0, changes=0, track=7):
    return Suspect(track_id=track, risk=risk, codes=codes, followable=followable, gap_m=gap, lane_changes=changes)


def fsm(tracking=None):
    return PatrolFsm(LIMITS, RULES, tracking=tracking)


def reporting(f, t0=0.0):
    """관찰 10 s · 위험도 70 · 근거 2종으로 REPORT 에 들어간다. 들어간 시각을 돌려준다."""
    f.step(ok(t=t0, suspect=sus()))
    assert f.step(ok(t=t0 + 10.0, suspect=sus(risk=70.0, codes=2))).state == State.REPORT
    return t0 + 10.0


def abort_then_stop(f, offset=7.0, t0=0.0):
    """경로 이탈로 ABORT 한 뒤 서서 3 s 기다려 RETURN 에 들어간다. 들어간 시각을 돌려준다."""
    assert f.step(ok(offset=offset, speed=5.0, t=t0)).state == State.ABORT
    f.step(ok(offset=offset, speed=0.1, t=t0 + 1.0))
    d = f.step(ok(offset=offset, speed=0.1, t=t0 + 4.0))
    assert (d.state, d.mode) == (State.RETURN, Mode.RETURN)
    return t0 + 4.0


def test_patrol_when_route_and_pose_are_ready():
    d = fsm().step(ok())
    assert (d.state, d.mode, d.abort_reason) == (State.PATROL, Mode.PATROL, '')


def test_hold_without_route_or_pose_and_no_abort():
    f = fsm()
    d = f.step(Observation(route_ready=False))
    assert (d.state, d.mode) == (State.PATROL, Mode.HOLD) and d.hold_reason
    d = f.step(Observation(route_ready=True))
    assert (d.state, d.mode) == (State.PATROL, Mode.HOLD) and d.hold_reason
    assert f.step(ok()).mode == Mode.PATROL


def test_path_deviation_aborts():
    d = fsm().step(ok(offset=6.3))
    assert (d.state, d.mode) == (State.ABORT, Mode.HOLD)
    assert d.abort_reason == '경로 이탈 6.30 m > 6.00 m'


def test_overspeed_aborts():
    d = fsm().step(ok(speed=30.5))
    assert (d.state, d.mode) == (State.ABORT, Mode.HOLD)
    assert d.abort_reason == '과속 30.50 m/s > 30.00 m/s'


def test_geofence_is_reported_before_path_offset():
    d = fsm().step(ok(offset=600.0))
    assert d.state == State.ABORT and d.abort_reason.startswith('geofence 이탈')


def test_limit_itself_is_not_a_violation():
    assert fsm().step(ok(offset=6.0, speed=30.0)).state == State.PATROL


def test_abort_holds_until_stopped_for_hold_sec():
    f = fsm()
    first = f.step(ok(offset=7.0, speed=5.0, t=0.0))
    for t, v in ((1.0, 2.0), (2.0, 0.1), (4.9, 0.1)):           # 2.0 s 에 서서 2.9 s
        d = f.step(ok(offset=7.0, speed=v, t=t))
        assert (d.state, d.mode, d.abort_reason) == (State.ABORT, Mode.HOLD, first.abort_reason)
    assert f.step(ok(offset=7.0, speed=0.1, t=5.0)).state == State.RETURN


def test_moving_again_restarts_the_stop_timer():
    f = fsm()
    f.step(ok(offset=7.0, speed=5.0, t=0.0))
    f.step(ok(offset=7.0, speed=0.1, t=1.0))
    f.step(ok(offset=7.0, speed=1.0, t=3.0))                     # 다시 굴렀다
    assert f.step(ok(offset=7.0, speed=0.1, t=4.5)).state == State.ABORT
    assert f.step(ok(offset=7.0, speed=0.1, t=7.5)).state == State.RETURN


def test_too_far_to_return_is_final():
    f = fsm()
    f.step(ok(offset=40.0, speed=5.0, t=0.0))
    f.step(ok(offset=40.0, speed=0.0, t=1.0))
    d = f.step(ok(offset=40.0, speed=0.0, t=4.0))
    assert d.state == State.ABORT and '복귀 불가' in d.abort_reason
    assert f.step(ok(offset=0.1, speed=0.0, t=100.0)).state == State.ABORT


def test_return_ignores_path_offset_and_geofence():
    f = PatrolFsm(Limits(path_offset_m=6.0, speed_mps=30.0, geofence_m=5.0), RULES)
    t = abort_then_stop(f, offset=8.0)
    d = f.step(ok(offset=8.0, speed=2.0, t=t + 1.0))
    assert (d.state, d.mode) == (State.RETURN, Mode.RETURN)


def test_return_merges_after_offset_and_heading_hold():
    f = fsm()
    t = abort_then_stop(f)
    assert f.step(ok(offset=3.0, speed=3.0, t=t + 5.0)).state == State.RETURN
    assert f.step(ok(offset=0.4, speed=3.0, heading=5.0, t=t + 10.0)).state == State.RETURN
    assert f.step(ok(offset=0.3, speed=3.0, heading=4.0, t=t + 11.9)).state == State.RETURN
    d = f.step(ok(offset=0.3, speed=3.0, heading=4.0, t=t + 12.0))
    assert (d.state, d.mode) == (State.PATROL, Mode.PATROL) and '합류' in d.detail
    assert f.attempts == 0


def test_return_needs_heading_alignment_to_merge():
    f = fsm()
    t = abort_then_stop(f)
    for k in range(10):
        d = f.step(ok(offset=0.2, speed=3.0, heading=40.0, t=t + k))
    assert d.state == State.RETURN


def test_leaving_the_merge_window_restarts_the_merge_timer():
    f = fsm()
    t = abort_then_stop(f)
    f.step(ok(offset=0.3, speed=3.0, t=t + 1.0))
    f.step(ok(offset=1.5, speed=3.0, t=t + 2.5))                 # 창을 벗어났다(merge_offset_m 1.0)
    assert f.step(ok(offset=0.3, speed=3.0, t=t + 3.2)).state == State.RETURN
    assert f.step(ok(offset=0.3, speed=3.0, t=t + 5.1)).state == State.RETURN   # 다시 1.9 s
    assert f.step(ok(offset=0.3, speed=3.0, t=t + 5.3)).state == State.PATROL


def test_return_timeout_is_final():
    f = fsm()
    t = abort_then_stop(f)
    d = f.step(ok(offset=2.0, speed=3.0, t=t + 91.0))
    assert d.state == State.ABORT and '시간 초과' in d.abort_reason
    assert f.step(ok(offset=0.1, speed=0.0, t=t + 200.0)).state == State.ABORT


def test_moving_away_aborts_then_retries_until_max_attempts():
    f = fsm()
    t = 0.0
    for attempt in range(1, RULES.max_attempts + 1):
        t = abort_then_stop(f, t0=t) if attempt == 1 else t
        assert f.attempts == attempt
        d = f.step(ok(offset=18.0, speed=2.0, t=t + 1.0))       # 시작 7 m 보다 10 m 넘게 멀어짐
        assert d.state == State.ABORT and '멀어짐' in d.abort_reason
        f.step(ok(offset=7.0, speed=0.0, t=t + 2.0))
        d = f.step(ok(offset=7.0, speed=0.0, t=t + 5.0))
        t += 5.0
    assert d.state == State.ABORT and '합류 못 함' in d.abort_reason


def test_return_overspeed_aborts():
    f = fsm()
    t = abort_then_stop(f)
    d = f.step(ok(offset=3.0, speed=31.0, t=t + 1.0))
    assert d.state == State.ABORT and '복귀 중 과속' in d.abort_reason


def test_return_holds_without_pose():
    f = fsm()
    t = abort_then_stop(f)
    d = f.step(Observation(route_ready=True, now=t + 1.0))
    assert (d.state, d.mode) == (State.RETURN, Mode.HOLD) and d.hold_reason == '인지 pose 끊김'


def test_patrol_observes_followable_suspect_from_25():
    f = fsm()
    assert f.step(ok(suspect=sus(risk=24.9))).state == State.PATROL
    assert f.step(ok(t=0.1, suspect=sus(risk=40.0, followable=False))).state == State.PATROL
    d = f.step(ok(t=0.2, suspect=sus(risk=25.0)))
    assert (d.state, d.mode, d.target_id, f.target) == (State.OBSERVE, Mode.FOLLOW, 7, 7)
    assert '관찰 시작 #7' in d.detail


def test_report_needs_risk_time_and_two_codes():
    f = fsm(TrackingRules(start='command'))
    f.step(ok(t=0.0, suspect=sus()))
    assert f.step(ok(t=9.9, suspect=sus(risk=70.0, codes=2))).state == State.OBSERVE      # 관찰 10 s 전
    assert f.step(ok(t=10.0, suspect=sus(risk=70.0, codes=1))).state == State.OBSERVE     # 근거 1종
    assert f.step(ok(t=10.1, suspect=sus(risk=64.9, codes=3))).state == State.OBSERVE     # 위험도 모자람
    d = f.step(ok(t=10.2, suspect=sus(risk=65.0, codes=2)))
    assert (d.state, d.mode, d.target_id) == (State.REPORT, Mode.FOLLOW, 7) and '보고 #7' in d.detail
    d = f.step(ok(t=60.0, suspect=sus(risk=5.0)))                                        # 'command' — 명령 전까지 REPORT
    assert (d.state, d.mode, d.observe_elapsed) == (State.REPORT, Mode.FOLLOW, 0.0)


def test_observe_releases_after_40_s_below_25():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    d = f.step(ok(t=39.9, suspect=sus(risk=10.0)))
    assert d.state == State.OBSERVE and math.isclose(d.observe_elapsed, 39.9)
    assert f.step(ok(t=40.0, suspect=sus(risk=25.0))).state == State.OBSERVE
    d = f.step(ok(t=40.1, suspect=sus(risk=24.0)))
    assert (d.state, d.mode, f.target) == (State.PATROL, Mode.PATROL, 0) and '관찰 끝' in d.detail
    assert f.step(ok(t=40.2, suspect=sus(risk=26.0))).state == State.OBSERVE             # 포기가 아니라 다시 볼 수 있다


def test_target_lost_over_5_s_returns_to_patrol_without_stopping():
    """SAFE-05 — **세우지 않고 순찰로 돌아간다**(2026-09-23, 명세는 ABORT).

    ABORT 는 「선 채로 3 s → RETURN → 합류」라 자차가 멈춘다. 서면 다시 따라갈 수 없어 소실 · 정지가
    되풀이됐다(실측 한 주행에 11회 · 그때마다 대상은 앞 15 m 에 보였다). cooldown 은 주지 않는다.
    """
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    assert f.step(ok(t=1.0, suspect=sus(followable=False))).state == State.OBSERVE
    assert f.step(ok(t=6.0)).state == State.OBSERVE                                      # 5.0 s — 넘지 않았다
    d = f.step(ok(t=6.1))
    assert (d.state, d.mode, d.cause) == (State.PATROL, Mode.PATROL, 'SAFE-05')
    assert 'SAFE-05 대상 #7 소실' in d.detail and f.target == 0
    # 같은 차를 곧바로 다시 잡는다 — cooldown 이 없다
    assert f.step(ok(t=7.0, suspect=sus())).state == State.OBSERVE


def test_target_back_restarts_lost_timer_and_other_tracks_do_not_count():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    f.step(ok(t=1.0))
    f.step(ok(t=5.0, suspect=sus()))
    assert f.step(ok(t=9.0, suspect=sus(track=8, risk=90.0))).state == State.OBSERVE
    d = f.step(ok(t=14.1, suspect=sus(track=8, risk=90.0)))
    assert (d.state, d.cause) == (State.PATROL, 'SAFE-05')      # 세우지 않고 순찰로


def test_retarget_keeps_observation():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    f.retarget(9)
    d = f.step(ok(t=3.0, suspect=sus(track=9)))
    assert (d.state, d.target_id) == (State.OBSERVE, 9) and math.isclose(d.observe_elapsed, 3.0)


def test_second_target_lane_change_gives_up_with_cooldown():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus(changes=2)))                                            # 관찰 전 차로 변경은 세지 않는다
    assert f.step(ok(t=1.0, suspect=sus(changes=3))).state == State.OBSERVE
    d = f.step(ok(t=2.0, suspect=sus(changes=4, risk=80.0)))
    assert (d.state, d.mode, f.target) == (State.PATROL, Mode.PATROL, 0) and d.detail.startswith('SAFE-06')
    assert f.step(ok(t=3.0, suspect=sus(changes=4, risk=80.0))).state == State.PATROL
    assert f.step(ok(t=61.9, suspect=sus(changes=4, risk=80.0))).state == State.PATROL
    assert f.step(ok(t=62.0, suspect=sus(changes=4, risk=80.0))).state == State.OBSERVE


def test_safe02_short_gap_for_3_s_aborts():
    """순찰 문턱은 8 m · 0.8 s (2026-09-22 — 모드가 정한다). 10 m/s 에서 갭 7 m 면 둘 다 아래다."""
    f = fsm()
    f.step(ok(t=0.0, speed=10.0, suspect=sus(gap=40.0)))
    assert f.step(ok(t=1.0, speed=10.0, suspect=sus(gap=7.0))).state == State.OBSERVE
    assert f.step(ok(t=3.9, speed=10.0, suspect=sus(gap=7.0))).state == State.OBSERVE
    d = f.step(ok(t=4.0, speed=10.0, suspect=sus(gap=7.0)))
    assert d.state == State.ABORT and d.abort_reason.startswith('SAFE-02 대상 #7 갭 7.0 m')


def test_safe02_short_headway_counts_and_recovery_resets():
    """갭이 넉넉해도 차두시간이 짧으면 위반이다 — 순찰 하한 0.8 s."""
    f = fsm()
    f.step(ok(t=0.0, speed=20.0, suspect=sus(gap=40.0)))
    f.step(ok(t=1.0, speed=20.0, suspect=sus(gap=15.0)))                                 # 차두시간 0.75 s
    f.step(ok(t=3.0, speed=20.0, suspect=sus(gap=17.0)))                                 # 0.85 s — 풀렸다
    assert f.step(ok(t=4.5, speed=20.0, suspect=sus(gap=15.0))).state == State.OBSERVE
    assert f.step(ok(t=7.5, speed=20.0, suspect=sus(gap=15.0))).state == State.ABORT


def test_safe02_is_not_counted_when_slow():
    f = fsm()
    f.step(ok(t=0.0, speed=8.0, suspect=sus()))
    for k in range(1, 12):
        d = f.step(ok(t=float(k), speed=1.0, suspect=sus(gap=8.0)))
    assert d.state == State.OBSERVE


def test_limits_abort_while_observing():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    d = f.step(ok(t=1.0, offset=6.3, suspect=sus()))
    assert (d.state, d.abort_reason, f.target) == (State.ABORT, '경로 이탈 6.30 m > 6.00 m', 0)


def test_pose_loss_while_observing_holds_and_keeps_target():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    d = f.step(Observation(route_ready=True, now=1.0, suspect=sus()))
    assert (d.state, d.mode, d.target_id, d.hold_reason) == (State.OBSERVE, Mode.HOLD, 7, '인지 pose 끊김')
    assert f.step(ok(t=2.0, suspect=sus())).mode == Mode.FOLLOW


def test_auto_tracking_starts_right_after_report():
    f = fsm()
    t = reporting(f)
    d = f.step(ok(t=t + 0.1, suspect=sus(risk=70.0, codes=2)))
    assert (d.state, d.mode, d.target_id, d.cause) == (State.TRACKING, Mode.FOLLOW, 7, '') and '자동' in d.detail


def test_auto_tracking_waits_auto_after_sec():
    f = fsm(TrackingRules(auto_after_sec=5.0))
    t = reporting(f)
    assert f.step(ok(t=t + 4.9, suspect=sus())).state == State.REPORT
    assert f.step(ok(t=t + 5.0, suspect=sus())).state == State.TRACKING


def test_command_mode_tracks_only_on_start_command():
    f = fsm(TrackingRules(start='command'))
    t = reporting(f)
    assert f.step(ok(t=t + 30.0, suspect=sus(), command='SOMETHING_ELSE')).state == State.REPORT
    d = f.step(ok(t=t + 31.0, suspect=sus(), command='START_TRACKING'))
    assert (d.state, d.mode, d.cause) == (State.TRACKING, Mode.FOLLOW, 'command')


def test_safe07_no_response_downgrades_to_observe_and_reports_again():
    f = fsm(TrackingRules(start='command'))
    t = reporting(f)
    assert f.step(ok(t=t + 119.9, suspect=sus(risk=70.0, codes=2))).state == State.REPORT
    d = f.step(ok(t=t + 120.0, suspect=sus(risk=70.0, codes=2)))
    assert (d.state, d.mode) == (State.OBSERVE, Mode.FOLLOW) and d.detail.startswith('SAFE-07')
    assert f.step(ok(t=t + 125.0, suspect=sus(risk=70.0, codes=2))).state == State.OBSERVE     # 관찰 10 s 를 새로 채운다
    assert f.step(ok(t=t + 130.0, suspect=sus(risk=70.0, codes=2))).state == State.REPORT


def test_withdraw_in_report_returns_to_patrol_with_cooldown():
    f = fsm(TrackingRules(start='command'))
    t = reporting(f)
    d = f.step(ok(t=t + 1.0, suspect=sus(risk=70.0, codes=2), command='RETURN_TO_PATROL'))
    assert (d.state, d.mode, d.cause, f.target) == (State.PATROL, Mode.PATROL, 'command', 0)
    assert f.step(ok(t=t + 2.0, suspect=sus(risk=70.0, codes=2))).state == State.PATROL        # 기각한 번호는 다시 안 본다


def test_end_command_while_tracking_hands_over_then_returns():
    f = fsm()
    t = reporting(f)
    assert f.step(ok(t=t + 0.1, suspect=sus())).state == State.TRACKING
    d = f.step(ok(t=t + 20.0, suspect=sus(), command='RETURN_TO_PATROL'))
    assert (d.state, d.mode, d.target_id, d.cause) == (State.HANDOVER, Mode.FOLLOW, 7, 'command')
    assert f.step(ok(t=t + 22.9)).state == State.HANDOVER                                     # 인계 중에는 대상을 안 본다
    d = f.step(ok(t=t + 23.0, offset=0.3))
    assert (d.state, d.mode, f.target) == (State.RETURN, Mode.RETURN, 0) and '인계 완료' in d.detail
    f.step(ok(t=t + 24.0, offset=0.2))
    assert f.step(ok(t=t + 26.0, offset=0.2)).state == State.PATROL


def test_tracking_keeps_safety_rules():
    """추적 중에도 SAFE-05 는 센다 — 다만 세우지 않고 순찰로 돌아간다(2026-09-23)."""
    f = fsm()
    t = reporting(f)
    f.step(ok(t=t + 0.1, suspect=sus()))
    f.step(ok(t=t + 1.0))
    d = f.step(ok(t=t + 6.1))
    assert (d.state, d.cause) == (State.PATROL, 'SAFE-05') and 'SAFE-05' in d.detail


def test_stop_patrolling_holds_until_start_and_releases_target():
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    d = f.step(ok(t=1.0, suspect=sus(), command='STOP_PATROLLING'))
    assert (d.state, d.mode, d.hold_reason, d.cause, f.target) == (State.PATROL, Mode.HOLD, '관제 순찰 정지', 'command', 0)
    assert f.step(ok(t=2.0, suspect=sus(risk=90.0))).mode == Mode.HOLD
    assert f.step(ok(t=3.0, command='START_PATROL')).mode == Mode.PATROL


def test_stop_does_not_release_abort():
    f = fsm()
    f.step(ok(offset=7.0, t=0.0))
    d = f.step(ok(offset=7.0, speed=0.0, t=1.0, command='STOP_PATROLLING'))
    assert (d.state, d.mode) == (State.ABORT, Mode.HOLD)
    assert f.step(ok(offset=7.0, speed=0.0, t=10.0)).state == State.ABORT                    # 선 채로 3 s 가 지나도 복귀하지 않는다


def test_codes_match_messages():
    msgs = pytest.importorskip('eagleeye_msgs.msg')
    for s in State:
        assert getattr(msgs.PatrolState, f'STATE_{s.name}') == s
    for m in Mode:
        assert getattr(msgs.FollowTarget, f'MODE_{m.name}') == m


def test_복귀는_차로_안이면_합류한다():
    """0.5 m 는 복귀를 영영 못 끝낸다 — 2026-09-21 KIAPI 에서 이탈 0.95 m 로 90 s 뒤 ABORT.

    복귀는 3 m/s 로 기어가므로 조향이 정상 주행만큼 붙지 않는다. 차로 반폭 1.75 m 안이면
    합류로 본다.
    """
    from eagleeye_decision.patrol_fsm import ReturnRules
    assert ReturnRules().merge_offset_m >= 0.9
    assert ReturnRules().merge_offset_m < 1.75      # 차로 반폭 — 넘으면 옆 차로다


def test_tracking_does_not_give_up_on_repeated_lane_changes():
    """**추적 중에는 차로 변경 수로 대상을 놓지 않는다**(2026-09-24 · 명세 이탈).

    명세 08 의 SAFE-06 은 관찰·추적을 가리지 않고 1회인데, 그러면 차로를 두 번 바꾸며
    달아나는 차를 그 자리에서 놓는다 — 확정된 의심 차량을 끝까지 쫓는 것이 추적의 목적이라
    정반대다. 관찰 단계는 그대로 1회다(위 test_second_target_lane_change_gives_up_with_cooldown).
    """
    f = fsm()
    t = reporting(f)
    assert f.step(ok(t=t + 0.1, suspect=sus(risk=70.0, codes=2))).state == State.TRACKING
    # 대상이 차로를 네 번 바꿔도 계속 쫓는다
    for n, changes in enumerate((1, 2, 3, 4), start=1):
        d = f.step(ok(t=t + 0.1 + 0.1 * n, suspect=sus(risk=70.0, codes=2, changes=changes)))
        assert (d.state, f.target) == (State.TRACKING, 7), f'{changes}회째에 놓았다 — {d.detail}'


def test_observe_still_gives_up_after_one_lane_change():
    """관찰 단계는 안 바뀐다 — 아직 확정 전이라 지나가는 차를 따라 차로를 옮겨 다니면 안 된다."""
    f = fsm()
    f.step(ok(t=0.0, suspect=sus()))
    d = f.step(ok(t=1.0, suspect=sus(changes=2)))
    assert (d.state, f.target) == (State.PATROL, 0) and d.detail.startswith('SAFE-06')


def test_handover_also_keeps_the_target_through_lane_changes():
    """인계(HANDOVER)도 추적과 같이 본다 — 넘기는 동안 대상을 놓으면 인계가 무의미하다."""
    f = fsm(TrackingRules(end_command='RETURN_TO_PATROL'))
    t = reporting(f)
    assert f.step(ok(t=t + 0.1, suspect=sus(risk=70.0, codes=2))).state == State.TRACKING
    d = f.step(ok(t=t + 0.2, suspect=sus(risk=70.0, codes=2), command='RETURN_TO_PATROL'))
    assert d.state == State.HANDOVER
    d = f.step(ok(t=t + 0.3, suspect=sus(risk=70.0, codes=2, changes=5)))
    assert (d.state, f.target) == (State.HANDOVER, 7), d.detail


def test_lane_change_off_centerline_is_not_a_path_departure():
    """**차선 변경 · 추월 중에 경로 이탈로 세우지 않는다.**

    옆 차로에 있으면 경로 중심선에서 차로 폭만큼 떨어져 있는 것이 정상이다. 그걸 이탈로 읽으면
    기동 도중에 차를 세운다 — 2026-09-25 KIAPI 실측에서 추월 중 `경로 이탈 6.06 m > 6.00 m` 로
    ABORT 가 났다. 제어는 차선 오프셋을 알리지 않으므로 판단이 차로 색인으로 가른다.
    """
    # 차로 위 — 6.06 m 는 봐준다(6.0 + 3.5 = 9.5 m 까지)
    f = fsm()
    d = f.step(Observation(route_ready=True, offset_m=6.06, speed_mps=8.0, heading_err_deg=0.0,
                           now=0.0, on_lane=True))
    assert d.state == State.PATROL, d.abort_reason

    # 도로 밖 — 차로 후보가 없으면 그대로 ABORT
    g = fsm()
    d = g.step(Observation(route_ready=True, offset_m=6.06, speed_mps=8.0, heading_err_deg=0.0,
                           now=0.0, on_lane=False))
    assert d.state == State.ABORT and '경로 이탈' in d.abort_reason


def test_on_lane_allowance_has_a_ceiling():
    """봐주는 것은 차로 한 칸까지다 — 그 너머는 차로 위여도 ABORT."""
    f = fsm()
    d = f.step(Observation(route_ready=True, offset_m=9.4, speed_mps=8.0, heading_err_deg=0.0,
                           now=0.0, on_lane=True))
    assert d.state == State.PATROL
    g = fsm()
    d = g.step(Observation(route_ready=True, offset_m=9.6, speed_mps=8.0, heading_err_deg=0.0,
                           now=0.0, on_lane=True))
    assert d.state == State.ABORT and '차로 위' in d.abort_reason


def test_geofence_ignores_the_lane_allowance():
    """SAFE-04 는 차로와 무관하다 — 500 m 를 넘으면 차로 위여도 ABORT."""
    f = fsm()
    d = f.step(Observation(route_ready=True, offset_m=501.0, speed_mps=8.0, heading_err_deg=0.0,
                           now=0.0, on_lane=True))
    assert d.state == State.ABORT and 'geofence' in d.abort_reason


def test_safe02_rests_when_the_target_is_beside_or_behind():
    """**음수 갭은 SAFE-02 위반이 아니다.** 앞에 없는 차를 들이받을 수는 없다.

    의심 차량이 차로를 비켜 자차가 지나친 경우 — 대상은 놓지 않되 SAFE-02 는 쉬어야 한다.
    그러지 않으면 지나치는 순간 ABORT 가 난다.
    """
    f = fsm()
    t = reporting(f)
    assert f.step(ok(t=t + 0.1, suspect=sus(risk=70.0, codes=2))).state == State.TRACKING
    # 갭이 음수인 채로 위반 시간을 한참 넘겨도 ABORT 가 아니다
    for n in range(1, 60):
        d = f.step(ok(t=t + 0.1 + 0.1 * n, suspect=sus(risk=70.0, codes=2, gap=-3.0)))
        assert d.state != State.ABORT, f'{n} 틱째 ABORT — {d.abort_reason}'
    # 같은 자리에서 앞으로 돌아와 문턱 아래면 그때는 위반이다
    for n in range(60, 110):
        d = f.step(ok(t=t + 0.1 + 0.1 * n, suspect=sus(risk=70.0, codes=2, gap=0.5)))
    assert d.state == State.ABORT and 'SAFE-02' in d.abort_reason


def test_stop_during_abort_is_confirmable():
    """ABORT 중 순찰 종료 — ABORT 는 풀지 않되 hold_reason 에 '관제 순찰 정지' 를 싣는다.

    관제 연동은 이 문구로 정지를 확인한다. 예전에는 ABORT 이유만 실어 STOP_PATROLLING 이 늘 STATE_NOT_CONFIRMED
    였다(2026-09-27 상암 — 순찰 시작의 순간이동이 '과속' ABORT 를 낸 직후 종료를 눌렀다).
    """
    from eagleeye_decision.patrol_fsm import HOLD_STOPPED
    f = fsm()
    assert f.step(ok(speed=849.0)).state == State.ABORT
    d = f.step(ok(speed=0.0, t=1.0, command='STOP_PATROLLING'))
    assert (d.state, d.mode, d.hold_reason) == (State.ABORT, Mode.HOLD, HOLD_STOPPED)
    assert d.abort_reason.startswith('과속')
    d = f.step(ok(speed=0.0, t=10.0))                    # 정지 중에는 ABORT 복귀도 쉰다 — 문구는 계속 실린다
    assert (d.state, d.hold_reason) == (State.ABORT, HOLD_STOPPED)
    # 다시 순찰 시작하면 ABORT 복귀가 이어진다(선 채로 3 s → RETURN).
    f.step(ok(speed=0.0, t=11.0, command='START_PATROL'))
    assert f.step(ok(speed=0.0, t=14.5)).state == State.RETURN
