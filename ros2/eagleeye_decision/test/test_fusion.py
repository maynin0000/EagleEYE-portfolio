"""AI 점수 결합 — α 결합 · 1 s 끊김 폴백 · 트랙별 점수 · 근거 코드 합치기."""

import math

from eagleeye_decision.fusion import AiFusion, evidence_kinds


def test_default_alpha_is_rule_only():
    f = AiFusion()
    f.receive(0.0, 7, 0.9, ['SWERVE'])
    assert f.fuse(0.5, 7, 30.0, ['LANE_TOUCH']) == (30.0, ['LANE_TOUCH'], 1.0)


def test_alpha_blends_fresh_score_and_merges_standard_codes():
    f = AiFusion(alpha=0.5)
    f.receive(0.0, 7, 0.8, ['SWERVE', 'LANE_TOUCH', 'NOT_A_CODE'])
    risk, codes, alpha = f.fuse(0.9, 7, 40.0, ['LANE_TOUCH', 'HARD_BRAKE'])
    assert math.isclose(risk, 60.0) and alpha == 0.5
    assert codes == ['LANE_TOUCH', 'HARD_BRAKE', 'SWERVE']


def test_stale_or_missing_track_score_falls_back_per_track():
    f = AiFusion(alpha=0.5)
    f.receive(0.0, 7, 0.8)
    assert f.fuse(1.1, 7, 40.0, []) == (40.0, [], 1.0)          # 1 s 넘게 늙었다
    f.receive(2.0, 8, 0.2)
    assert f.fuse(2.5, 7, 40.0, []) == (40.0, [], 1.0)          # 토픽은 살아 있어도 7 번 점수는 없다


def test_check_reports_live_and_lost_once():
    f = AiFusion(alpha=0.5)
    assert f.check(0.0) is None                                   # 한 번도 안 왔으면 조용하다
    f.receive(1.0, 7, 0.5)
    kind, text = f.check(1.2)
    assert kind == 'live' and 'α 0.5' in text
    assert f.check(1.9) is None
    kind, text = f.check(2.1)
    assert kind == 'lost' and '폴백' in text
    assert f.check(5.0) is None
    assert f.check(12.0) is None and not f.scores                 # 10 s 넘게 늙은 점수는 버린다


def test_evidence_appends_ai_only_codes_with_ai_values():
    f = AiFusion(alpha=0.5)
    f.receive(0.0, 7, 0.8, ['SWERVE', 'LANE_TOUCH', 'NOT_A_CODE', 'WEAVING'], [0.7, 0.2, 0.9])
    assert f.fuse(0.5, 7, 40.0, [])[1] == ['SWERVE', 'LANE_TOUCH', 'WEAVING']
    assert f.evidence(0.5, 7, [('LANE_TOUCH', 12.0)]) == [('LANE_TOUCH', 12.0), ('SWERVE', 0.7), ('WEAVING', 0.0)]
    assert f.evidence(1.5, 7, [('LANE_TOUCH', 12.0)]) == [('LANE_TOUCH', 12.0)]          # 늙은 점수는 붙이지 않는다


def test_final_risk_is_capped_and_unknown_is_not_a_kind():
    f = AiFusion(alpha=0.0)
    f.receive(0.0, 7, 1.5, ['UNKNOWN'])
    risk, codes, _ = f.fuse(0.1, 7, 100.0, ['SWERVE'])
    assert risk == 100.0
    assert evidence_kinds(codes) == 1
