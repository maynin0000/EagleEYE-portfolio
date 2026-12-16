"""대상 선정 기준 — rule(위험도) · ahead(앞차, 시험용) (S15P21A205-204)."""

from eagleeye_decision.patrol_fsm import Suspect
from eagleeye_decision.target import SOURCE_AHEAD, SOURCE_RULE, choose


def view(track_id, risk=0.0, gap=None, followable=None, speed=10.0):
    return Suspect(track_id=track_id, risk=risk,
                   followable=bool(gap is not None) if followable is None else followable,
                   gap_m=gap, along_speed=speed)


# ── rule — 지금까지의 동작이 바뀌지 않아야 한다 ──────────────

def test_rule_picks_highest_risk():
    got = choose([view(1, risk=30.0, gap=50.0), view(2, risk=70.0, gap=60.0)], SOURCE_RULE)
    assert got.track_id == 2


def test_rule_ignores_zero_risk():
    """정상 주행하는 차는 rule 로 후보가 아니다 — ahead 모드를 만든 이유다."""
    assert choose([view(1, risk=0.0, gap=10.0)], SOURCE_RULE) is None


def test_rule_ignores_unfollowable():
    assert choose([view(1, risk=90.0, followable=False)], SOURCE_RULE) is None


def test_default_is_rule():
    """기본값이 운영 기준이어야 한다 — 시험 모드가 기본이 되면 정상 차를 쫓는다."""
    assert choose([view(1, risk=0.0, gap=10.0)]) is None


# ── ahead — 시험용 ──────────────────────────────────────────

def test_ahead_picks_nearest_gap():
    got = choose([view(1, gap=50.0), view(2, gap=12.0), view(3, gap=80.0)], SOURCE_AHEAD)
    assert got.track_id == 2


def test_ahead_takes_zero_risk_track():
    """이것이 이 모드의 전부다 — 위험도 0 인 앞차를 대상으로 삼는다."""
    got = choose([view(7, risk=0.0, gap=25.0)], SOURCE_AHEAD)
    assert got is not None and got.track_id == 7


def test_ahead_still_skips_unfollowable():
    """추종 범위 밖(마주 오는 차 · 옆길)은 follow_view 가 이미 걸렀다."""
    assert choose([view(1, gap=5.0, followable=False)], SOURCE_AHEAD) is None


def test_ahead_skips_unknown_gap():
    assert choose([view(1, gap=None, followable=True)], SOURCE_AHEAD) is None


def test_ahead_ignores_risk_order():
    """위험도가 높아도 더 가까운 앞차가 이긴다 — 배관 시험이 목적이라 그렇다."""
    got = choose([view(1, risk=90.0, gap=70.0), view(2, risk=0.0, gap=20.0)], SOURCE_AHEAD)
    assert got.track_id == 2


# ── 공통 ────────────────────────────────────────────────────

def test_empty_is_none():
    for source in (SOURCE_RULE, SOURCE_AHEAD):
        assert choose([], source) is None


def test_tie_prefers_smaller_id():
    """틱마다 대상이 흔들리면 FSM 이 잡았다 놓기를 되풀이한다."""
    assert choose([view(9, gap=30.0), view(4, gap=30.0)], SOURCE_AHEAD).track_id == 4
    assert choose([view(9, risk=50.0, gap=30.0),
                   view(4, risk=50.0, gap=30.0)], SOURCE_RULE).track_id == 4


# ── ahead — 움직이는 차만 (S15P21A205-204) ──────────────────

def test_ahead_skips_standing_object():
    """길가 구조물 · 정차한 차를 앞차로 삼으면 그 앞에 서서 추적이 시작되지 않는다.

    2026-09-18 K-City 실측 — 정지 물체를 대상으로 잡아 갭 18.8 m 에 몇 분을 서 있었다.
    """
    assert choose([view(1, gap=18.8, speed=0.0)], SOURCE_AHEAD) is None


def test_ahead_skips_oncoming():
    """마주 오는 차는 경로 방향 속도가 음수다."""
    assert choose([view(1, gap=30.0, speed=-12.0)], SOURCE_AHEAD) is None


def test_ahead_picks_moving_over_nearer_standing():
    """더 가까워도 서 있으면 건너뛰고, 움직이는 쪽을 고른다."""
    got = choose([view(1, gap=10.0, speed=0.0), view(2, gap=45.0, speed=8.0)], SOURCE_AHEAD)
    assert got.track_id == 2


def test_ahead_speed_threshold_is_configurable():
    views = [view(1, gap=20.0, speed=3.0)]
    assert choose(views, SOURCE_AHEAD, min_speed_mps=2.0).track_id == 1
    assert choose(views, SOURCE_AHEAD, min_speed_mps=5.0) is None


def test_rule_does_not_use_speed():
    """위험도 룰은 자기 기준으로 이미 걸렀다 — 여기서 또 거르면 두 번 거른다."""
    assert choose([view(1, risk=70.0, gap=20.0, speed=0.0)], SOURCE_RULE).track_id == 1


def test_ahead_skips_tracks_beside_or_behind():
    """「앞차」 는 앞에 있어야 한다 — 옆 · 뒤 헛트랙을 잡아 그 옆에 서면 안 된다(2026-09-25 실측).

    관찰 문턱이 0 이면 follow_view 의 넓은 창(뒤 15 m)이 늘 열려 음수 갭 트랙이 후보로 들어온다.
    """
    assert choose([view(46, gap=-5.0)], SOURCE_AHEAD) is None
    assert choose([view(1, gap=0.0)], SOURCE_AHEAD) is None
    got = choose([view(46, gap=-5.0), view(3, gap=30.0)], SOURCE_AHEAD)
    assert got.track_id == 3
