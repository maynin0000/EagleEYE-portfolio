"""대상 재연결 보강 — 시간 비례 창 · 차로 제약 · 유예 (S15P21A205-204).

2026-09-18 K-City 실측 — 대상 보유 96 틱 중 **41 틱(43%)이 '대상 안 보임'** 이었다. 인지 번호가
흔들리는데 재연결 창이 3 m 로 고정이라, 1 초만 놓쳐도 못 찾았다.

2026-09-22 KIAPI 실측 — LiDAR 가 한 프레임 놓칠 때마다 같은 차 옆에 막 생긴 레이더 번호(속도 0)로
갈아탔다가 돌아왔다(118 s 에 33 회). 그때마다 제어가 '앞차 속도 0' 으로 상한을 내려 브레이크를 밟았다.
그래서 빠진 뒤 reattach_after_sec(0.5 s) 동안은 갈아타지 않는다.
"""

from eagleeye_decision.target import TargetConfig, TargetKeeper, TrackState

CFG = TargetConfig()


def keeper(number=7, x=0.0, y=0.0, vx=10.0, vy=0.0, now=0.0, cfg=CFG):
    k = TargetKeeper(cfg)
    k.start(number, TrackState(x, y, vx, vy), now)
    return k


def test_번호가_그대로면_아무_일도_없다():
    k = keeper()
    assert k.update(1.0, {7: TrackState(10.0, 0.0, 10.0, 0.0)}) is None
    assert k.target == 7


def test_잠깐_빠진_동안은_갈아타지_않는다():
    """0.2 s 는 LiDAR 한 프레임이다 — 예측 자리에 딱 맞는 후보가 있어도 기다린다."""
    k = keeper()
    assert k.update(0.2, {9: TrackState(2.0, 0.0, 10.0, 0.0)}) is None
    assert k.target == 7
    # 같은 번호가 돌아오면 그대로 잇는다
    assert k.update(0.3, {7: TrackState(3.0, 0.0, 10.0, 0.0)}) is None
    assert k.target == 7


def test_유예가_지나면_좁은_창으로_찾는다():
    """0.6 s 뒤 예측 위치는 (6.0, 0). 창은 3 + 3×0.6 = 4.8 m."""
    k = keeper()
    got = k.update(0.6, {9: TrackState(6.5, 0.0, 10.0, 0.0)})
    assert got == (7, 9) and k.target == 9


def test_오래_놓쳤으면_창이_넓어진다():
    """1.5 s 뒤 예측 (15, 0). 실제가 20 m 지점이면 5 m 벗어났는데,
    창이 3 + 3×1.5 = 7.5 m 라 잡힌다. 고정 3 m 였으면 놓쳤다."""
    k = keeper()
    got = k.update(1.5, {9: TrackState(20.0, 0.0, 10.0, 0.0)})
    assert got == (7, 9)


def test_창에도_상한이_있다():
    """무한정 넓히면 엉뚱한 것을 잡는다 — reattach_max_m 8 m 에서 멈춘다."""
    k = keeper()
    assert k.update(1.9, {9: TrackState(19.0 + 9.0, 0.0, 10.0, 0.0)}) is None


def test_너무_오래_지나면_포기한다():
    k = keeper()
    assert k.update(CFG.reattach_sec + 0.1, {9: TrackState(1.0, 0.0, 10.0, 0.0)}) is None


def test_반대로_가는_트랙은_잇지_않는다():
    k = keeper()
    assert k.update(0.6, {9: TrackState(6.0, 0.0, -10.0, 0.0)}) is None


def test_차로_밖_후보는_거른다():
    """길가 구조물 · 옆 차로 차와 다시 이으면 엉뚱한 것을 쫓는다."""
    k = keeper()
    assert k.update(0.6, {9: TrackState(6.5, 0.0, 10.0, 0.0)},
                    allow=lambda n: False) is None
    # 허용하면 잡힌다 — 거른 것이 창 때문이 아님을 보인다
    k2 = keeper()
    assert k2.update(0.6, {9: TrackState(6.5, 0.0, 10.0, 0.0)},
                     allow=lambda n: True) == (7, 9)


def test_여럿이면_예측에_가장_가까운_것():
    k = keeper()
    got = k.update(0.6, {9: TrackState(8.0, 0.0, 10.0, 0.0),
                         11: TrackState(6.2, 0.0, 10.0, 0.0)})
    assert got == (7, 11)


def test_대상이_없으면_아무것도_안_한다():
    k = TargetKeeper(CFG)
    assert k.update(1.0, {9: TrackState(0.0, 0.0, 10.0, 0.0)}) is None
