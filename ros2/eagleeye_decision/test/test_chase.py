"""chase — 대상이 순찰 코스를 벗어났을 때 깔 경로와 돌아올 경로(S15P21A205-163).

route.LinkMap 대신 같은 두 메서드(path_to · chain_forward)만 흉내 내는 가짜 맵을 쓴다. 길 찾기 자체는
test_route_chain.py 가 진짜 MGeo 형식으로 본다. 여기서는 **언제 경로를 바꾸는가** 만 본다.

      코스: L0 → L1 → L2 → L3 → L0     가지: L1 에서 B1 → B2 → B3 으로 빠졌다가 L2 로 되돌아온다
      막다른 길: D
"""

from eagleeye_decision.chase import ChaseRules, plan_back, plan_chase

LOOP = ['L0', 'L1', 'L2', 'L3']
NEXT = {'L0': 'L1', 'L1': 'L2', 'L2': 'L3', 'L3': 'L0',
        'B1': 'B2', 'B2': 'B3', 'B3': 'L2', 'D': None}


class FakeMap:
    """path_to — 앞으로만 따라가며 찾는다. chain_forward — NEXT 를 따라간다."""

    def __init__(self, branch_from='L1'):
        self.branch_from = branch_from
        self.asked = []

    def path_to(self, start, goal, max_links=40, max_turn=None):
        self.asked.append((start, goal))
        chain, cur = [start], start
        for _ in range(max_links):
            if cur == goal:
                return chain
            nxt = 'B1' if cur == self.branch_from and goal.startswith('B') else NEXT.get(cur)
            if nxt is None:
                return None
            chain.append(nxt)
            cur = nxt
        return None

    def path_to_any(self, start, goals, max_links=40, max_turn=None):
        """앞으로 따라가며 goals 중 **가장 먼저 닿는** 것에서 멈춘다."""
        goals = set(goals)
        self.asked.append((start, tuple(sorted(goals))))
        if start in goals:
            return [start]
        chain, cur = [start], start
        for _ in range(max_links):
            nxt = NEXT.get(cur)
            if nxt is None:
                return None
            chain.append(nxt)
            if nxt in goals:
                return chain
            cur = nxt
        return None

    def chain_forward(self, start, max_links=80, max_turn=None):
        chain, cur = [start], start
        while len(chain) < max_links:
            cur = NEXT.get(cur)
            if cur is None or cur in chain:
                break
            chain.append(cur)
        return chain


def test_no_chase_while_target_is_on_the_current_route():
    """대상이 가는 길 위에 있으면 경로를 건드리지 않는다 — 지금까지의 추종 그대로다."""
    m = FakeMap()
    assert plan_chase(m, LOOP, 'L0', 'L2') is None
    assert m.asked == []                    # 길을 찾아보지도 않는다


def test_chase_lays_a_route_to_the_target_link_and_beyond():
    m = FakeMap()
    chain = plan_chase(m, LOOP, 'L0', 'B2', ChaseRules(ahead_links=2))
    # 자차 링크에서 대상 링크까지, 그리고 대상이 계속 갈 만큼 앞을 더 이어 둔다
    assert chain == ['L0', 'L1', 'B1', 'B2', 'B3']
    # 앞이 코스로 되돌아오면 거기서 멈춘다 — 같은 링크를 두 번 넣지 않는다
    assert (plan_chase(m, LOOP, 'L0', 'B2', ChaseRules(ahead_links=9))
            == ['L0', 'L1', 'B1', 'B2', 'B3', 'L2', 'L3'])
    # 앞을 이어 두지 않으면 대상 링크 끝에서 경로가 사라진다
    assert plan_chase(m, LOOP, 'L0', 'B2', ChaseRules(ahead_links=0)) == ['L0', 'L1', 'B1', 'B2']


def test_chase_refuses_a_route_that_goes_all_the_way_round():
    """**한 바퀴 도는 길은 추적이 아니다.**

    LinkMap 에 횡방향 간선이 없어서 대상이 옆 차로로 가면 BFS 가 「코스를 한 바퀴 돌아 옆
    차로로 복귀」하는 길을 낸다 — 2026-09-24 KIAPI 실측에서 21링크 코스의 옆 차로 40쌍 중
    19쌍이 27링크 · 5544 m 였다(코스 자체가 3691 m). 그 길을 따라가면 대상을 쫓는 게 아니라
    자차가 순찰을 한 바퀴 더 도는 동안 대상이 사라진다.
    """
    long_next = {f'K{i}': f'K{i + 1}' for i in range(30)}
    long_next['K30'] = 'FAR'

    class LongMap(FakeMap):
        def path_to(self, start, goal, max_links=40, max_turn=None):
            self.asked.append((start, goal))
            chain, cur = [start], start
            while cur != goal and len(chain) <= max_links:
                cur = long_next.get(cur)
                if cur is None:
                    return None
                chain.append(cur)
            return chain if cur == goal else None

    m = LongMap()
    # 30링크를 돌아야 닿는 대상 — 상한(12) 을 넘으니 코스를 유지한다
    assert plan_chase(m, ['K0', 'K1'], 'K0', 'FAR') is None
    # 상한을 넉넉히 주면 같은 길을 받아들인다 — 막는 것은 길이뿐이라는 확인
    assert plan_chase(m, ['K0', 'K1'], 'K0', 'FAR', ChaseRules(max_links=40)) is not None
    # 가까운 대상은 그대로 통과한다
    near = FakeMap()
    assert plan_chase(near, LOOP, 'L0', 'B2', ChaseRules(ahead_links=0)) == ['L0', 'L1', 'B1', 'B2']


def test_chase_gives_up_quietly_when_there_is_no_way():
    m = FakeMap()
    # 막다른 길에서는 어디로도 못 간다 — 대상이 반대편으로 갔다면 코스를 유지한다
    assert plan_chase(m, ['D'], 'D', 'L0') is None


def test_chase_is_off_when_disabled_or_inputs_missing():
    m = FakeMap()
    assert plan_chase(m, LOOP, 'L0', 'B2', ChaseRules(enabled=False)) is None
    assert plan_chase(m, LOOP, '', 'B2') is None         # 자차가 도로 밖이다
    assert plan_chase(m, LOOP, 'L0', '') is None         # 대상 차로를 모른다
    assert plan_chase(None, LOOP, 'L0', 'B2') is None    # 링크 맵을 못 읽었다


# ── 복귀 ───────────────────────────────────────────────────


def test_back_switches_to_the_patrol_course_once_on_it():
    m = FakeMap()
    assert plan_back(m, ['L0', 'L1', 'B1'], LOOP, 'L1') == (LOOP, 'patrol')


def test_back_does_nothing_when_already_on_the_patrol_course():
    m = FakeMap()
    assert plan_back(m, LOOP, LOOP, 'L1') is None


def test_back_lays_a_route_to_the_course_when_off_it():
    m = FakeMap()
    chain, kind = plan_back(m, ['L0', 'L1', 'B1', 'B2'], LOOP, 'B1')
    # 코스의 **가장 먼저 닿는** 링크까지 길을 낸다. 거기 닿으면 다음 틱에 코스로 바뀐다.
    assert kind == 'back' and chain[0] == 'B1'
    assert chain[-1] in LOOP
    assert not set(chain[:-1]) & set(LOOP), '코스에 닿는 순간 멈춰야 한다'


def test_back_does_not_insist_on_the_first_link_of_the_course():
    """**첫 링크만 노리면 갇힌다.**

    코스는 순환이라 어느 링크에 닿아도 올라탄 것이다. 그런데 목표를 patrol_chain[0] 하나로
    잡으면 그 링크가 뒤에 있을 때 길이 없다고 나온다 — 2026-09-24 KIAPI 실측에서 추적을 마친
    자차가 A219AR140076 에 갇혀 「순찰 코스로 가는 길이 없다」를 5 초마다 되풀이했다.

    여기서는 가지 B1→B2→B3 이 L2 로 되돌아온다. L0 은 그 앞으로 지나쳐 가야 닿는다.
    """
    m = FakeMap()
    chain, kind = plan_back(m, ['B1', 'B2'], LOOP, 'B1')
    assert kind == 'back'
    assert chain == ['B1', 'B2', 'B3', 'L2'], chain      # L0 까지 끌고 가지 않는다
    # 그리고 목표를 하나로 좁혀 묻지 않았다 — 코스 전체를 목표로 물었다.
    assert m.asked[-1] == ('B1', tuple(sorted(LOOP)))


def test_back_gives_up_when_there_is_no_way_home():
    m = FakeMap()
    assert plan_back(m, ['D'], LOOP, 'D') is None
    assert plan_back(m, LOOP, LOOP, '') is None
    assert plan_back(None, LOOP, LOOP, 'B1') is None
