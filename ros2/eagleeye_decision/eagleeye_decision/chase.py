"""추적 경로 — 대상이 순찰 코스를 벗어나면 따라갈 길을 다시 낸다. ROS 없이 돈다(S15P21A205-163).

지금까지 추종(FOLLOW)은 **종방향 속도 상한만** 바꿨다. 횡방향은 순찰 경로 그대로라 대상이 교차로에서 다른 방향으로
빠지면 자차는 코스를 계속 돌고, 대상은 추종 범위(경로 앞 80 m · 옆 5 m) 밖으로 나가 5 초 뒤 SAFE-05 로 ABORT 됐다.

  추적 경로   대상이 올라간 링크가 지금 경로에 없다 → 자차 링크에서 대상 링크까지 최단 chain + 그 앞 ahead_links
  복귀 경로   추적이 끝났다 → 자차가 코스 위면 코스로, 아니면 코스 첫 링크까지 chain

**경로는 좌표가 아니라 링크 번호 목록(chain)으로 주고받는다.** 판단 노드와 제어 노드는 각자 MGeo 에서 경로를
만들기 때문에(route.plan_route) 둘이 다른 경로를 보면 제어는 멀쩡히 따라가는데 판단이 경로 이탈로 ABORT 한다.
같은 chain 을 같은 route.build_chain 에 넣어야 글자 그대로 같은 경로가 된다.
"""

import dataclasses


@dataclasses.dataclass(frozen=True)
class ChaseRules:
    enabled: bool = True
    # 대상 링크 뒤로 이만큼 더 이어 둔다. 대상 링크에서 끊으면 그 끝에서 경로가 사라진다 —
    # 대상이 계속 가는 동안 자차가 따라갈 길이 남아 있어야 한다.
    ahead_links: int = 6
    # 같은 대상 링크를 이만큼(초) 안에 다시 보면 길을 또 찾지 않는다. 길이 없어서 실패한 경우를
    # 매 틱 되풀이하지 않기 위한 값이다 — 대상이 링크를 옮기면 그 즉시 다시 찾는다.
    retry_sec: float = 1.0
    # **이보다 긴 길은 추적이 아니다.** LinkMap 에는 횡방향 간선이 없다(route.py 의 out 은
    # from_node 로만 잇고, link_set.json 의 left/right_lane_change_dst_link_idx 를 읽지 않는다).
    # 그래서 대상이 **옆 차로**로 가면 BFS 가 「코스를 한 바퀴 돌아 옆 차로로 복귀」하는 길을
    # 낸다 — 2026-09-24 KIAPI 실측에서 21링크 코스의 옆 차로 40쌍 중 19쌍이 27링크 · 5544 m
    # (코스 3691 m 보다 길다)였다. 그 길을 따라가면 대상을 쫓는 게 아니라 자차가 순찰을 한 바퀴
    # 더 도는 동안 대상이 사라진다. 진짜 추적(교차로에서 갈라지는 가지)은 실측에서 7링크 · 612 m
    # 였다. **옆 차로 추적은 이 상한으로 막히는 게 아니라 아직 못 하는 것이다** — 고치려면
    # LinkMap 에 횡방향 간선을 넣거나, 경로 대신 차선 변경 요청으로 처리해야 한다.
    max_links: int = 12
    # 새 대상 링크가 이만큼(초) 이어져야 길을 다시 낸다(S15P21A205-238). 대상이 차로 경계를 따라가거나 사행하면 가장 가까운
    # 링크가 틱마다 바뀐다 — 참값 대상으로 30 s 에 15 번 다시 깔았고, 깔 때마다 경로가 옆으로 2~5 m 옮겨져 조향이 끝까지
    # 꺾였다(2026-09-27 상암 sc_test6). 0 이면 곧바로 낸다.
    confirm_sec: float = 0.5
    # 대상 링크가 지금 경로 링크의 옆 차로(이만큼 칸까지)면 길을 다시 내지 않는다 — 같은 도로다. 옆 차로 따라가기는 제어가
    # 대상 옆 거리로 한다(control_node._chase_lane_tick). 옆 차로로 가는 길은 차로 변경 가상 링크(`X-Y`)를 타 경로가 비스듬히
    # 옆 차로로 넘어가 버린다. 0 이면 같은 링크만 본다.
    same_road_lanes: int = 2


def real_link(link_map, link):
    """차로 변경 가상 링크(`X-Y` — X 시작에서 옆 차로 Y 끝으로 긋는 두 점짜리 링크) → 본 링크 X. 그 밖은 그대로.

    가상 링크는 차로 경계 둘레에서 가장 가까운 링크로 잡히기 쉽다. 그것을 대상 링크로 쓰면 경로가 옆 차로로 비스듬히
    넘어가게 깔린다.
    """
    if not link or '-' not in link:
        return link
    head = link.split('-', 1)[0]
    return head if link_map is None or head in link_map.L else link


def lane_neighbors(link_map, link, depth):
    """link 와 그 옆 차로(좌우 lane_change_dst 를 depth 칸까지) 링크 집합."""
    seen, edge = {link}, [link]
    for _ in range(max(0, int(depth))):
        nxt = []
        for lid in edge:
            data = link_map.L.get(lid) or {}
            for key in ('left_lane_change_dst_link_idx', 'right_lane_change_dst_link_idx'):
                other = data.get(key)
                if other and other not in seen:
                    seen.add(other)
                    nxt.append(other)
        edge = nxt
    return seen


def on_route(link_map, chain, link, cfg=ChaseRules()):
    """대상 링크가 지금 경로 위 — 경로 링크이거나 그 옆 차로(same_road_lanes 칸까지) — 인가."""
    if not chain or not link:
        return False
    if link in chain:
        return True
    if link_map is None or cfg.same_road_lanes <= 0:
        return False
    return bool(lane_neighbors(link_map, link, cfg.same_road_lanes) & set(chain))


def plan_chase(link_map, chain, ego_link, target_link, cfg=ChaseRules()):
    """대상까지 따라갈 chain. 따라갈 필요가 없거나 길이 없으면 None.

    link_map 은 route.LinkMap. chain 은 지금 따라가는 링크 목록이다.
    """
    if not cfg.enabled or link_map is None or not chain or not ego_link or not target_link:
        return None
    if target_link in chain:
        return None                         # 이미 가는 길 위에 있다
    found = link_map.path_to(ego_link, target_link)
    if found is None:
        return None
    if len(found) > cfg.max_links:
        return None                         # 한 바퀴 도는 길이다 — ChaseRules.max_links 주석 참고
    return _extend(link_map, found, target_link, cfg.ahead_links)


def plan_back(link_map, chain, patrol_chain, ego_link, max_links=40):
    """추적이 끝났다 — 돌아갈 (chain, 종류). 그대로 두면 되면 None.

    코스 위에 있으면 순찰 코스를 그대로 다시 쓴다. 코스 밖이면 **코스의 아무 링크까지** 길을
    낸다 — 거기 닿으면 다음 틱에 코스로 바뀐다.

    **첫 링크 하나만 노리지 않는다.** 코스는 순환이라 어느 링크에 닿아도 올라탄 것인데,
    목표를 `patrol_chain[0]` 으로 잡으면 그 링크가 뒤에 있을 때 길이 없다고 나온다.
    2026-09-24 KIAPI 실측 — 추적을 마친 자차가 A219AR140076 에 갇혀 「순찰 코스로 가는 길이
    없다」를 5 초마다 되풀이했다. 추적 경로는 끝이 있는 길이라 그 끝에서 경로가 사라진다.

    `max_links` 는 낼 길의 링크 수 상한이다. 추적 뒤 복귀는 40 이면 되지만, 관제가 고른 다른 순찰 코스로
    갈아탈 때는 더 멀다(판단 노드 COURSE_SWITCH_MAX_LINKS).
    """
    if link_map is None or not patrol_chain or not ego_link:
        return None
    if ego_link in patrol_chain:
        return (list(patrol_chain), 'patrol') if list(chain) != list(patrol_chain) else None
    found = link_map.path_to_any(ego_link, patrol_chain, max_links=max_links)
    return None if found is None else (found, 'back')


def _extend(link_map, chain, tail, ahead_links):
    """chain 끝에서 앞으로 더 이어 붙인다. 이미 들어 있는 링크를 만나면 거기서 멈춘다."""
    out = list(chain)
    if ahead_links > 0:
        for nxt in link_map.chain_forward(tail, max_links=ahead_links)[1:]:
            if nxt in out:
                break
            out.append(nxt)
    return out
