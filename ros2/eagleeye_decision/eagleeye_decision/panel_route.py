"""관리 패널이 짠 순찰 경로를 받아 순찰 코스로 바꾼다. ROS 없이 돈다(S15P21A205-231).

관제는 순찰 시작 명령에 경로 번호(route_code)만 싣고, 그 번호의 실제 경로는 관리 패널(시나리오 노드)에서
짠다(docs/architecture/노드단위-아키텍처.md §4). 패널은 짠 경로를 **이 형식으로** 판단 노드에 보낸다 —
받는 쪽이 계약이고, 보내는 쪽(패널)이 여기에 맞춘다.

    토픽   /scenario/patrol_route · std_msgs/String(JSON)
    QoS    RELIABLE · TRANSIENT_LOCAL · depth 10 — 판단이 늦게 떠도 마지막 경로들을 받는다.
           발행 쪽이 기본(VOLATILE)이어도 받는다(판단이 두 가지로 구독한다). 다만 그러면 판단이 늦게 뜰 때 못 받는다
    본문   경로 하나  {"route_code": "ROUTE_A", "name": "상암 순찰로", "map_name": "R_KR_PR_Sangam_NoBuildings",
                        "link_path": ["A219AS318204", "A219AS318205", ...]}
           여럿      {"routes": [ {위와 같음}, ... ]}

    route_code  관제 patrol_routes.route_code 와 같은 번호(대소문자 무시). 순찰 시작 명령의 route_code 로 고른다
    link_path   MGeo 링크 번호를 **달리는 순서대로**. 출발 → 도착 한 방향이면 된다 — 도착에서 출발로 돌아오는
                길은 여기서 붙여 **순환으로 닫는다**(순찰은 한 바퀴를 계속 돈다). 이미 닫혀 있으면 그대로 쓴다
    map_name    판단 노드의 맵과 다르면 받지 않는다. 빼면 확인하지 않는다
    name        로그 · 관제에 보일 이름(빼도 된다)

**받지 않는 경로**(이유를 로그에 남기고 지금 코스를 유지한다)
    - 맵에 없는 링크
    - 이어지지 않는 이음매 — 앞 링크 끝에서 뒤 링크 시작까지 BRIDGE_MAX_LINKS 안의 길이 없으면. **옆 차로로
      건너뛰는 차선 변경이 여기 걸린다** — 우리 링크 맵에는 옆 차로 간선이 없다(route.LinkMap). 패널의 경유 경로
      모드는 차선 변경을 넣으므로, 순찰 경로는 차선 변경 없이 짠다
    - 도착에서 출발로 돌아오는 길이 CLOSE_MAX_LINKS 안에 없어 순환으로 닫을 수 없는 경로
    - 진행 방향이 MAX_SEAM_TURN_DEG 넘게 꺾이는 이음매(반대 차선을 문 것) — 그 자리를 차가 돌 수 없다
"""

import collections
import json

from eagleeye_common.route import MAX_SEAM_TURN_DEG

from .course_table import Course

TOPIC = '/scenario/patrol_route'

# 이어지지 않는 두 링크 사이를 메울 길의 링크 수 상한. 패널이 교차로 연결 링크 하나를 빠뜨린 정도는 메운다.
BRIDGE_MAX_LINKS = 6
# 도착에서 출발로 돌아와 순환을 닫을 길의 링크 수 상한. 코스 전환(판단 COURSE_SWITCH_MAX_LINKS)과 같다.
CLOSE_MAX_LINKS = 150

PanelRoute = collections.namedtuple('PanelRoute', 'code name map_name links')


def parse(text):
    """JSON 글 → [PanelRoute]. 읽을 수 없으면 ValueError."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'JSON 이 아니다 — {exc}') from exc
    items = data.get('routes') if isinstance(data, dict) and 'routes' in data else [data]
    if not isinstance(items, list) or not items:
        raise ValueError('경로가 없다')
    out = []
    for item in items:
        if not isinstance(item, dict):
            raise ValueError('경로가 JSON 객체가 아니다')
        code = str(item.get('route_code') or '').strip().upper()
        if not code:
            raise ValueError('route_code 가 없다')
        links = item.get('link_path')
        if not isinstance(links, list) or not links or not all(isinstance(x, str) and x for x in links):
            raise ValueError(f'{code}: link_path 가 링크 번호 목록이 아니다')
        out.append(PanelRoute(code, str(item.get('name') or code), str(item.get('map_name') or ''), list(links)))
    return out


def to_course(route, link_map, map_name):
    """PanelRoute → (Course, 메모 목록). 순찰 코스로 쓸 수 없으면 ValueError(이유).

    메모는 받으면서 고친 것(메운 이음매 · 닫은 길)이다 — 로그에 남긴다.
    """
    if route.map_name and route.map_name != map_name:
        raise ValueError(f'{route.code}: 맵 {route.map_name} 은 판단 맵 {map_name} 과 다르다')
    links = [x for i, x in enumerate(route.links) if i == 0 or x != route.links[i - 1]]    # 연달아 같은 링크
    missing = [x for x in links if x not in link_map.L]
    if missing:
        raise ValueError(f'{route.code}: 링크 {missing[:3]} 가 맵에 없다')
    notes = []
    chain = [links[0]]
    for nxt in links[1:]:
        chain += _bridge(link_map, chain[-1], nxt, BRIDGE_MAX_LINKS, route.code, notes)
    if len(set(chain)) != len(chain):
        raise ValueError(f'{route.code}: 같은 링크를 두 번 지난다 — 한 바퀴 순환으로 쓸 수 없다')
    # 순환으로 닫는다 — 마지막 링크 끝이 첫 링크 시작에 물리면 이미 닫혀 있다.
    if chain[0] not in link_map.successors(chain[-1], MAX_SEAM_TURN_DEG):
        back = link_map.path_to(chain[-1], chain[0], max_links=CLOSE_MAX_LINKS)
        if back is None:
            raise ValueError(f'{route.code}: 도착 {chain[-1]} 에서 출발 {chain[0]} 로 돌아오는 길이 '
                             f'{CLOSE_MAX_LINKS} 링크 안에 없다 — 순환으로 닫을 수 없다')
        tail = [x for x in back[1:-1] if x not in chain]
        if len(tail) != len(back) - 2:
            raise ValueError(f'{route.code}: 돌아오는 길이 경로와 겹친다 — 한 바퀴 순환으로 쓸 수 없다')
        chain += tail
        notes.append(f'도착 → 출발 {len(tail)} 링크를 붙여 순환으로 닫음')
    turn, a, b = link_map.worst_turn(chain, True)
    if turn > MAX_SEAM_TURN_DEG:
        raise ValueError(f'{route.code}: {a} → {b} 에서 {turn:.0f}° 꺾인다 — 반대 차선을 문 이음매라 돌 수 없다')
    return Course(route.code, route.name, chain), notes


def _bridge(link_map, a, b, max_links, code, notes):
    """a 뒤에 b 를 잇는 데 넣을 링크들(b 포함). 바로 이어지면 [b]."""
    if b in link_map.successors(a, MAX_SEAM_TURN_DEG):
        return [b]
    path = link_map.path_to(a, b, max_links=max_links)
    if path is None:
        raise ValueError(f'{code}: {a} → {b} 가 이어지지 않는다({max_links} 링크 안에 길이 없다) — '
                         '옆 차로로 건너뛰는 차선 변경이면 받지 않는다')
    notes.append(f'{a} → {b} 사이 {len(path) - 2} 링크를 메움')
    return path[1:]
