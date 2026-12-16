# -*- coding: utf-8 -*-
"""경로점 번호 -> 차선 정보.

MGeo 링크에는 차선 변경 가능 여부와 차선 폭이 들어 있는데, 경로를 점 목록으로
펴는 순간 그 연결이 끊긴다. 여기서 점 번호로 되찾을 수 있게 해 둔다.

**좌표로 가장 가까운 링크를 찾는 방법은 쓰지 않는다.** 나란한 차로가 3.5 m
간격이라 회피 중에 옆으로 벌어져 있으면 가장 가까운 링크가 옆 차선이 되고,
그 차선의 허가를 보고 또 옆으로 나갈 수 있다. 점 번호는 실제 위치가 아니라
기준 경로에 묶여 있어서 회피 중에도 흔들리지 않는다.

`reference/morai_standard` 의 `mgeo/lane_map.py` 와 규칙이 같다. **다만 이 파일은
byte 단위로 같지 않다** — 원본은 MGeo `class_defs` 객체(`link.can_move_left_lane`,
`link.get_left_lane_change_dst_link()`)를 받는데 우리 `graph.py` 는 `link_set.json`
을 직접 읽어 dict 로 들고 있다. `ad/` 의 아홉 모듈과 달리 원본 일치 테스트가
지켜 주지 못하므로, 원본이 바뀌면 여기를 손으로 맞춰야 한다.
"""
from collections import namedtuple

LaneInfo = namedtuple('LaneInfo', 'can_move_left can_move_right width ego_lane link_id')

# width_start 가 -1(자동 설정)이거나 0 인 링크를 만났을 때 쓸 값.
# KIAPI 는 274개 링크 전부 3.5 라 실제로 쓰이지는 않는다 (2026-09-15 실측).
DEFAULT_WIDTH = 3.5


class LaneMap:
    """경로점 번호로 그 지점의 차선 정보를 돌려준다."""

    def __init__(self, link_of_point, links, is_closed=False):
        """link_of_point 는 경로점과 길이가 같은 링크 id 목록이다."""
        self.link_of_point = list(link_of_point or [])
        self.is_closed = bool(is_closed)
        self._info = {}
        for link_id in set(self.link_of_point):
            link = links.get(link_id)
            if link is not None:
                self._info[link_id] = self._build(link, links)

    @classmethod
    def _build(cls, link, links):
        # 차선 변경 링크 위에서는 또 차선을 바꾸지 않는다.
        if link.get('is_lane_change'):
            return LaneInfo(False, False, cls._width(link),
                            link.get('ego_lane'), link['idx'])
        return LaneInfo(
            cls._can_move(link.get('can_move_left_lane'),
                          links.get(link.get('left_dst'))),
            cls._can_move(link.get('can_move_right_lane'),
                          links.get(link.get('right_dst'))),
            cls._width(link), link.get('ego_lane'), link['idx'])

    @staticmethod
    def _can_move(flag, destination):
        """MGeo 플래그를 그대로 믿지 않고 목적지 링크까지 확인한다.

        목적지가 없으면 갈 곳이 없는 것이고, 목적지가 반대 차로면 역주행이다.
        KIAPI 는 opp_traffic 이 274개 전부 False 라 지금은 걸리지 않지만, 맵이
        바뀌면 이 검사가 마지막 방어선이 된다.
        """
        if not flag or destination is None:
            return False
        return not destination.get('opp_traffic')

    @staticmethod
    def _width(link):
        widths = [w for w in (link.get('width_start'), link.get('width_end'))
                  if w and w > 0]
        return min(widths) if widths else DEFAULT_WIDTH

    def at(self, index):
        """점 하나의 차선 정보. 범위 밖이거나 링크를 모르면 None."""
        size = len(self.link_of_point)
        if size == 0:
            return None
        if self.is_closed:
            index %= size
        elif not 0 <= index < size:
            return None
        return self._info.get(self.link_of_point[index])

    def window(self, start_index, count):
        """[start, start+count) 구간 전체에 걸친 차선 정보.

        회피 램프가 국소 경로 전체(기본 100점 = 50 m)에 걸쳐 있으므로, 그 사이
        링크 중 하나라도 금지면 시작하지 말아야 한다. 폭은 가장 좁은 것을 쓴다.
        차선 번호와 링크 id 는 시작점 것을 남긴다.
        """
        head = self.at(start_index)
        if head is None:
            return None

        left, right, width = head.can_move_left, head.can_move_right, head.width
        for offset in range(1, max(1, count)):
            info = self.at(start_index + offset)
            if info is None:
                break
            left = left and info.can_move_left
            right = right and info.can_move_right
            width = min(width, info.width)

        return LaneInfo(left, right, width, head.ego_lane, head.link_id)
