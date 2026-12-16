"""관제 순찰 경로(route_code) → 우리 순찰 코스(링크 chain) 표. ROS 없이 돈다(S15P21A205-231).

관제는 순찰 시작 명령에 **경로 번호만** 싣는다(`route_code` — ROUTE_A · ROUTE_B …). 그 번호에 맞는 실제 주행
경로는 **로직 서버, 곧 우리가 든다**(명세 14 API 계약 · backend/src/routes/patrolRoutes.ts). 백엔드 DB 의
`preview_points` 는 지도에 그리는 조각일 뿐 주행 경로가 아니다 — 링크 1~2 개를 잘라 둔 것이고, 상암에서 5 개
가운데 넷은 순환이 안 되거나 자차 도로망 밖이다(2026-09-26 확인).

표는 맵마다 한 파일이다 — `config/courses_<map_name>.yaml`.

    map_name: R_KR_PR_Sangam_NoBuildings
    courses:
      ROUTE_A:
        name: 상암 A — 현장 확인 순환 3.7 km
        chain: [A219AS318204, A219AS318205, ...]

**좌표가 아니라 chain 을 적는다.** 판단과 제어는 같은 chain 을 같은 build_chain 에 넣어 글자 그대로 같은
경로를 만든다(route.build_chain 설명). chain 은 **순환**이어야 한다 — 마지막 링크의 끝이 첫 링크의 시작에
물린다. 표를 읽을 때 LinkMap 으로 이어짐까지 확인한다(`check`).

관리 패널(시나리오 노드)의 프리셋은 SUSPECT 시나리오를 정한다. 같은 route_code 를 /comm/command 로 받아
프리셋을 고르는 것은 그쪽 일이다(docs/architecture/노드단위-아키텍처.md §4 ④).
"""

import collections
import os

import yaml

Course = collections.namedtuple('Course', 'code name chain')


class CourseTable:
    """route_code → Course. 파일이 없으면 빈 표다 — 순찰은 지금처럼 첫 위치에서 코스를 만든다."""

    def __init__(self, map_name, courses=()):
        self.map_name = map_name
        self.courses = {c.code: c for c in courses}

    @classmethod
    def load(cls, path, map_name):
        """yaml 파일 → 표. 파일이 없으면 빈 표. 형식이 틀리면 ValueError — 조용히 넘기면 관제가 고른 경로를
        모른 채 달린다."""
        if not path or not os.path.isfile(path):
            return cls(map_name)
        try:
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
        except yaml.YAMLError as exc:
            raise ValueError(f'{path}: yaml 을 읽을 수 없다 — {exc}') from exc
        if not isinstance(data, dict):
            raise ValueError(f'{path}: 최상위가 표가 아니다')
        if data.get('map_name') != map_name:
            raise ValueError(f"{path}: map_name {data.get('map_name')!r} 이 판단 맵 {map_name!r} 과 다르다")
        courses = []
        for code, body in (data.get('courses') or {}).items():
            if not isinstance(body, dict):
                raise ValueError(f'{path}: {code} 가 표가 아니다')
            chain = body.get('chain')
            if not isinstance(chain, list) or not chain or not all(isinstance(x, str) and x for x in chain):
                raise ValueError(f'{path}: {code} 의 chain 이 링크 번호 목록이 아니다')
            courses.append(Course(str(code).strip().upper(), str(body.get('name') or code), list(chain)))
        return cls(map_name, courses)

    def get(self, code):
        return self.courses.get((code or '').strip().upper())

    def add(self, course):
        """코스를 올린다 — 같은 번호가 있으면 덮는다(관리 패널이 보낸 경로가 파일보다 우선이다). 덮었으면 True."""
        replaced = course.code in self.courses
        self.courses[course.code] = course
        return replaced

    def codes(self):
        return sorted(self.courses)

    def check(self, link_map):
        """이 맵에서 못 쓰는 코스 → {code: 이유}. 링크가 없거나 순환으로 이어지지 않으면 쓰지 않는다."""
        bad = {}
        for code, c in self.courses.items():
            missing = [x for x in c.chain if x not in link_map.L]
            if missing:
                bad[code] = f'링크 {missing[:3]} 가 맵에 없다'
                continue
            ring = c.chain + c.chain[:1]
            broken = next((f'{a} → {b}' for a, b in zip(ring, ring[1:])
                           if b not in link_map.successors(a)), None)
            if broken:
                bad[code] = f'{broken} 가 이어지지 않는다(순환이 아니다)'
        return bad


def default_path(share_config_dir, map_name):
    """판단 패키지 설정 폴더의 이 맵 표 경로."""
    return os.path.join(share_config_dir, f'courses_{map_name}.yaml')
