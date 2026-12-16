#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""순찰 코스 표 → 관제 미리보기 자료(preview_points · 거리) — 백엔드에 넘길 것을 뽑는다(S15P21A205-231).

관제 지도는 백엔드 DB `patrol_routes.preview_points` 로 경로 선을 그린다. 지금 값은 링크 1~2 개를 잘라 둔 조각이라
실제로 도는 코스와 다르다(02_reference.sql 주석 'NOT the ROS driving paths'). 우리 코스 표
(eagleeye_decision/config/courses_<map>.yaml)의 chain 을 점으로 풀어 같은 형식으로 낸다.

    python3 ros2/scripts/export_courses.py                      # 표 요약 + JSON
    python3 ros2/scripts/export_courses.py --sql > courses.sql  # 백엔드 담당에게 넘길 UPDATE 문

**운영 DB 에 직접 넣지 않는다** — 백엔드 파트가 검토해 반영한다. 순환 코스는 첫 점을 끝에 한 번 더 붙여 선을 닫는다.
"""

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROS2 = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(ROS2, 'eagleeye_common'))
sys.path.insert(0, os.path.join(ROS2, 'eagleeye_decision'))

from eagleeye_common.route import DEFAULT_SPACING, LinkMap  # noqa: E402
from eagleeye_decision.course_table import CourseTable, default_path  # noqa: E402


def sample(points, every_m):
    """등간격 웨이포인트에서 every_m 마다 하나 — 첫 점은 늘 넣는다."""
    step = max(1, int(round(every_m / DEFAULT_SPACING)))
    return [points[i] for i in range(0, len(points), step)]


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--map', default='R_KR_PR_Sangam_NoBuildings')
    p.add_argument('--mgeo-dir', default='',
                   help='비우면 노드와 같은 순서로 찾는다(EAGLEEYE_MGEO_DIR → ros2/data/MgeoData → morai/MGeoData)')
    p.add_argument('--table', default='', help='비우면 eagleeye_decision/config/courses_<map>.yaml')
    p.add_argument('--every-m', type=float, default=50.0, help='미리보기 점 간격(m)')
    p.add_argument('--kph', type=float, default=12.0,
                   help='예상 시간을 낼 평균 속도(km/h) — 2026-09-26 상암 6 분 실측 11.3(신호 대기 포함)')
    p.add_argument('--sql', action='store_true', help='백엔드 patrol_routes UPDATE 문으로 낸다')
    args = p.parse_args()
    # Windows 에서 파일로 돌리면 stdout 이 cp949 라 '—' 같은 글자에서 죽는다 — SQL 이 빈 파일로 남았다(2026-09-26).
    sys.stdout.reconfigure(encoding='utf-8')

    table_path = args.table or default_path(os.path.join(ROS2, 'eagleeye_decision', 'config'), args.map)
    table = CourseTable.load(table_path, args.map)
    if not table.codes():
        sys.exit(f'코스 표가 비었다: {table_path}')
    lm = LinkMap(args.map, args.mgeo_dir or None)
    bad = table.check(lm)
    if bad:
        sys.exit('쓸 수 없는 코스: ' + ' · '.join(f'{k} ({v})' for k, v in bad.items()))

    out = []
    for code in table.codes():
        course = table.get(code)
        points = lm.to_points(course.chain, DEFAULT_SPACING, closed=True)
        preview = [[round(x, 2), round(y, 2)] for x, y in sample(points, args.every_m)]
        preview.append(preview[0])                  # 순환 — 선을 닫는다
        meters = sum(lm.length(x) for x in course.chain)
        out.append({'route_code': code, 'name': course.name, 'links': len(course.chain),
                    'meters': round(meters), 'minutes': max(1, round(meters / (args.kph / 3.6) / 60.0)),
                    'preview_map_name': args.map, 'preview_points': preview})

    if args.sql:
        print(f'-- 순찰 코스 미리보기 — ros2/scripts/export_courses.py 로 뽑음 (표 {os.path.basename(table_path)})')
        print('-- 우리 순찰차가 실제로 도는 코스다. 경로 번호 → 코스는 판단 노드 코스 표가 정한다.')
        for r in out:
            print(f"UPDATE patrol_routes SET preview_map_name = '{r['preview_map_name']}', "
                  f"estimated_distance_meters = {r['meters']}, estimated_duration_minutes = {r['minutes']}, "
                  f"preview_points = '{json.dumps(r['preview_points'], separators=(',', ':'))}'::jsonb "
                  f"WHERE route_code = '{r['route_code']}';")
        return
    for r in out:
        xs = [p[0] for p in r['preview_points']]
        ys = [p[1] for p in r['preview_points']]
        print(f"{r['route_code']:8s} {r['name']} · 링크 {r['links']} · {r['meters']} m · 약 {r['minutes']} 분 · "
              f"점 {len(r['preview_points'])} · x {min(xs):.0f}~{max(xs):.0f} · y {min(ys):.0f}~{max(ys):.0f}")
    print(json.dumps(out, ensure_ascii=False))


if __name__ == '__main__':
    main()
