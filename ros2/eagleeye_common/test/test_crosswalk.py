"""crosswalk — MGeo 횡단보도 폴리곤을 경로 위 거리로 옮긴다 (S15P21A205-165).

맵 데이터는 리포에 없어서 가짜 MGeo 맵을 임시 디렉터리에 만든다. 경로는 x 축을 따라 직선으로 둔다.
"""

import json

import pytest

from eagleeye_common.crosswalk import crosswalks, inside, load_polygons, near, summarize

SPACING = 0.5


def square(idx, cx, half=2.0, ref=None):
    """(cx, 0) 둘레 2·half 짜리 사각형 — 경로가 x 축을 지나므로 경로를 가로지른다."""
    pts = [[cx - half, -5.0, 0.0], [cx + half, -5.0, 0.0], [cx + half, 5.0, 0.0],
           [cx - half, 5.0, 0.0], [cx - half, -5.0, 0.0]]
    return {'idx': idx, 'points': pts, 'link_id_list': [], 'ref_crosswalk_id': ref}


@pytest.fixture
def map_dir(tmp_path):
    folder = tmp_path / 'CW'
    folder.mkdir()
    singles = [square('S1', 20.0), square('S2', 26.0),      # 사이 2 m 인 줄무늬 — 한 횡단보도다
               square('S3', 60.0)]                          # 따로 떨어진 횡단보도
    groups = [{'idx': 'CW1', 'single_crosswalk_list': ['S1', 'S2'],
               'ref_traffic_light_list': ['TL1']},          # 신호 있음
              {'idx': 'CW2', 'single_crosswalk_list': ['S3'], 'ref_traffic_light_list': []}]
    (folder / 'singlecrosswalk_set.json').write_text(json.dumps(singles), encoding='utf-8')
    (folder / 'crosswalk_set.json').write_text(json.dumps(groups), encoding='utf-8')
    return str(folder)


def line(metres=100.0):
    return [(x * SPACING, 0.0) for x in range(int(metres / SPACING))]


def test_load_polygons_marks_the_signalled_ones(map_dir):
    got = {idx: signal for idx, _, signal in load_polygons(map_dir)}
    assert got == {'S1': True, 'S2': True, 'S3': False}


def test_missing_files_are_not_an_error(tmp_path):
    assert load_polygons(str(tmp_path)) == []
    assert crosswalks(line(), SPACING, False, str(tmp_path)) == []


def test_route_crossings_become_spans_in_path_distance(map_dir):
    got = crosswalks(line(), SPACING, False, map_dir)
    assert len(got) == 2
    first, second = got
    # S1(18~22 m)과 S2(24~28 m)는 2 m 사이라 한 구간으로 합쳐진다. 신호는 하나라도 달렸으면 참
    assert (first.s, first.end) == (18.0, 27.5) and first.signal
    assert (second.s, second.end) == (58.0, 61.5) and not second.signal
    assert len(first.polys) == 2 and len(second.polys) == 1


def test_merge_gap_decides_whether_stripes_become_one(map_dir):
    # 사이가 2 m 라 기본값(3 m)에서는 합쳐지고, 1 m 로 좁히면 줄무늬마다 한 건이 된다
    assert len(crosswalks(line(), SPACING, False, map_dir, merge_gap_m=1.0)) == 3


def test_a_loop_passing_twice_gives_two_spans(map_dir):
    """순환 코스가 같은 횡단보도를 두 번 지나면 두 건이다 — 최솟값·최댓값으로 묶으면 안 된다."""
    there = [(x * SPACING, 0.0) for x in range(160)]            # 0 → 80 m
    back = [(80.0 - x * SPACING, 3.0) for x in range(160)]      # 80 → 0 m, 옆으로 3 m
    got = crosswalks(there + back, SPACING, True, map_dir)
    assert len(got) == 4
    # 갈 때 두 번, 올 때 두 번. 구간 길이가 코스 한 바퀴만큼 벌어지지 않는다
    assert [c.s for c in got[:2]] == [18.0, 58.0]
    assert all(c.end - c.s < 12.0 for c in got)
    assert got[2].s > 90.0 and got[3].s > got[2].s


def test_inside_and_near(map_dir):
    poly = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    assert inside(poly, 2.0, 2.0) and not inside(poly, 5.0, 2.0)
    # 변에서 margin 안이면 '건너려는 사람' 으로 본다
    assert near([poly], 5.0, 2.0, margin=1.5) and not near([poly], 7.0, 2.0, margin=1.5)
    assert near([poly], 2.0, 2.0, margin=0.0)


def test_summarize_is_short(map_dir):
    got = crosswalks(line(), SPACING, False, map_dir)
    assert summarize(got) == '18 m(신호) · 58 m'
    assert summarize([]) == ''


# ── 격자 · 캐시 (2026-09-26 — 상암에서 코스 하나에 2~3 s 걸리던 것) ──
def test_grid_lookup_matches_the_full_scan(tmp_path):
    """폴리곤 근처 칸만 보는 것이 경로 전체를 훑는 것과 같은 답을 내야 한다 — 굽은 경로 · 흩어진 폴리곤."""
    import math
    import random

    from eagleeye_common import crosswalk as cw

    rnd = random.Random(3)
    singles = []
    for k in range(200):
        cx, cy = rnd.uniform(-300, 300), rnd.uniform(-300, 300)
        w, h = rnd.uniform(1, 8), rnd.uniform(1, 8)
        singles.append({'idx': f'S{k}', 'points': [[cx - w, cy - h], [cx + w, cy - h], [cx + w, cy + h],
                                                    [cx - w, cy + h], [cx - w, cy - h]]})
    folder = tmp_path / 'RAND'
    folder.mkdir()
    (folder / 'singlecrosswalk_set.json').write_text(json.dumps(singles), encoding='utf-8')
    path = [(250 * math.cos(t / 400.0) + 30 * math.sin(t / 37.0), 250 * math.sin(t / 400.0)) for t in range(2600)]

    def full_scan(points, closed):
        found = []
        for idx, poly, signal in cw.load_polygons(str(folder)):
            xs, ys = [p[0] for p in poly], [p[1] for p in poly]
            box = (min(xs), min(ys), max(xs), max(ys))
            hits = [i for i, p in enumerate(points) if cw._in_box(box, *p) and cw.inside(poly, *p)]
            found += [cw.Crosswalk(lo * SPACING, hi * SPACING, idx, signal, [poly])
                      for lo, hi in cw._runs(hits, len(points), closed)]
        found.sort(key=lambda c: c.s)
        return cw._merge(found, cw.MERGE_GAP_M)

    for closed in (False, True):
        want = full_scan(path, closed)
        got = crosswalks(path, SPACING, closed, str(folder))
        assert [(c.s, c.end, c.idx) for c in got] == [(c.s, c.end, c.idx) for c in want]
        assert want, '경로가 폴리곤을 하나도 안 지나면 이 시험은 아무것도 보지 않는다'


def test_changed_map_file_is_read_again(tmp_path):
    """캐시는 파일 수정 시각으로 가른다 — 맵을 바꿔 끼우면 새 값을 읽어야 한다."""
    import os

    folder = tmp_path / 'CACHE'
    folder.mkdir()
    f = folder / 'singlecrosswalk_set.json'
    f.write_text(json.dumps([square('A', 20.0)]), encoding='utf-8')
    assert [p[0] for p in load_polygons(str(folder))] == ['A']
    f.write_text(json.dumps([square('B', 20.0), square('C', 60.0)]), encoding='utf-8')
    stat = os.stat(f)
    os.utime(f, ns=(stat.st_atime_ns, stat.st_mtime_ns + 10_000_000))
    assert [p[0] for p in load_polygons(str(folder))] == ['B', 'C']
