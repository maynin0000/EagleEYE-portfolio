"""traffic_light — MGeo 신호 · 교차로 제어기 파일 → 경로 위 정지선. ROS · 실제 맵 없이 본다."""

import json

import pytest

from eagleeye_common import traffic_light as tl


class _Links:
    """route.LinkMap 에서 stop_lines 가 쓰는 것(L · length)만."""

    def __init__(self, spec):
        self.L = {lid: {'related_signal': turn} for lid, _, turn in spec}
        self._length = {lid: length for lid, length, _ in spec}

    def length(self, lid):
        return self._length[lid]


def test_colors_match_traffic_light_msg():
    msg = pytest.importorskip('eagleeye_msgs.msg')
    light = msg.TrafficLight
    assert (tl.RED, tl.YELLOW, tl.GREEN, tl.LEFT) == (
        light.COLOR_RED, light.COLOR_YELLOW, light.COLOR_GREEN, light.COLOR_LEFT)


def test_car_lights_by_link_reads_only_car_lights(tmp_path):
    (tmp_path / 'traffic_light_set.json').write_text(json.dumps([
        {'idx': 'C1', 'type': 'car', 'link_id_list': ['A', 'B']},
        {'idx': 'P1', 'type': 'pedestrian', 'link_id_list': ['X']},
        {'idx': 'B1', 'type': 'bus', 'link_id_list': ['Y']},
    ]), encoding='utf-8')
    assert tl.car_lights_by_link(str(tmp_path)) == {'A': 'C1', 'B': 'C1'}
    assert tl.car_lights_by_link(str(tmp_path / 'none')) == {}


def test_intersection_ids(tmp_path):
    (tmp_path / 'intersection_controller_set.json').write_text(json.dumps([
        {'idx': 'IntTL1', 'TL': [['C1'], ['C2']]}, {'idx': 'IntTL2', 'TL': [['C3']]},
    ]), encoding='utf-8')
    assert tl.intersection_ids(str(tmp_path)) == ['IntTL1', 'IntTL2']
    assert tl.intersection_ids(str(tmp_path / 'none')) == []


def test_stop_lines_are_at_the_start_of_signalled_links():
    links = _Links([('L0', 100.0, None), ('L1', 30.0, 'left'), ('L2', 50.0, None),
                    ('L3', 20.0, 'right_unprotected')])
    stops = tl.stop_lines(links, ['L0', 'L1', 'L2', 'L3'], {'L1': 'C1', 'L3': 'C2', 'ZZ': 'C9'})
    assert stops == [tl.StopLine(100.0, 'C1', 'L1', 'left'),
                     tl.StopLine(180.0, 'C2', 'L3', 'right_unprotected')]


def test_link_without_related_signal_has_empty_turn():
    links = _Links([('L0', 10.0, None)])
    assert tl.stop_lines(links, ['L0'], {'L0': 'C1'})[0].turn == ''


def test_car_light_ids(tmp_path):
    (tmp_path / 'traffic_light_set.json').write_text(json.dumps([
        {'idx': 'C2', 'type': 'car'}, {'idx': 'P1', 'type': 'pedestrian'}, {'idx': 'C1', 'type': 'car'},
    ]), encoding='utf-8')
    assert tl.car_light_ids(str(tmp_path)) == ['C1', 'C2']
    assert tl.car_light_ids(str(tmp_path / 'none')) == []
