"""RadarTracker · fuse — 유효 검출 · 근접 병합 · 프레임 간 번호 유지 · 속도 추정 · LiDAR 융합."""

import math
from types import SimpleNamespace as NS

import pytest

from eagleeye_perception.perception.radar_tracker import RadarTracker, fuse
from eagleeye_perception.perception.track import CLASS_VEHICLE, Track


def det(x, y, amplitude=10.0):
    return {'position': {'x': x, 'y': y}, 'amplitude': amplitude}


def test_only_positive_amplitude_inside_roi_is_valid():
    r = RadarTracker()
    slots = [det(20.0, 0.0, 10.0),       # 실제 탐지
             det(20.0, 1.0, 0.0),        # 빈 슬롯
             det(20.0, 2.0, -40.0),      # 무효 표식 — `if amplitude:` 로 거르면 통과한다
             det(120.0, 0.0, 10.0),      # x_range 100 밖
             det(20.0, 15.0, 10.0)]      # y_range ±12 밖
    assert r.merge(slots) == [(20.0, 0.0, 1)]
    # ROS 2 메시지 모양(속성)도 같은 결과
    msg = NS(position=NS(x=20.0, y=0.0), amplitude=10.0)
    assert r.merge([msg]) == [(20.0, 0.0, 1)]


def test_merge_averages_detections_closer_than_merge_dist():
    r = RadarTracker(merge_dist=2.0)
    groups = r.merge([det(20.0, 0.0), det(21.0, 0.5), det(40.0, 0.0)])
    assert len(groups) == 2
    assert groups[0][:2] == pytest.approx((20.5, 0.25)) and groups[0][2] == 2
    assert groups[1] == (40.0, 0.0, 1)


def test_track_ids_persist_and_velocity_is_estimated_between_frames():
    r = RadarTracker(velocity_alpha=0.4)
    first = r.detect([det(20.0, 0.0)], 0.0, 0.0, 0.0, now=0.0)
    assert len(first) == 1
    t = first[0]
    # 레이더 앞 20 m = 차량 앞 23.6 m(장착 3.6 m). 갓 나타나 속도 0 · confidence 0.4 · 번호는 1 부터
    assert (t.x, t.y) == pytest.approx((23.6, 0.0))
    assert (t.vx, t.vy, t.id, t.confidence, t.classification, t.source) == (
        0.0, 0.0, 1, 0.4, CLASS_VEHICLE, 'radar')

    second = r.detect([det(21.0, 0.0), det(60.0, 3.0)], 0.0, 0.0, 0.0, now=0.1)
    same = next(o for o in second if o.id == 1)
    assert same.vx == pytest.approx(10.0) and same.confidence == 0.9   # 0.1 s 에 1 m
    new = next(o for o in second if o.id != 1)
    assert new.id == 2 and new.confidence == 0.4


def test_too_fast_jump_is_a_new_object_not_a_match():
    r = RadarTracker(max_speed=60.0)
    r.detect([det(20.0, 0.0)], 0.0, 0.0, 0.0, now=0.0)
    out = r.detect([det(30.0, 0.0)], 0.0, 0.0, 0.0, now=0.1)      # 100 m/s — 오매칭
    assert out[0].id == 2 and out[0].vx == 0.0


def test_one_track_matches_at_most_one_detection():
    r = RadarTracker()
    r.detect([det(20.0, 0.0)], 0.0, 0.0, 0.0, now=0.0)
    out = r.detect([det(20.5, 0.0), det(20.5, 3.0)], 0.0, 0.0, 0.0, now=0.1)
    assert sorted(o.id for o in out) == [1, 2]                     # 번호가 중복되지 않는다


def test_map_transform_uses_ego_pose():
    r = RadarTracker()
    out = r.detect([det(10.0, 0.0)], 100.0, 200.0, math.pi / 2, now=0.0)
    assert (out[0].x, out[0].y) == pytest.approx((100.0, 213.6), abs=1e-6)


def test_fuse_keeps_radar_and_adds_only_far_lidar():
    radar = [Track(23.6, 0.0, source='radar')]
    lidar = [Track(24.0, 0.5, source='lidar'), Track(40.0, 0.0, source='lidar')]
    out = fuse(radar, lidar, match_dist=3.0)
    assert [o.source for o in out] == ['radar', 'lidar'] and out[1].x == 40.0


def test_fuse_carries_the_lidar_id_onto_the_paired_radar_track():
    """레이더 번호는 0.5~0.8 s 마다 새로 나고 LiDAR 번호는 수십 초를 산다 — 짝지으면 LiDAR 번호를 쓴다.

    2026-09-22 KIAPI 실측: 같은 앞차가 레이더가 보이는 프레임엔 레이더 번호, 놓친 프레임엔
    LiDAR 번호(#21, 37.5 s)로 나가 판단 노드가 70 s 동안 번호를 51 번 갈아탔다.
    """
    radar = [Track(23.6, 0.0, track_id=53, source='radar')]
    lidar = [Track(24.0, 0.5, track_id=21, source='lidar')]
    out = fuse(radar, lidar, match_dist=3.0)
    assert out[0] is radar[0] and out[0].id == 21 and out[0].source == 'radar'


def test_fuse_remembers_the_pair_while_lidar_misses_a_frame():
    """LiDAR 가 한두 프레임 놓쳐도 pair_hold_sec 안에는 같은 번호를 잇는다."""
    pairs = {}
    fuse([Track(23.6, 0.0, track_id=53, source='radar')], [Track(24.0, 0.5, track_id=21, source='lidar')],
         pairs=pairs, now=10.0)
    alone = fuse([Track(24.7, 0.0, track_id=53, source='radar')], [], pairs=pairs, now=10.4)
    assert alone[0].id == 21                                        # 레이더만 보여도 #21
    late = fuse([Track(26.0, 0.0, track_id=53, source='radar')], [], pairs=pairs, now=11.6)
    assert late[0].id == 53                                         # 1 s 넘게 못 봤으면 잊는다


def test_fuse_does_not_rename_without_pair_memory():
    out = fuse([Track(23.6, 0.0, track_id=53, source='radar')], [])
    assert out[0].id == 53


def test_fuse_takes_lidar_velocity_when_the_radar_mate_is_fresh():
    """막 생긴 레이더 트랙(confidence 0.4)은 속도가 0 이다 — 그대로 내면 앞차가 한 프레임 '멈춘' 것이 된다."""
    fresh = Track(23.6, 0.0, 0.0, 0.0, track_id=53, source='radar', confidence=0.4)
    lidar = [Track(24.0, 0.5, 11.0, 0.0, track_id=21, source='lidar')]
    out = fuse([fresh], lidar, match_dist=3.0)
    assert out[0].id == 21 and (out[0].vx, out[0].vy) == (11.0, 0.0)
    # 이미 짝을 맞춘 레이더 트랙(0.9)의 속도는 레이더 값 그대로다
    steady = Track(23.6, 0.0, 10.5, 0.0, track_id=53, source='radar', confidence=0.9)
    out = fuse([steady], lidar, match_dist=3.0)
    assert out[0].vx == 10.5
