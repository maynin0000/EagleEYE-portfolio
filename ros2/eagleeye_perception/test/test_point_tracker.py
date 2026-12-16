"""PointTracker · IdAllocator — 번호 유지 · 속도 추정(첫 짝은 위치 변화 그대로) · 예측 짝짓기 · 잠깐 빠진 물체 · 번호 공유 (S15P21A205-132)."""

import pytest

from eagleeye_perception.perception.point_tracker import IdAllocator, PointTracker


def test_first_frame_gives_new_numbers_without_velocity():
    tracker = PointTracker()
    out = tracker.update([(10.0, 0.0), (20.0, 5.0)], now=0.0)
    assert [(o[4], o[5]) for o in out] == [(False, 1), (False, 2)]
    assert all(o[2] == 0.0 and o[3] == 0.0 for o in out)


def test_first_match_takes_raw_velocity_then_filters():
    tracker = PointTracker(velocity_alpha=0.4)
    tracker.update([(10.0, 0.0)], now=0.0)
    (x, y, vx, vy, matched, number), = tracker.update([(11.0, 0.0)], now=0.1)   # 0.1 s 에 1 m — 첫 짝은 그대로
    assert (matched, number) == (True, 1)
    assert (vx, vy) == pytest.approx((10.0, 0.0))
    (_, _, vx, _, _, _), = tracker.update([(12.5, 0.0)], now=0.2)               # 15 m/s — 다음부터 저역통과
    assert vx == pytest.approx(0.4 * 15.0 + 0.6 * 10.0)


def test_one_track_matches_only_one_point_and_numbers_do_not_repeat():
    tracker = PointTracker()
    tracker.update([(10.0, 0.0)], now=0.0)
    out = tracker.update([(10.5, 0.0), (10.5, 1.0)], now=0.1)
    assert sorted(o[5] for o in out) == [1, 2]


def test_too_fast_jump_is_a_new_object():
    tracker = PointTracker(max_speed=60.0)
    tracker.update([(10.0, 0.0)], now=0.0)
    (_, _, vx, _, matched, number), = tracker.update([(20.0, 0.0)], now=0.1)   # 100 m/s
    assert (matched, number, vx) == (False, 2, 0.0)


def test_prediction_follows_a_fast_car_between_long_frames():
    # 20 m/s 로 달리는 차 · LiDAR 0.2 s 간격 → 한 프레임에 4 m. 예측 없이 3 m 안에서 찾으면 놓친다
    plain = PointTracker(match_dist=3.0)
    predicted = PointTracker(match_dist=3.0, predict=True, velocity_alpha=1.0)
    for tracker in (plain, predicted):
        tracker.update([(0.0, 0.0)], now=0.0)
        tracker.update([(2.0, 0.0)], now=0.1)            # 첫 짝(2.0 m) — 속도 20 m/s 가 붙는다
    assert plain.update([(6.0, 0.0)], now=0.3)[0][4] is False
    assert predicted.update([(6.0, 0.0)], now=0.3)[0][4] is True


def test_short_gap_keeps_number_when_hold_is_set_but_is_not_reported():
    held = PointTracker(hold_sec=0.5)
    held.update([(10.0, 0.0)], now=0.0)
    assert held.update([], now=0.2) == []                 # 빠진 프레임 — 기억만 한다
    (_, _, vx, _, matched, number), = held.update([(10.5, 0.0)], now=0.4)
    assert (matched, number) == (True, 1) and vx == pytest.approx(0.5 / 0.4)   # 첫 짝이라 위치 변화 그대로

    forgotten = PointTracker(hold_sec=0.5)
    forgotten.update([(10.0, 0.0)], now=0.0)
    forgotten.update([], now=0.2)
    assert forgotten.update([(10.5, 0.0)], now=0.8)[0][5] == 2   # 0.8 s 뒤 — 새 번호


def test_without_hold_a_missed_frame_forgets_the_track():
    tracker = PointTracker()
    tracker.update([(10.0, 0.0)], now=0.0)
    tracker.update([], now=0.1)
    assert tracker.update([(10.0, 0.0)], now=0.2)[0][5] == 2


def test_shared_allocator_keeps_numbers_unique_across_sensors():
    ids = IdAllocator()
    radar = PointTracker(ids=ids)
    lidar = PointTracker(ids=ids, predict=True)
    numbers = [o[5] for o in radar.update([(10.0, 0.0), (30.0, 0.0)], now=0.0)]
    numbers += [o[5] for o in lidar.update([(10.0, 0.0)], now=0.0)]
    assert numbers == [1, 2, 3]


def test_same_timestamp_does_not_divide_by_zero():
    tracker = PointTracker(hold_sec=1.0)
    tracker.update([(10.0, 0.0)], now=1.0)
    out = tracker.update([(10.0, 0.0)], now=1.0)
    assert out[0][4] is False
