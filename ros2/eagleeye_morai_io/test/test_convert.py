"""convert — 제어 명령 정규화와 MORAI 단위 변환. 시뮬레이터 없이 본다(MORAI 메시지 타입은 필요)."""

import math
from types import SimpleNamespace

import pytest

from eagleeye_morai_io import convert

MAX_STEER = math.radians(35.58)


def test_sanitize_clamps_pedals_and_steering():
    assert convert.sanitize_command(1.5, -0.2, 1.0, MAX_STEER) == pytest.approx(
        (1.0, 0.0, MAX_STEER))
    assert convert.sanitize_command(0.3, 0.0, -1.0, MAX_STEER) == pytest.approx(
        (0.3, 0.0, -MAX_STEER))


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
def test_sanitize_rejects_non_finite(bad):
    # NaN 을 그대로 자르면 max(0, min(1, nan)) = 1.0 — 전 스로틀이 된다
    assert convert.sanitize_command(bad, 0.0, 0.0, MAX_STEER) is None
    assert convert.sanitize_command(0.0, bad, 0.0, MAX_STEER) is None
    assert convert.sanitize_command(0.0, 0.0, bad, MAX_STEER) is None


def test_front_steer_is_normalized_and_sign_flipped():
    # 조향각은 좌측 + rad, front_steer 는 -1~1 에 부호가 반대다
    assert convert.to_front_steer(MAX_STEER / 2, MAX_STEER) == pytest.approx(-0.5)
    assert convert.to_front_steer(-MAX_STEER, MAX_STEER) == pytest.approx(1.0)
    assert convert.to_front_steer(3 * MAX_STEER, MAX_STEER) == -1.0


def test_make_ctrl_cmd_uses_throttle_mode():
    cmd = convert.make_ctrl_cmd(0.4, 0.0, 0.1, MAX_STEER)
    # longl_cmd_type 을 안 넣으면 0 으로 나가 SIM 이 명령을 통째로 무시한다
    assert cmd.longl_cmd_type == convert.LONGL_THROTTLE
    assert (cmd.accel, cmd.brake) == pytest.approx((0.4, 0.0))
    assert cmd.front_steer == pytest.approx(-0.1 / MAX_STEER)


def test_ground_truth_units():
    status = SimpleNamespace(velocity=SimpleNamespace(x=5.0), heading=90.0,
                             angular_velocity=SimpleNamespace(z=180.0))
    assert convert.ego_speed(status) == 5.0                          # 이미 m/s
    assert convert.ego_heading_rad(status) == pytest.approx(math.pi / 2)
    assert convert.ego_yaw_rate(status) == pytest.approx(math.pi)     # deg/s → rad/s
    obj = SimpleNamespace(velocity=SimpleNamespace(x=36.0, y=0.0), heading=180.0)
    assert convert.object_speed(obj) == pytest.approx(10.0)           # km/h → m/s
    assert convert.object_heading_rad(obj) == pytest.approx(math.pi)


@pytest.mark.parametrize('value, expected', [(0, 0), (1, 1), (2, 2), (3, 3), (4, 0), (255, 0)])
def test_sanitize_turn_signal_turns_unknown_off(value, expected):
    assert convert.sanitize_turn_signal(value) == expected


@pytest.mark.parametrize('signal, expected', [(0, (0, 0)), (1, (1, 0)), (2, (2, 0)),
                                              (3, (0, 1)), (9, (0, 0))])
def test_make_lamps_splits_hazard_into_emergency(signal, expected):
    # ROS 2 Lamps 는 방향(0 · 1 · 2)과 비상을 따로 받는다 — 비상(3)을 turn_signal 에 넣지 않는다
    lamps = convert.make_lamps(signal)
    assert (lamps.turn_signal, lamps.emergency_signal) == expected
