"""launch 파일 — 세 프로파일이 만들어지고 명세 형식의 인자가 열려 있는지.

ROS(launch · launch_ros)와 설치된 eagleeye_* 패키지가 있어야 돈다 — 없으면 건너뛴다.
"""

import importlib.util
import os

import pytest

pytest.importorskip('launch')
pytest.importorskip('launch_ros')

LAUNCH_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch')


def load(profile):
    spec = importlib.util.spec_from_file_location(
        profile, os.path.join(LAUNCH_DIR, f'{profile}.launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    try:
        return module.generate_launch_description()
    except Exception as e:  # noqa: BLE001 — 설치 전이면 get_package_share_directory 가 던진다
        if type(e).__name__ == 'PackageNotFoundError':
            pytest.skip(str(e))
        raise


@pytest.mark.parametrize('profile, expected', [
    ('perception', {'bridge', 'profile'}),
    # 맵은 신호 조회용이다 — 판단 · 제어와 같은 맵을 받아야 한다(2026-09-26 상암).
    ('common', {'vehicle_id', 'grpc_endpoint', 'map_name', 'mgeo_dir'}),
    ('patrol', {'map_name', 'mgeo_dir', 'start_link'}),
])
def test_profile_arguments(profile, expected):
    names = {a.name for a in load(profile).get_launch_arguments()}
    assert expected <= names


def test_patrol_default_map_is_patrol_course():
    ld = load('patrol')
    defaults = {a.name: a.default_value for a in ld.get_launch_arguments()}
    assert ''.join(s.text for s in defaults['map_name']) == 'R_KR_PG_K-City'
