"""eagleeye_morai_io launch — MORAI 경계 노드.

통합 실행은 eagleeye_bringup 의 common 프로파일이 이 파일을 include 한다(§3.3-(2)).
이 파일만 부르면 이 패키지만 뜬다.

**DDS 환경은 여기서 손대지 않는다.** RMW_IMPLEMENTATION 과 CYCLONEDDS_URI 는
launch 에서 세팅하면 늦다. eagleeye_bringup/scripts/bringup.sh · scripts/morai_io.sh 가 환경까지 맞춘다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# launch 인자 → 파라미터 이름. 실행 환경마다 바뀌는 것만 연다(시뮬 서버 주소 · 조종할 액터 · 맵) —
# 나머지는 파라미터 파일에서 고른다. 파라미터 이름에 점이 있어 인자 이름은 밑줄로 쓴다.
# **맵은 신호 조회가 쓴다** — 판단 · 제어와 다른 맵이면 신호 상태가 한 번도 안 와서 차가 첫 정지선
# 앞에 영영 선다(2026-09-26 상암 — 파라미터 파일 값 K-City 로 신호를 물었다).
OVERRIDABLE = {'vehicle_id': 'vehicle_id', 'grpc_endpoint': 'grpc.endpoint',
               'map_name': 'map_name', 'mgeo_dir': 'mgeo_dir'}


def _morai_io_node(context, *args, **kwargs):
    """파라미터 파일 위에 비어 있지 않은 인자만 얹는다 — 빈 값으로 덮으면 파일 값이 사라진다."""
    params = [LaunchConfiguration('params_file').perform(context)]
    overrides = {param: LaunchConfiguration(arg).perform(context)
                 for arg, param in OVERRIDABLE.items()}
    overrides = {k: v for k, v in overrides.items() if v}
    if overrides:
        params.append(overrides)
    return [Node(
        package='eagleeye_morai_io',
        executable='morai_io_node',
        name='morai_io_node',
        output='screen',
        emulate_tty=True,           # 없으면 상태 줄이 블록 버퍼링으로 몰아서 나온다
        parameters=params,
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('eagleeye_morai_io'), 'config', 'morai_io.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='eagleeye_morai_io 파라미터 파일 경로'),
        DeclareLaunchArgument('vehicle_id', default_value='',
                              description='조종할 MORAI 액터 이름. 비우면 파라미터 파일 값'),
        DeclareLaunchArgument('grpc_endpoint', default_value='',
                              description='MORAI gRPC 주소. 비우면 파라미터 파일 값'),
        DeclareLaunchArgument('map_name', default_value='',
                              description='신호 조회 MGeo 맵 — 판단 · 제어와 같아야 한다. 비우면 파라미터 파일 값'),
        DeclareLaunchArgument('mgeo_dir', default_value='',
                              description='MGeo 데이터 디렉터리. 비우면 파라미터 파일 값'),
        OpaqueFunction(function=_morai_io_node),
    ])
