"""common 프로파일 — MORAI 경계 노드 (명세 §3.3-(2)).

    bash ros2/eagleeye_bringup/scripts/bringup.sh common [vehicle_id:=Ego] [grpc_endpoint:=127.0.0.1:7789]

제어권을 이 프로파일이 쥔다 — 뜨면서 AUTO_MODE · 기어 D, Ctrl+C 로 내리면 제동 → 기어 P · KEYBOARD 반납.
명세의 trajectory_sender(시나리오 파트)는 생기면 여기에 얹는다.
두 인자는 비우면 eagleeye_morai_io 파라미터 파일 값을 쓴다. 시뮬을 다른 서버에 두거나 조종할 액터 이름이
다를 때만 준다 — 관리 패널 · 시나리오 도구가 조종하는 차량(2번 이후)과 겹치지 않게 한다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ARGS = (
    ('vehicle_id', '조종할 MORAI 액터 이름. 비우면 파라미터 파일 값(Ego)'),
    ('grpc_endpoint', 'MORAI gRPC 주소. 비우면 파라미터 파일 값(127.0.0.1:7789)'),
    ('map_name', '신호 조회 MGeo 맵 — 판단 · 제어와 같아야 한다. 비우면 파라미터 파일 값(K-City)'),
    ('mgeo_dir', 'MGeo 데이터 디렉터리. 비우면 파라미터 파일 값'),
)


def generate_launch_description():
    morai_io = os.path.join(
        get_package_share_directory('eagleeye_morai_io'), 'launch', 'morai_io.launch.py')
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value='', description=desc) for name, desc in ARGS),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(morai_io),
            launch_arguments={name: LaunchConfiguration(name) for name, _ in ARGS}.items()),
    ])
