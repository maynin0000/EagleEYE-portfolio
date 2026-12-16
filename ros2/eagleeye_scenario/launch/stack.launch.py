# -*- coding: utf-8 -*-
"""스택 전체 — 순찰 통합 launch(인지 · MORAI 경계 · 판단 · 제어 · 관제 연동 · 영상) + 관리 페이지.

    ros2 launch eagleeye_scenario stack.launch.py route_code:=ROUTE_A comm:=false video:=false
    ros2 launch eagleeye_scenario stack.launch.py scenario:=false          # 관리 페이지 없이

**직접 부르지 말고 `ros2/scripts/stack.sh` 로 띄운다.** DDS 환경 · 사전 점검 · 빌드를 거기서 맞춘다 —
launch 안에서 RMW · CYCLONEDDS_URI 를 세팅하면 늦다(bringup.sh 설명).

두 launch 를 **고치지 않고 그대로 묶는다.** `eagleeye_bringup/eagleeye.launch.py` 는 순찰 파트 소유라 관리 페이지를
거기 얹지 않았다(S15P21A205-136). 인자는 따로 넘기지 않는다 — 명령줄 인자는 launch 전체의 설정이라 두 쪽이
**같은 이름을 같은 값으로** 읽는다. 겹치는 이름은 `map_name` 하나이고, 판단 · 제어 · 관리 페이지가 같은 맵을
봐야 하므로 겹치는 것이 맞다.

**맵 기본값은 상암이다.** 두 launch 의 기본이 다르고(K-City · KIAPI), 관제 지도는 상암으로 고정이다
(eagleeye.launch.py 설명). 여기서 먼저 선언해 두 쪽 기본값을 덮는다.

**관리 페이지의 `시작` 은 누르지 않아도 된다.** 순찰 루트 편집기(보내기 · 저장)는 시작 없이 돈다. 시작을 누르면
시나리오 노드가 차를 스폰하므로, 순찰 스택과 함께 띄울 때는 운용 모드를 `실제 시연` 으로 둔다 — `데이터 수집` 이면
시나리오 노드가 PATROL 을 gRPC 로 몰아 제어 노드와 싸운다(관리페이지-사용법 §3 운용 모드).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

DEFAULT_MAP = 'R_KR_PR_Sangam_NoBuildings'


def _include(package, launch_file, condition=None):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), condition=condition)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value=DEFAULT_MAP,
                              description='MGeo 맵 — 판단 · 제어 · 신호 조회 · 관리 페이지가 같은 값을 쓴다'),
        DeclareLaunchArgument('scenario', default_value='true',
                              description='관리 페이지(scenario_node · suspect_driver)를 함께 띄울지'),
        _include('eagleeye_bringup', 'eagleeye.launch.py'),
        _include('eagleeye_scenario', 'scenario.launch.py',
                 condition=IfCondition(LaunchConfiguration('scenario'))),
    ])
