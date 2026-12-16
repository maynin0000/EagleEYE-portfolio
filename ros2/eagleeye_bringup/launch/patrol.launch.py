"""patrol 프로파일 — 판단 · 제어 노드 (명세 §3.3-(2)).

    bash ros2/eagleeye_bringup/scripts/bringup.sh patrol [map_name:=R_KR_PG_K-City] [start_link:=<링크>]

순찰 경로 인자(map_name · mgeo_dir · start_link)를 두 노드에 한 번에 같게 준다 — 둘이 다르면 제어는
멀쩡히 따라가는데 판단이 이탈로 ABORT 한다. map_name 기본값은 순찰 코스인 K-City 다(패키지
파라미터 파일의 기본값은 KIAPI). 관제 연동(comm)도 여기서 함께 뜬다 — `comm:=false` 로 끌 수 있다(백엔드 없이 주행만 볼 때).

이 프로파일만 내렸다 올려도 센서 브리지 · MORAI 경계는 그대로다 — 그동안 경계 노드가 0.5 s 뒤 제동한다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROUTE_ARGS = (
    ('map_name', 'R_KR_PG_K-City', 'MGeo 맵 이름'),
    ('mgeo_dir', '', 'MGeo 데이터 디렉터리. 비우면 EAGLEEYE_MGEO_DIR → 조상 폴더의 data/MgeoData · morai/MGeoData'),
    ('start_link', '', '순찰 경로 시작 링크. 비우면 첫 pose 에서 진행 방향이 맞는 링크를 고른다'),
    ('route_code', '', '기동 코스 — 판단 코스 표의 관제 경로 번호(ROUTE_A …). 비우면 첫 pose 에서 코스를 만든다'),
    ('ai_alpha', '', 'AI 결합 계수 α — 비우면 decision.yaml(0.8). AI 를 붙일 때 낮춘다'),
    ('observe_risk', '', 'PATROL → OBSERVE 문턱 — 비우면 decision.yaml(25). 앞차를 그냥 쫓는 시연이면 낮춘다'),
    ('demo_chase', 'false', '시연용 추적 — 앞차를 곧장 TRACKING 으로 잡는다'),
    ('demo_hint', 'false', '시연 추적 힌트 — 시나리오가 지목한 SUSPECT 를 관찰 문턱 없이 추적한다'),
)


def _include(package, launch_file):
    """패키지 launch 를 범위를 나눠 include 한다.

    두 launch 가 같은 이름의 인자(params_file)를 기본값과 함께 선언한다. 범위를 나누지 않으면 먼저
    include 한 쪽의 기본값(decision.yaml)이 남아 제어 노드가 판단 노드 파라미터 파일을 읽는다.
    """
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={name: LaunchConfiguration(name) for name, _, _ in ROUTE_ARGS}.items())])


def _comm():
    """관제 연동 — 순찰 경로 인자를 쓰지 않으므로 따로 include 한다.

    백엔드가 없어도 노드는 뜨고 주행에 영향이 없다(comm_node 모듈 설명). 그래도 끄고 싶을 때가
    있어서(로그를 비우고 주행만 볼 때) `comm:=false` 를 둔다.
    """
    path = os.path.join(get_package_share_directory('eagleeye_comm'), 'launch', 'comm.launch.py')
    return GroupAction(scoped=True, condition=IfCondition(LaunchConfiguration('comm')), actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            'vehicle_code': LaunchConfiguration('vehicle_code'),
            'backend_url': LaunchConfiguration('backend_url'),
            'demo_monitor': LaunchConfiguration('demo_monitor'),
        }.items())])


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=desc)
          for name, default, desc in ROUTE_ARGS),
        DeclareLaunchArgument('comm', default_value='true', description='관제 연동 노드를 함께 띄울지'),
        DeclareLaunchArgument('vehicle_code', default_value='PV_001',
                              description='백엔드에 등록된 차량 코드'),
        DeclareLaunchArgument('backend_url', default_value='http://127.0.0.1:3000',
                              description='관제 백엔드 주소. 내부 토큰은 EAGLEEYE_INTERNAL_TOKEN 환경변수로 준다'),
        DeclareLaunchArgument('demo_monitor', default_value='false',
                              description='관제 표시 모의 AI — comm 이 시나리오 참값 프레임으로 주변 차량 정보 · 확정 사건을 낸다'),
        _include('eagleeye_decision', 'decision.launch.py'),
        _include('eagleeye_control', 'control.launch.py'),
        _comm(),
    ])
