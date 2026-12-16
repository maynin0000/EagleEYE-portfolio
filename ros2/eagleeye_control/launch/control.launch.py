"""eagleeye_control 단독 실행용 launch.

통합 실행은 eagleeye_bringup 의 patrol 프로파일이 이 파일을 include 한다(§3.3-(2)).
이 파일만 부르면 이 패키지만 뜬다. 인지 스택(sensor_bridge · perception_node)은
perception 프로파일이 띄운다.

**DDS 환경은 여기서 손대지 않는다.** RMW_IMPLEMENTATION 과 CYCLONEDDS_URI 를
launch 에서 세팅해도 이미 뜬 rclpy 와 CLI 에는 늦다. 준비된 셸에서 부를 것 —
eagleeye_bringup/scripts/bringup.sh · scripts/control.sh 가 환경까지 맞춰 주고,
손으로 볼 때는 env.sh 를 source 한다.
비워 두면 fastrtps 로 떨어져 노드가 서로를 못 본다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 인자로 열어 두는 파라미터. 실행할 때마다 바뀌는 것은 순찰 경로를 정하는 이 셋뿐이고,
# 나머지(제어 주기·전송 경로·판단 타임아웃)는 파라미터 파일에서 고르는 값이다.
# 판단 노드(decision.launch.py)에도 같은 값을 준다.
#
# 이름은 control_node 가 declare_parameter 로 선언한 것과 글자 그대로 같아야
# 한다. 선언되지 않은 이름을 주면 오류 없이 조용히 무시된다.
OVERRIDABLE = ('map_name', 'mgeo_dir', 'start_link')


def _control_node(context, *args, **kwargs):
    """파라미터 파일 위에 비어 있지 않은 인자만 얹는다.

    Node(parameters=[...]) 는 뒤의 항목이 앞을 덮는다. 인자를 빈 값인 채로
    그대로 얹으면 파라미터 파일의 map_name 이 '' 로 덮여 MGeo 경로가
    `<mgeo_dir>//link_set.json` 이 되고, 경로 생성이 FileNotFoundError 로
    떨어진다. 그래서 값이 있는 것만 골라 넣는다.
    """
    params = [LaunchConfiguration('params_file').perform(context)]
    overrides = {name: LaunchConfiguration(name).perform(context)
                 for name in OVERRIDABLE}
    overrides = {k: v for k, v in overrides.items() if v}
    # 시연용 추적 — 추월을 끈다. 대상을 잠깐 놓친 사이 추월이 앞차를 느린 차로 보고 앞질러, 쫓는 그림이
    # 무너졌다(2026-09-25 KIAPI 실측). 대상의 칼치기는 driving/chase_lane.py 가 따른다.
    if LaunchConfiguration('demo_chase').perform(context).lower() in ('1', 'true', 'yes'):
        overrides['overtake.enabled'] = False
    # 시연 추적 힌트 — 추적 대상을 SUSPECT 참값 위치로 확인한다(판단 쪽 demo_hint 와 같이 준다).
    if LaunchConfiguration('demo_hint').perform(context).lower() in ('1', 'true', 'yes'):
        overrides['chase_lock.suspect_fix'] = True
    if overrides:
        params.append(overrides)

    return [Node(
        package='eagleeye_control',
        executable='control_node',
        name='control_node',
        output='screen',
        # emulate_tty 가 없으면 파이썬 stdout 이 블록 버퍼링으로 묶인다. 이
        # 노드가 매초 찍는 상태 한 줄이 수십 줄씩 몰아서 나와, 어느 시점에
        # 무엇을 보고 돌았는지 읽을 수 없게 된다.
        emulate_tty=True,
        parameters=params,
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('eagleeye_control'), 'config', 'control.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('demo_chase', default_value='false',
                              description='시연용 추적 — 추월을 끈다(판단 쪽 demo_chase 와 같이 준다)'),
        DeclareLaunchArgument('demo_hint', default_value='false',
                              description='시연 추적 힌트 — 추적 대상을 SUSPECT 참값 위치로 확인한다(판단 쪽 demo_hint 와 같이 준다)'),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='eagleeye_control 파라미터 파일 경로',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description='MGeo 맵 이름. 비우면 파라미터 파일 값을 쓴다',
        ),
        DeclareLaunchArgument(
            'mgeo_dir',
            default_value='',
            # 비워 두면 control_node 가 EAGLEEYE_MGEO_DIR 을 보고, 그것도 없으면 route.py 가
            # 조상 디렉터리에서 data/MgeoData · morai/MGeoData 를 찾는다(실행 스크립트가 환경변수로 잡는다).
            description='MGeo 데이터 디렉터리. 비우면 EAGLEEYE_MGEO_DIR → 기본 경로 순으로 찾는다',
        ),
        DeclareLaunchArgument(
            'start_link',
            default_value='',
            description='순찰 경로 시작 링크. 비우면 첫 pose 에서 고른다 — 판단 노드와 같은 값',
        ),
        OpaqueFunction(function=_control_node),
    ])
