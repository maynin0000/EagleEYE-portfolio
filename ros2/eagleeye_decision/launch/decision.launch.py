"""eagleeye_decision 단독 실행용 launch.

통합 실행은 eagleeye_bringup 의 patrol 프로파일이 이 파일을 include 한다(§3.3-(2)).
이 파일만 부르면 이 패키지만 뜬다.

**DDS 환경은 여기서 손대지 않는다.** RMW_IMPLEMENTATION 과 CYCLONEDDS_URI 는
launch 에서 세팅하면 늦다. eagleeye_bringup/scripts/bringup.sh · scripts/decision.sh 가 환경까지 맞춘다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 인자로 열어 두는 파라미터. 순찰 경로를 정하는 셋이다 — 제어 노드에 준 값과 같아야 한다.
# 파라미터 파일 위에 얹을 수 있는 인자. 이름이 파라미터와 다른 것은 아래 RENAME 에 적는다.
OVERRIDABLE = ('map_name', 'mgeo_dir', 'start_link', 'route_code', 'ai_alpha', 'observe_risk')
# 런치 인자 이름 → 파라미터 이름. 점이 든 파라미터는 런치 인자 이름으로 쓸 수 없다.
RENAME = {'ai_alpha': 'ai.alpha', 'observe_risk': 'observe.observe_risk'}


def _decision_node(context, *args, **kwargs):
    """파라미터 파일 위에 비어 있지 않은 인자만 얹는다.

    빈 값까지 얹으면 파라미터 파일의 map_name 이 '' 로 덮여 경로 생성이 실패한다.
    """
    params = [LaunchConfiguration('params_file').perform(context)]
    overrides = {name: LaunchConfiguration(name).perform(context) for name in OVERRIDABLE}
    overrides = {RENAME.get(k, k): v for k, v in overrides.items() if v}
    for name in ('ai.alpha', 'observe.observe_risk'):
        if name in overrides:
            overrides[name] = float(overrides[name])
    # **시연용 추적** — 앞차를 곧장 대상으로 잡고 TRACKING 으로 간다. 추적 간격(chase_*)이 걸리고
    # 대상이 ACC 에서 빠져 SAFE-02 때문에 붙었다 떨어지는 톱니가 없다. 차로 변경 제한(SAFE-06)도
    # 관찰 단계에만 있어 대상의 칼치기를 몇 번이든 따라간다.
    if LaunchConfiguration('demo_chase').perform(context).lower() in ('1', 'true', 'yes'):
        # 위험도 대신 **움직이는 가장 가까운 앞차**를 대상으로 고른다(target.choose 의 ahead).
        # rule 로 두면 정상 주행하는 앞차는 위험도 0 이라 문턱을 0 으로 내려도 후보가 안 된다.
        # 5 m/s — 기본 2 m/s 면 길가 물체 LiDAR 군집이 흔들려 넘는다(2026-09-25 실측). 옆 · 뒤 헛트랙은
        # target.choose 가 앞에 있는 것만 고르게 해서 따로 걸렀다. 8 로 두었더니 막 생긴 앞차가 잠깐
        # 7.7 m/s 로 떨어진 사이 대상이 안 되어 우리 차가 그 차를 추월해 버렸다.
        # 재연결 7 m — 대상이 차로를 옮기면 예측 자리에서 3.5 m 옆으로 가 4 m 창을 벗어나 5 초 뒤 순찰로
        # 돌아갔다(#152 → #170 → #230). 시연에는 차가 대상 하나뿐이다.
        # 재연결 6 s — 3 s 로 두면 번호가 끊긴 3~5 s 사이에 생긴 번호는 절대 못 이어 SAFE-05(5 s)로 순찰에
        # 돌아갔다(2026-09-26 검토 · KIAPI #1110 → #1116). 추적 경로(chase.enabled)는 끈다 — 자차와 대상이 같은
        # 옆 차로 링크에 서면 그 링크로 끝 있는 경로를 새로 깔아 제어의 차선 변경 상태가 날아간다(같은 날 검토).
        # 시연은 순찰 코스 위 직선에서만 쫓는다.
        # 소실 10 s — 제어가 대상을 물체로 쥐고(chase_lock) 번호가 바뀌어도 따라가므로, 판단이 번호를 못 이어도 순찰로
        # 1 s 빠졌다 돌아오는 톱니(그때 순찰 차간으로 브레이크 0.95)를 시연에서는 없앤다(2026-09-26 KIAPI #6 → #7).
        overrides.update({'suspect.source': 'ahead', 'suspect.ahead_min_speed_mps': 5.0,
                          'target.reattach_m': 7.0, 'target.reattach_sec': 6.0, 'chase.enabled': False,
                          'target.allow_still': False,
                          'observe.lost_sec': 10.0,
                          'observe.observe_risk': 0.0, 'observe.report_risk': 0.0,
                          'observe.report_after_sec': 0.0, 'observe.report_codes': 0})
    # **시연 추적 힌트** — 시나리오가 이상주행 구간 끝에 보낸 SUSPECT 참값 위치로 대상을 지목해 REPORT → TRACKING 으로
    # 간다(demo_hint.py). demo_chase 와 달리 대상 선정 · 관찰 문턱은 평소대로 두고, 지목받은 때만 문턱을 건너뛴다.
    # 추적 중 놓침 허용도 늘린다 — 번호가 끊겨 5 s 로 순찰에 빠지던 것을 줄인다(demo_chase 와 같은 값). 대상이 SUSPECT
    # 인지는 참값 위치(suspect_fix)가 틱마다 확인하므로 오래 들고 있어도 다른 차로 새지 않는다.
    if LaunchConfiguration('demo_hint').perform(context).lower() in ('1', 'true', 'yes'):
        overrides.update({'demo_hint.enabled': True, 'observe.lost_sec': 10.0, 'target.reattach_sec': 6.0})
    if overrides:
        params.append(overrides)
    return [Node(
        package='eagleeye_decision',
        executable='decision_node',
        name='decision_node',
        output='screen',
        emulate_tty=True,           # 없으면 상태 줄이 블록 버퍼링으로 몰아서 나온다
        parameters=params,
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('eagleeye_decision'), 'config', 'decision.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='eagleeye_decision 파라미터 파일 경로'),
        DeclareLaunchArgument('map_name', default_value='',
                              description='MGeo 맵 이름. 비우면 파라미터 파일 값'),
        DeclareLaunchArgument('mgeo_dir', default_value='',
                              description='MGeo 데이터 디렉터리. 비우면 EAGLEEYE_MGEO_DIR → 기본 경로'),
        DeclareLaunchArgument('ai_alpha', default_value='',
                              description='AI 결합 계수 α — final = α·룰 + (1−α)·100·AI 점수. '
                                          '비우면 decision.yaml(0.8). AI 점수가 1 s 끊기면 1.0(룰만)으로 물러선다'),
        DeclareLaunchArgument('demo_chase', default_value='false',
                              description='시연용 추적 — 관찰 · 보고 문턱을 0 으로 둬서 앞차를 곧장 추적한다'),
        DeclareLaunchArgument('demo_hint', default_value='false',
                              description='시연 추적 힌트 — /scenario/track_hint 를 받아 지목된 SUSPECT 를 추적한다'),
        DeclareLaunchArgument('observe_risk', default_value='',
                              description='PATROL → OBSERVE 문턱. 비우면 decision.yaml(25). '
                                          '**앞차를 그냥 쫓는 그림을 찍을 때** 낮춘다 — 5 면 '
                                          '차선을 한 번 밟기만 해도 따라붙는다'),
        DeclareLaunchArgument('start_link', default_value='',
                              description='순찰 경로 시작 링크. 비우면 첫 pose 에서 고른다'),
        DeclareLaunchArgument('route_code', default_value='',
                              description='기동 코스 — 코스 표(config/courses_<map_name>.yaml)의 관제 경로 번호. '
                                          '비우면 첫 pose 에서 코스를 만들고, 관제 순찰 시작의 route_code 를 따른다'),
        OpaqueFunction(function=_decision_node),
    ])
