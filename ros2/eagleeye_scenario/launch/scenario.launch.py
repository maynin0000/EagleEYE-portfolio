# -*- coding: utf-8 -*-
"""시나리오 전체 실행 — 관리 페이지와 SUSPECT 주행 노드를 함께 띄운다.

    ros2 launch eagleeye_scenario scenario.launch.py

    # 실제 시연 모드로 (PATROL 은 센서 기반 AD 스택이 몬다)
    ros2 launch eagleeye_scenario scenario.launch.py mode:=DEMO

    # ROS 2 링크가 막혔을 때 — scenario_node 가 SUSPECT 를 직접 몬다
    ros2 launch eagleeye_scenario scenario.launch.py suspect_transport:=grpc

**두 노드는 ParticipantIndex 가 서로 달라야 한다.** 같으면 두 번째가
`rtps_init: failed to create unicast sockets` 로 죽는데 메시지에 포트 충돌이라는
단서가 없다. 팀 배정은 브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 ·
판단 10 · 11 비움(ros2 daemon) · MORAI 경계 12 이므로 여기는 13 · 14 를 쓴다.

인덱스는 각 노드의 `CYCLONEDDS_URI` 에 인라인으로 덧붙인다. 원본 설정 파일은
`~/.config/eagleeye/cyclonedds.xml` 이다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SCENARIO_INDEX = 13
SUSPECT_INDEX = 14

ARGS = {
    'map_name': 'R_KR_PG_KIAPI',
    'web_port': '8820',
    'open_browser': 'true',
    'suspect_transport': 'ros2',        # 'ros2' | 'grpc'
    'max_velocity_kmh': '40.0',
    # gRPC 로 스폰한 SUSPECT 의 네임스페이스는 /ego_1/ 이다. SIM UI 로 띄운
    # 둘째 Ego 는 /ego_2/ 에 제어가 dafault_topic 이라 다르다 (suspect_driver 주석).
    'ctrl_topic': '/ego_1/ctrl_cmd',
    'status_topic': '/ego_1/ego_vehicle_status',
    'object_topic': '/ego_1/object_status',
    # 관제 연동(S15P21A205-136) — 순찰 통합 launch(eagleeye.launch.py)의 같은 이름 인자와 **같은 값**을 읽는다.
    # 스택으로 함께 띄우면 comm 노드와 한 주소 · 한 차량 코드를 쓴다.
    'backend_url': 'http://127.0.0.1:3000',
    'vehicle_code': 'PV_001',
    # 관제 표시 모의 AI(runtime/demo_monitor.py) — 순찰 통합 launch 의 같은 이름 인자와 같은 값을 읽는다(comm 이 받는 쪽).
    'demo_monitor': 'false',
    # MORAI gRPC 주소 — 경계 노드(morai_io.launch.py)의 같은 이름 인자와 같은 값을 읽는다. 비우면 WSL 게이트웨이 ·
    # 127.0.0.1 을 스스로 찾는다(sim/client.py). 시뮬이 다른 PC 에 있으면 게이트웨이가 아니라서 이것을 줘야 한다.
    'grpc_endpoint': '',
}


def _dds_env(index):
    """프로세스마다 다른 ParticipantIndex 를 선언한다.

    설정 파일이 없으면 아무것도 하지 않는다 — 인라인 XML 만 걸면 인터페이스와
    Peers 가 빠져 디스커버리가 안 된다.
    """
    base = os.path.expanduser('~/.config/eagleeye/cyclonedds.xml')
    if not os.path.isfile(base):
        return {}
    inline = ('<CycloneDDS><Domain><Discovery>'
              '<ParticipantIndex>%d</ParticipantIndex>'
              '</Discovery></Domain></CycloneDDS>' % index)
    return {
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'CYCLONEDDS_URI': 'file://%s,%s' % (base, inline),
    }


def generate_launch_description():
    declared = [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]

    scenario = Node(
        package='eagleeye_scenario',
        executable='scenario_node',
        name='scenario_node',
        output='screen',
        additional_env=_dds_env(SCENARIO_INDEX),
        parameters=[{
            'map_name': LaunchConfiguration('map_name'),
            'web.port': LaunchConfiguration('web_port'),
            'web.open_browser': LaunchConfiguration('open_browser'),
            'suspect.transport': LaunchConfiguration('suspect_transport'),
            'control_link.url': LaunchConfiguration('backend_url'),
            'control_link.vehicle_code': LaunchConfiguration('vehicle_code'),
            'demo_monitor.enabled': LaunchConfiguration('demo_monitor'),
            'grpc.target': LaunchConfiguration('grpc_endpoint'),
        }],
    )

    suspect = Node(
        package='eagleeye_scenario',
        executable='suspect_driver',
        name='suspect_driver',
        output='screen',
        additional_env=_dds_env(SUSPECT_INDEX),
        parameters=[{
            'ctrl_topic': LaunchConfiguration('ctrl_topic'),
            'status_topic': LaunchConfiguration('status_topic'),
            'object_topic': LaunchConfiguration('object_topic'),
            'max_velocity_kmh': LaunchConfiguration('max_velocity_kmh'),
        }],
    )

    return LaunchDescription(declared + [scenario, suspect])
