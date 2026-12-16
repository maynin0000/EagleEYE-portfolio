"""관제 연동 노드 하나만 띄운다. 순찰 프로파일(eagleeye_bringup)이 이것을 포함한다."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('eagleeye_comm')
    params = os.path.join(share, 'config', 'comm.yaml')

    return LaunchDescription([
        # **로그를 파일로 받을 때 버퍼가 차야 나온다.** nohup · 리다이렉트로 띄우면 노드가
        # 멀쩡히 도는데 로그가 한 줄뿐이라 죽은 줄 안다(2026-09-21 실측 — 40 초에 1 줄).
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
        DeclareLaunchArgument('vehicle_code', default_value='PV_001'),
        DeclareLaunchArgument('backend_url', default_value='http://127.0.0.1:3000'),
        # 관제 표시 모의 AI(eagleeye_comm/demo_monitor.py) — 시나리오 노드도 같은 인자로 켜야 프레임이 온다.
        DeclareLaunchArgument('demo_monitor', default_value='false'),
        Node(
            package='eagleeye_comm',
            executable='comm_node',
            name='comm_node',
            output='screen',
            parameters=[params, {
                'vehicle_code': LaunchConfiguration('vehicle_code'),
                'backend.url': LaunchConfiguration('backend_url'),
                'demo_monitor.enabled': LaunchConfiguration('demo_monitor'),
            }],
        ),
    ])
