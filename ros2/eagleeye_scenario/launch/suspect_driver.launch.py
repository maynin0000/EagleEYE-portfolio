# -*- coding: utf-8 -*-
"""suspect_driver 단독 실행.

통합 실행은 scenario_node 가 맡는다(다음 단계). 이 파일은 그 전까지 이 노드만
띄워 확인하기 위한 것이다.

    ros2 launch eagleeye_scenario suspect_driver.launch.py
    ros2 launch eagleeye_scenario suspect_driver.launch.py ctrl_topic:=/ctrl_cmd

경로는 시나리오 노드가 /suspect/global_path 로 보내온다. 단독으로 확인하려면
직접 넣는다 — 경로가 없으면 노드는 제동한 채 대기한다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'ctrl_topic': '/ego_2/dafault_topic',
    'status_topic': '/ego_2/ego_vehicle_status',
    'object_topic': '/ego_2/object_status',
    'max_velocity_kmh': '40.0',
    'start_enabled': 'false',
}


def generate_launch_description():
    declared = [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
    node = Node(
        package='eagleeye_scenario',
        executable='suspect_driver',
        name='suspect_driver',
        output='screen',
        parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
    )
    return LaunchDescription(declared + [node])
