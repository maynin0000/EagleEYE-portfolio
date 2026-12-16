"""perception 프로파일 — 센서 브리지 · 인지 노드 (명세 §3.3-(2)).

    bash ros2/eagleeye_bringup/scripts/bringup.sh perception

실행 스크립트가 DDS 환경을 맞추고, 9090 을 이미 쥔 브리지가 있으면 bridge:=false 로 부른다 —
브리지를 다시 띄우면 MORAI Sensor Settings 에서 센서를 다시 붙여야 하기 때문이다.
profile 은 명세 형식을 따라 받아 두는 인자다. 지금은 patrol · dataset 이 같다 — 이상 점수 노드
(eagleeye_anomaly · AI 파트)가 생기면 patrol 에 얹는다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    perception = os.path.join(
        get_package_share_directory('eagleeye_perception'), 'launch', 'perception.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('bridge', default_value='true',
                              description='센서 브리지를 같이 띄운다. 9090 을 쥔 브리지가 이미 있으면 false'),
        DeclareLaunchArgument('profile', default_value='patrol',
                              description='patrol · dataset — 지금은 둘이 같다'),
        DeclareLaunchArgument('camera_fusion', default_value='false',
                              description='YOLO Camera-LiDAR 5Hz 융합 경로를 사용한다'),
        DeclareLaunchArgument('fusion_device', default_value='0'),
        DeclareLaunchArgument('fusion_warmup_frames', default_value='2'),
        DeclareLaunchArgument('anomaly', default_value='false'),
        DeclareLaunchArgument('anomaly_checkpoint', default_value=''),
        DeclareLaunchArgument('anomaly_device', default_value='cpu'),
        DeclareLaunchArgument(
            'fusion_metrics_output',
            default_value='/tmp/eagleeye_camera_lidar_fusion_metrics.json'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(perception),
            launch_arguments={
                'bridge': LaunchConfiguration('bridge'),
                'camera_fusion': LaunchConfiguration('camera_fusion'),
                'fusion_device': LaunchConfiguration('fusion_device'),
                'fusion_warmup_frames': LaunchConfiguration('fusion_warmup_frames'),
                'fusion_metrics_output': LaunchConfiguration('fusion_metrics_output'),
                'anomaly': LaunchConfiguration('anomaly'),
                'anomaly_checkpoint': LaunchConfiguration('anomaly_checkpoint'),
                'anomaly_device': LaunchConfiguration('anomaly_device'),
            }.items()),
    ])
