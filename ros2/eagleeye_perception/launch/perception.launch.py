"""eagleeye_perception launch — 센서 브리지 · 인지 노드.

통합 실행은 eagleeye_bringup 의 perception 프로파일이 이 파일을 include 한다(§3.3-(2)).

**DDS 환경은 여기서 손대지 않는다.** RMW_IMPLEMENTATION 과 CYCLONEDDS_URI 는 launch 에서 세팅하면
늦다. eagleeye_bringup/scripts/bringup.sh(또는 scripts/perception.sh)가 환경까지 맞춘다.
ParticipantIndex 는 두 노드가 기동 때 각자 선언한다(브리지 5 · 인지 8).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # 브리지는 MORAI 센서가 붙는 rosbridge 서버(9090)다. 다시 띄우면 Sensor Settings 에서
        # Disconnect → Connect 를 다시 눌러야 하므로, 이미 떠 있으면 false 로 인지 노드만 띄운다.
        DeclareLaunchArgument('bridge', default_value='true',
                              description='sensor_bridge 를 같이 띄운다'),
        DeclareLaunchArgument('camera_fusion', default_value='false',
                              description='YOLO Camera-LiDAR 5Hz 융합 경로를 사용한다'),
        DeclareLaunchArgument('fusion_device', default_value='0',
                              description='Ultralytics device (0 또는 cpu)'),
        DeclareLaunchArgument('fusion_warmup_frames', default_value='2',
                              description='성능 계측 전 GPU warm-up 프레임 수'),
        DeclareLaunchArgument('anomaly', default_value='false',
                              description='25x7 TCN 이상 점수 노드를 실행한다'),
        DeclareLaunchArgument('anomaly_checkpoint', default_value='',
                              description='학습 및 검증된 TCN model.pt 경로'),
        DeclareLaunchArgument('anomaly_device', default_value='cpu'),
        DeclareLaunchArgument('anomaly_metrics_output',
                              default_value='/tmp/eagleeye_anomaly_metrics.json'),
        DeclareLaunchArgument('anomaly_mgeo_link_set', default_value='',
                              description='현재 MORAI 맵의 link_set.json 절대 경로'),
        DeclareLaunchArgument('anomaly_tracks_topic', default_value='/perception/tracks_ai',
                              description='AI 판별이 볼 트랙 토픽. 인지가 **센서 프레임마다 한 번**(약 5 Hz) '
                                          '내는 쪽이다 — 제어용 /perception/tracks 는 20 Hz 라 AI 창이 깨진다. '
                                          '/perception/tracks 로 주면 예전처럼 20 Hz 를 본다'),
        DeclareLaunchArgument(
            'fusion_metrics_output',
            default_value='/tmp/eagleeye_camera_lidar_fusion_metrics.json',
            description='실시간 융합 지연·드롭 메트릭 JSON 경로'),
        Node(
            package='eagleeye_perception',
            executable='sensor_bridge',
            name='sensor_bridge',
            output='screen',
            emulate_tty=True,           # 없으면 상태 줄이 블록 버퍼링으로 몰아서 나온다
            condition=IfCondition(LaunchConfiguration('bridge')),
        ),
        Node(
            package='eagleeye_perception',
            executable='perception_node',
            name='perception_node',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'tracks.topic': ParameterValue(
                    PythonExpression([
                        "'/perception/tracks_legacy' if '",
                        LaunchConfiguration('camera_fusion'),
                        "' == 'true' else '/perception/tracks'",
                    ]),
                    value_type=str,
                ),
            }],
        ),
        Node(
            package='eagleeye_perception',
            executable='camera_lidar_fusion',
            name='camera_lidar_fusion',
            output='screen',
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration('camera_fusion')),
            parameters=[{
                'device': ParameterValue(
                    LaunchConfiguration('fusion_device'), value_type=str),
                'warmup.frames': ParameterValue(
                    LaunchConfiguration('fusion_warmup_frames'), value_type=int),
                'metrics.output': LaunchConfiguration('fusion_metrics_output'),
            }],
        ),
        Node(
            package='eagleeye_anomaly',
            executable='anomaly_node',
            name='eagleeye_anomaly',
            output='screen',
            condition=IfCondition(LaunchConfiguration('anomaly')),
            parameters=[{
                'model.checkpoint': LaunchConfiguration('anomaly_checkpoint'),
                'model.device': LaunchConfiguration('anomaly_device'),
                'metrics.output': LaunchConfiguration('anomaly_metrics_output'),
                'mgeo.link_set': LaunchConfiguration('anomaly_mgeo_link_set'),
            }],
            # **AI 는 5 Hz 토픽을 본다.** 판별 노드는 /perception/tracks 를 코드에 박아 두었고
            # (eagleeye_anomaly/node.py), 그 토픽은 제어용이라 20 Hz 다. 계약은 5 Hz 이고
            # eagleeye_ai.anomaly.streaming 은 간격이 200 ms 에서 80 ms 넘게 벗어나면 창을
            # 버리므로, 20 Hz 를 그대로 물리면 추론이 한 번도 안 돈다(2026-09-24 실측 — 추론 0).
            # 인지 노드가 센서 프레임마다 한 번 내는 tracks_ai 로 돌려 준다. 내용은 같다.
            remappings=[('/perception/tracks', LaunchConfiguration('anomaly_tracks_topic'))],
        ),
    ])
