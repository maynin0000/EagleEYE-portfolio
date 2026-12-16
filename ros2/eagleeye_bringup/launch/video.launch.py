"""video 프로파일 — 카메라 영상을 관제로 내보낸다.

    export EAGLEEYE_WHIP_URL='https://j15a205.p.ssafy.io/pv_001/whip'
    ros2 launch eagleeye_bringup video.launch.py [whip_url:=...]

`scripts/bringup.sh` 에는 video 프로파일이 없다 — 이 파일을 직접 띄우거나 eagleeye.launch.py(video:=true)로
같이 띄운다. **따로 띄울 때는 떠 있는 스택과 같은 DDS 환경**(RMW_IMPLEMENTATION · CYCLONEDDS_URI)이어야
`/eagleeye/image` 를 받는다 — 다르면 수신 0 이다(2026-09-25).

`/eagleeye/image` 를 받아 H.264 로 감싸 MediaMTX 에 WHIP 으로 올린다. 관제 화면은 같은
MediaMTX 를 WHEP 으로 받아 본다 — **우리가 관제로 직접 보내지 않는다.**

**배포 MediaMTX 는 계정이 아니라 송출 PC 의 공인 IP 로 거른다**(`backend/docker/mediamtx/mediamtx.yml` ·
서버 `.env.production` 의 MEDIA_PUBLISH_IPS). 목록 밖이면 `401 · WWW-Authenticate: Basic` 이 오는데, 익명 요청이
실패할 때의 기본 응답일 뿐 계정을 요구하는 것이 아니다 — 2026-09-21 에 이것을 계정 문제로 읽었다. 네트워크가
바뀌어 401 이 나면 서버에서 `bash docker/configure-media-production.sh <IP 목록>` 뒤 mediamtx 를 다시 띄운다
(backend/DEPLOYMENT.md §9.1). 지금 공인 IP 는 `ssh j15a205 'echo ${SSH_CLIENT%% *}'` 로 본다.

주소 기본값을 로컬로 둔 것은 `backend_url` 과 같은 이유다 — 리포에 배포 주소를 박아 두면
다른 사람이 받아 띄웠을 때 남의 스트림을 덮어쓴다.

**GStreamer WebRTC 가 있어야 한다**(`ros2/eagleeye_video_bridge/scripts/install_gstreamer_webrtc.sh`).
없으면 이 노드만 죽고 주행은 그대로다 — 그래서 `video:=false` 로 통째로 뺄 수 있게 뒀다.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_WHIP = os.environ.get('EAGLEEYE_WHIP_URL', 'http://127.0.0.1:8889/pv_001/whip')

ARGS = (
    ('video', 'true', '영상 송출 노드를 띄울지'),
    ('whip_url', DEFAULT_WHIP, 'MediaMTX WHIP 주소. 비우면 EAGLEEYE_WHIP_URL → 로컬'),
    ('image_topic', '/eagleeye/image', '송출할 영상 토픽'),
    ('video_fps', '10', '송출 프레임 수 — 카메라 실측이 10 Hz 다'),
)


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=desc)
          for name, default, desc in ARGS),
        Node(
            package='eagleeye_video_bridge',
            executable='camera_whip',
            name='camera_whip',
            output='screen',
            condition=IfCondition(LaunchConfiguration('video')),
            parameters=[{
                'whip_url': LaunchConfiguration('whip_url'),
                'topic': LaunchConfiguration('image_topic'),
                'fps': ParameterValue(LaunchConfiguration('video_fps'), value_type=int),
            }],
        ),
    ])
