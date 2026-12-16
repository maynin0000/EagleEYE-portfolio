"""전체 실행 — 인지 · MORAI 경계 · 판단 · 제어 · 관제 연동을 한 번에 띄운다.

    ros2 launch eagleeye_bringup eagleeye.launch.py map_name:=R_KR_PR_Sangam_NoBuildings
    ros2 launch eagleeye_bringup eagleeye.launch.py map_name:=R_KR_PG_KIAPI comm:=false

**관제 지도는 상암으로 고정이다**(FE `MGeoMapCanvas.vue`) — 시연 · 관제 연동은 상암 맵으로 띄운다.
map_name 은 판단 · 제어 · 신호 조회(morai_io)가 같이 받는다.

프로파일 셋(perception · common · patrol)을 그대로 묶은 것이다. 프로파일별로 나눠 띄우는 쪽은
`scripts/bringup.sh <프로파일>` 이 그대로 있다 — 노드 하나만 고쳐 가며 볼 때는 그쪽이 낫다.

**사람이 할 일은 MORAI 를 띄워 맵을 로드하는 것뿐이다.** 센서 연결(Disconnect → Connect)은
morai_io_node 가 gRPC 로 걸고(S15P21A205-197), 차량 연결 명령도 따로 없다 — 관제 연동 노드가
`vehicle_code` 로 스스로 붙는다(S15P21A205-199 · 200).

내부 토큰은 환경변수로만 준다 — 인자로 적으면 리포에 남고 `ps` 에도 보인다.

    export EAGLEEYE_INTERNAL_TOKEN='...'
    export EAGLEEYE_WHIP_URL='https://j15a205.p.ssafy.io/pv_001/whip'

영상 송출에는 계정이 없다 — 배포 MediaMTX 는 송출 PC 의 공인 IP 로만 거른다(video.launch.py 설명).

영상은 `video:=false` 로 뺄 수 있다. GStreamer WebRTC 가 없는 기계에서는 그 노드만 죽고
주행은 그대로다(`ros2/eagleeye_video_bridge/scripts/install_gstreamer_webrtc.sh`).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 하위 프로파일에 그대로 넘길 인자. 이름이 셋 모두에서 같아야 한 번에 전달된다.
ARGS = (
    ('map_name', 'R_KR_PG_K-City', 'MGeo 맵 이름 — 판단 · 제어 · 신호 조회가 같은 값을 쓴다'),
    ('mgeo_dir', '', 'MGeo 데이터 디렉터리. 비우면 EAGLEEYE_MGEO_DIR → 조상 폴더'),
    ('start_link', '', '순찰 경로 시작 링크. 비우면 첫 pose 에서 고른다'),
    ('route_code', '', '기동 코스 — 판단 코스 표의 관제 경로 번호(ROUTE_A …). 비우면 첫 pose 에서 코스를 만든다'),
    ('ai_alpha', '', 'AI 결합 계수 α — 비우면 decision.yaml(0.8)'),
    ('observe_risk', '', 'PATROL → OBSERVE 문턱 — 비우면 decision.yaml(25). 앞차를 그냥 쫓는 시연이면 낮춘다'),
    ('demo_chase', 'false', '시연용 추적 — 앞차를 곧장 TRACKING 으로 잡는다'),
    ('demo_hint', 'false', '시연 추적 힌트 — 시나리오가 이상주행 구간 끝에 지목한 SUSPECT 를 추적한다(관리 페이지 큐 TRACK_SUSPECT)'),
    # AI 카메라 · LiDAR 융합(S15P21A205-216) — 켜면 YOLO11 + BoT-SORT 로 번호를 잇는 트랙이 /perception/tracks 로 나가고
    # 기존 LiDAR · 레이더 트랙은 /perception/tracks_legacy 로 비킨다. 5 Hz · 앞 카메라 시야만. PYTHONPATH 에 ai/src 가 있어야 한다.
    ('camera_fusion', 'false', 'AI 카메라 · LiDAR 융합 트랙을 판단 · 제어에 쓴다'),
    ('fusion_device', '0', 'Ultralytics device (0 = GPU · cpu)'),
    ('comm', 'true', '관제 연동 노드를 함께 띄울지'),
    ('demo_monitor', 'false', '관제 표시 모의 AI — comm 이 시나리오 참값 프레임으로 주변 차량 정보 · 확정 사건을 낸다'),
    ('vehicle_code', 'PV_001', '백엔드에 등록된 차량 코드'),
    ('backend_url', 'http://127.0.0.1:3000', '관제 백엔드 주소'),
    ('video', 'true', '카메라 영상 송출 노드를 함께 띄울지'),
    # video.launch.py 와 같은 기본값을 쓴다 — 여기서 인자를 선언하는 이상 그쪽 기본값은
    # 가려지므로, 환경변수를 양쪽에서 똑같이 본다.
    ('whip_url', os.environ.get('EAGLEEYE_WHIP_URL', 'http://127.0.0.1:8889/pv_001/whip'),
     'MediaMTX WHIP 주소. 비우면 EAGLEEYE_WHIP_URL → 로컬'),
)

# 프로파일과, 그 프로파일이 받는 인자 이름.
# **common(morai_io)에도 맵을 넘긴다** — 신호 조회가 이 맵의 교차로 제어기를 묻는다. 예전에는 넘기지
# 않아 파라미터 파일 값(K-City)으로 물었고, 다른 맵에서는 신호 상태가 한 번도 안 와 차가 첫 정지선
# 앞에 섰다(2026-09-26 상암).
PROFILES = (
    ('perception.launch.py', ('camera_fusion', 'fusion_device')),
    ('common.launch.py', ('map_name', 'mgeo_dir')),
    ('patrol.launch.py', ('map_name', 'mgeo_dir', 'start_link', 'route_code', 'ai_alpha', 'observe_risk', 'demo_chase', 'demo_hint',
                          'comm', 'demo_monitor', 'vehicle_code',
                          'backend_url')),
    ('video.launch.py', ('video', 'whip_url')),
)


def _include(launch_file, names):
    """범위를 나눠 include 한다 — 하위 launch 들이 같은 이름(params_file)을 쓰기 때문이다."""
    path = os.path.join(get_package_share_directory('eagleeye_bringup'), 'launch', launch_file)
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={n: LaunchConfiguration(n) for n in names}.items())])


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=desc)
          for name, default, desc in ARGS),
        *(_include(launch_file, names) for launch_file, names in PROFILES),
    ])
