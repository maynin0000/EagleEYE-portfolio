"""DDS 환경 손질 — 노드마다 다른 ParticipantIndex 를 쓰게 한다. **이 파일 한 벌뿐이다.**

`eagleeye_control/config/cyclonedds.xml` 은 ParticipantIndex 를 **5 로 못박아** 둔다. auto 로
두면 CycloneDDS 가 첫 빈 번호를 잡는데, 이 PC 에서는 1(포트 7412 · 7413)이었고 MORAI 가
그 포트를 쓰고 있어서 "토픽은 보이는데 데이터가 0건" 이라는 진단 불가능한 상태가 됐다.

그런데 고정값이라 **한 대만 뜬다.** 두 번째 노드는 이렇게 죽는다.

    rtps_init: failed to create unicast sockets for domain 0
               participant index 5 (ports 7420, 7421)
    rmw_create_node: failed to create domain, error Error

메시지 어디에도 포트 충돌이라는 단서가 없다. 브리지를 먼저 띄우고 계기판을
열면 계기판이 창을 만들기도 전에 이걸로 죽는다.

CycloneDDS 는 `CYCLONEDDS_URI` 를 콤마로 이어 붙여 덮어쓸 수 있으므로,
프로세스마다 자기 번호를 선언하게 한다. Peer 에 포트를 적지 않았으므로
상대는 MaxAutoParticipantIndex(30) 까지 훑어서 찾아낸다 — 디스커버리는
그대로 된다. 포트는 7410 + 2 × 번호(메타) · 7411 + 2 × 번호(데이터)다.

번호는 **호스트 안에서만** 유일하면 된다 — 충돌은 자기 호스트의 UDP 소켓 bind 실패라,
서버가 다르면 같은 번호를 써도 된다.

    브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 · 판단 10 · (11 비움) · MORAI 경계 12 · 측정 도구 13~14
    · 관리 패널 15 · 영상 16 · 관제 연동 17 (새 노드는 18 부터)

예전에는 이 파일이 제어 · 인지 · 계기판 패키지에 한 벌씩 있었고 내용이 서로 달랐다.
번호표가 어긋나면 어느 노드가 어느 번호를 쓰는지 아무 파일도 다 알지 못한다.
"""

import os

# 노드별 배정. 늘릴 때는 여기에 적어서 겹치지 않게 한다.
INDEX_BRIDGE = 5
INDEX_DASHBOARD = 6
INDEX_CONTROL = 7
INDEX_PERCEPTION = 8
INDEX_RECORDER = 9
INDEX_DECISION = 10
# 11 은 비워 둔다 — ros2 daemon 이 auto 로 잡는 것을 봤다(포트 7432 · 7433).
INDEX_MORAI_IO = 12
# 13 · 14 는 측정 스크립트(토픽 간격 · 지연 프로브)가 CYCLONEDDS_URI 에 직접 붙여 쓴다.
# 이 파일을 거치지 않으므로 상수를 두지 않는다.
# 15 는 관리 패널 쪽 ROS 노드 몫으로 비워 둔다 — 우리 노드는 쓰지 않는다.
INDEX_PANEL = 15
INDEX_VIDEO = 16
INDEX_COMM = 17
INDEX_CAMERA_FUSION = 18
INDEX_ANOMALY = 19
INDEX_CAMERA_TRACKS = 20
# 새 노드는 21 부터. cyclonedds.xml 의 MaxAutoParticipantIndex(30)를 넘기지 않는다.
# ros2 launch 프로세스는 번호가 필요 없다 — 평범한 Node 만 띄우면 launch_ros 가 자기 ROS 노드를
# 만들지 않는다(lifecycle · composable · RosTimer · SetUseSimTime 을 쓸 때만 만든다).


def claim_participant_index(index):
    """이 프로세스가 쓸 ParticipantIndex 를 선언한다. rclpy.init 전에 부른다.

    CYCLONEDDS_URI 가 없으면(= CycloneDDS 를 안 쓰는 환경이면) 아무것도 안 한다.
    이미 인라인으로 지정돼 있으면 사람이 정한 것이므로 건드리지 않는다.
    """
    base = os.environ.get('CYCLONEDDS_URI')
    if not base:
        return None
    if 'ParticipantIndex' in base.split(',', 1)[-1]:
        return None                 # 이미 누군가 덮어썼다

    os.environ['CYCLONEDDS_URI'] = (
        base + ',<CycloneDDS><Domain><Discovery>'
        f'<ParticipantIndex>{index}</ParticipantIndex>'
        '</Discovery></Domain></CycloneDDS>')
    return index


def override_index(uri, index):
    """자식 프로세스에 물려줄 URI 를 만든다.

    부모의 URI 를 그대로 물려주면 자식이 부모와 같은 번호를 요구하다 죽는다.
    콤마 앞의 원본만 남기고 자식 번호를 새로 붙인다. 계기판이 브리지를 띄울 때 쓴다.
    """
    base = (uri or '').split(',')[0]
    if not base:
        return ''
    return (base + ',<CycloneDDS><Domain><Discovery>'
            f'<ParticipantIndex>{index}</ParticipantIndex>'
            '</Discovery></Domain></CycloneDDS>')
