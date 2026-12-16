# eagleeye_bringup — 순찰 통합 실행

프로파일 launch 세 개(명세 §3.3-(2))와 실행 스크립트. 노드 정의는 각 패키지 launch 에 있고 여기서는 조합만 한다.
Story `S15P21A205-96`.

## 한 번에 — `eagleeye.launch.py`

```bash
export EAGLEEYE_INTERNAL_TOKEN='...'        # 관제 내부 토큰. yaml 에 적지 않는다
ros2 launch eagleeye_bringup eagleeye.launch.py
ros2 launch eagleeye_bringup eagleeye.launch.py map_name:=R_KR_PG_KIAPI comm:=false
```

인지 · MORAI 경계 · 판단 · 제어 · **관제 연동**을 한 번에 띄운다. 프로파일 셋을 묶은 것이라
노드 하나만 고쳐 가며 볼 때는 `bringup.sh <프로파일>` 이 그대로 낫다.

| 사람이 할 일 | |
|---|---|
| MORAI 실행 · 맵 로드 | 이것뿐이다 |
| 센서 Disconnect → Connect | **안 해도 된다** — morai_io_node 가 gRPC 로 건다 (S15P21A205-197) |
| 차량 연결 명령 | **없다** — 관제 연동 노드가 `vehicle_code` 로 스스로 붙는다 (199 · 200) |

| 인자 | 기본값 | |
|---|---|---|
| `map_name` · `mgeo_dir` · `start_link` | K-City · '' · '' | 순찰 경로 — 판단 · 제어에 같이 간다 |
| `comm` | true | 관제 연동을 함께 띄울지 |
| `vehicle_code` · `backend_url` | `PV_001` · `http://127.0.0.1:3000` | 관제 |

## 프로파일

| 프로파일 | 노드 | include 하는 launch | 명세 머신 |
|---|---|---|---|
| `perception` | sensor_bridge(9090 이 비어 있을 때) · perception_node | `eagleeye_perception/launch/perception.launch.py` | PC-C |
| `common` | morai_io_node | `eagleeye_morai_io/launch/morai_io.launch.py` | PC-B |
| `patrol` | decision_node · control_node | `eagleeye_decision/launch/decision.launch.py` · `eagleeye_control/launch/control.launch.py` | PC-B |

명세에 있고 아직 없는 것 — `trajectory_sender`(common · 시나리오 파트) · `comm`(patrol · 시뮬 C) · `anomaly`(perception · AI 파트) · `dataset` 프로파일. 생기면 해당 launch 에 얹는다.

## 실행

창마다 하나씩, 이 순서로 띄운다. Windows 에서는 `wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_bringup/scripts/bringup.sh <프로파일>`.

| # | 명령 (`ros2/` 에서) | 확인 (로그) |
|---|---|---|
| 1 | `bash eagleeye_bringup/scripts/bringup.sh perception` | 인지 `pose (x, y) …` — 브리지를 새로 띄웠으면 먼저 MORAI Sensor Settings 에서 센서 **Disconnect → Connect** |
| 2 | `bash eagleeye_bringup/scripts/bringup.sh common` | `SIM 준비 완료 — 'Ego' AUTO(3) · 기어 D(4)` |
| 3 | `bash eagleeye_bringup/scripts/bringup.sh patrol` | `[위치 인지·객체 인지·판단 PATROL]` · 경계 노드 `제어 명령 30.0 Hz · gRPC 송신 80 Hz` |

| 할 일 | 방법 |
|---|---|
| 차를 순환 코스 출발점에 두기 | 2 보다 먼저 `python3 eagleeye_morai_io/scripts/place_on_route.py --map R_KR_PG_K-City --go` |
| 주행 기록 | 프로파일에 넣지 않았다 — `ros2 run eagleeye_morai_io lap_recorder --ros-args -p map_name:=R_KR_PG_K-City` |
| 판단 · 제어만 고쳐 다시 띄우기 | 3 만 다시 부른다 — 이전 patrol 을 내리고 띄운다. 브리지 · 경계 노드는 그대로 |
| 인지만 고쳐 다시 띄우기 | 1 을 다시 부른다 — 인지 노드만 바꾸고 브리지는 둔다 |

## 인자

| 프로파일 | 인자 | 기본 | 뜻 |
|---|---|---|---|
| perception | `bridge` | `true` | 브리지를 같이 띄운다. 스크립트가 9090 점유를 보고 `false` 를 붙인다 |
| perception | `profile` | `patrol` | patrol · dataset — 지금은 같다 |
| common | `vehicle_id` | 비움 → 파라미터 파일 `Ego` | 조종할 MORAI 액터 |
| common | `grpc_endpoint` | 비움 → 파라미터 파일 `127.0.0.1:7789` | 시뮬을 다른 서버에 둘 때 |
| patrol | `map_name` | `R_KR_PG_K-City` | 판단 · 제어에 같게 준다(패키지 파라미터 파일의 기본은 KIAPI) |
| patrol | `mgeo_dir` | 비움 | 비우면 `EAGLEEYE_MGEO_DIR` → 조상 폴더의 `data/MgeoData` · `morai/MGeoData` |
| patrol | `start_link` | 비움 | 비우면 첫 pose 에서 진행 방향이 맞는 링크 |

전체 목록 — `ros2 launch eagleeye_bringup <프로파일>.launch.py --show-args`

## 실행 스크립트가 하는 일

| 단계 | 내용 |
|---|---|
| 이전 실행 정리 | 같은 프로파일의 이전 launch 에 SIGINT → 남은 노드 정리. perception 은 인지 노드만 내리고 **브리지는 둔다**. common 은 반납(제동 1 s → 기어 P · KEYBOARD)을 15 s 까지 기다린다 |
| 환경 | `/opt/ros/humble` → `~/morai_ws` → `~/eagleeye_msgs_ws` → `ros2/install` · `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` · `CYCLONEDDS_URI=file://~/.config/eagleeye/cyclonedds.xml` · `PYTHONUNBUFFERED=1` · patrol 은 `EAGLEEYE_MGEO_DIR` |
| 사전 점검 | 메시지 import(MORAI · eagleeye_msgs) · 설치본 import · 설치본이 소스보다 낡았는지(패키지 · launch 파일) · grpcio(common) · 경계 노드가 떠 있는지(patrol). 메시지 · 설치본이 없으면 띄우지 않는다 |
| 브리지 | perception 에서 9090 이 점유돼 있으면 `bridge:=false` — 브리지를 다시 띄우면 MORAI 센서를 다시 붙여야 한다 |
| 시작 | `exec ros2 launch eagleeye_bringup <프로파일>.launch.py` — Ctrl+C 가 launch 에 바로 닿는다 |

## 끄기

| Ctrl+C 할 창 | 일어나는 일 |
|---|---|
| patrol | 판단 · 제어 종료 → 경계 노드가 `/control/cmd` 끊김 0.5 s 뒤 제동 |
| common | 제동 1 s → 송신 정지 → 방향지시등 끔 → 기어 P · KEYBOARD 반납 |
| perception | 인지 노드 종료. 이 launch 가 띄운 브리지면 브리지도 끝난다(MORAI 센서 재연결 필요) |

launch 는 노드마다 SIGINT 를 보내고 5 s 안에 안 끝나면 SIGTERM 을 보낸다. 노드는 종료 중 rclpy 컨텍스트가 먼저 닫혀 나는 예외(`context is not valid`)를 삼키고 정리를 마친다. 다만 기동 직후 모듈을 읽는 몇 초 동안 누르면 import 단계에서 KeyboardInterrupt 트레이스백이 난다(판단 · 제어 실측) — 노드가 뜨기 전이다.

## DDS

| 항목 | 내용 |
|---|---|
| ParticipantIndex | 노드가 기동 때 각자 선언한다(`eagleeye_common/dds_env.py`) — launch 로 떠도 같다 |
| launch 프로세스 | 번호가 필요 없다 — 평범한 Node 만 띄우면 launch_ros 가 자기 ROS 노드를 만들지 않는다 |
| 관리 패널 | 15 번은 패널 쪽 ROS 노드 몫으로 비워 둔다 |

## 검증 — K-City (2026-09-14)

| 완료 조건 · 항목 | 결과 |
|---|---|
| 명령 세 줄로 순찰 | perception(9090 점유 → `bridge:=false`, 인지 노드만 교체) → common(`SIM 준비 완료`) → patrol — 판단 PATROL 로 60 s 주행 · `/control/cmd` 30.0 Hz · gRPC 80 Hz |
| patrol 만 다시 띄우기 | 이전 판단 · 제어 `process has finished cleanly` · 브리지 pid 그대로 · 인지 pose 끊김 없음 · 다시 PATROL 로 출발 |
| Ctrl+C | patrol → 경계 노드 `제어 명령 끊김 0.5 s — 제동한다` · common → `제어권 반납 — 기어 P · KEYBOARD`, 참값 속도 0.0 m/s · 노드 모두 `finished cleanly` |
| 파라미터 파일 | 판단 = `decision.yaml` · 제어 = `control.yaml`, 둘 다 덮어쓰기 `map_name: R_KR_PG_K-City` — include 범위 분리 확인 |
| launch 프로세스 참가자 | `ros2 node list` 에 노드 5개뿐 — launch 자신의 ROS 노드 없음 |
| 단위 테스트 | bringup 4 · common 30 · control 15 · decision 7 · morai_io 34 · perception 30 통과 |

## 관련

- [노드 구성 한눈에](../노드구성-한눈에.md) — 토픽 · 연결 방식 · 노드 하나씩 띄우기
- [eagleeye_morai_io](../eagleeye_morai_io/README.md) · [eagleeye_control](../eagleeye_control/README.md) · [eagleeye_decision](../eagleeye_decision/README.md) · [eagleeye_perception](../eagleeye_perception/README.md)
