# eagleeye_morai_io — MORAI 전송 경계

gRPC 를 아는 유일한 패키지이고, MORAI 메시지(`morai_ros2_msgs`)를 제어 명령 · 참값에 쓰는 유일한 패키지다(센서 쪽은 인지 브리지가 GPS · 레이더를 MORAI 센서 타입 그대로 재발행한다). 상위 노드(제어 · 판단)는 내부 토픽만 주고받는다 — 명세 [§2.4-(7)](../../docs/spec/03-ROS버전결정.md) · 요구사항 SIM-21.
Story `S15P21A205-91` · 실행 머신 PC-B.

## 노드·토픽

노드는 `morai_io_node` 하나, 검증 도구로 `lap_recorder` 가 있다.

| 방향 | 토픽 / 엔드포인트 | 타입 | 상대 | QoS |
|---|---|---|---|---|
| 구독 | `/control/cmd` | `eagleeye_msgs/ControlCmd` | control_node (30 Hz) | RELIABLE · VOLATILE · 1 |
| 호출 | gRPC `127.0.0.1:7789` | `ControlVehicle` 외 | MORAI (기본 전송) | — |
| 호출 | gRPC `SetVehicleTailLight` | `VehicleTailLight{signal}` | MORAI 방향지시등 — `/control/cmd` 의 `turn_signal` 이 바뀔 때만 (S15P21A205-94) | — |
| 발행 | `/ctrl_cmd` | `morai_ros2_msgs/CtrlCmd` | MORAI (관측 · `transport: ros2` 의 전송) | Default (RELIABLE) |
| 발행 | `/lamps` | `morai_ros2_msgs/Lamps` | MORAI (바뀔 때 · 관측 · `transport: ros2` 의 전송). 비상은 `emergency_signal` 로 나눠 싣는다 | Default (RELIABLE) |
| 구독 | `/ego_vehicle_status` · `/object_status` | `EgoVehicleStatus` · `ObjectStatusList` | MORAI 참값 | Default (RELIABLE) |
| 발행 | `/ground_truth/ego` | `nav_msgs/Odometry` | control_node(`use_gt`) · 평가 | SensorData |
| 발행 | `/ground_truth/objects` | `eagleeye_msgs/TrackedObjectArray` | control_node(`use_gt`) · 평가 | SensorData |
| 호출 | gRPC `GetIntersectionTLInfo` | `ObjectIdentifier{교차로 제어기 idx}` → `IntersectionState{traffic_lights[]}` | MORAI 신호 상태 — MGeo 교차로 제어기마다 10 Hz(조회 스레드 · S15P21A205-100) | — |
| 호출 | gRPC `GetTrafficLightInfo` | `{type 2(신호 id), value}` → `TrafficLightInfo{id, color}` | 교차로 제어기 응답에 없는 차량 신호 — 로컬 MGeo IntTL8 의 C119BS010040 · 046 · 047 | — |
| 발행 | `/ground_truth/traffic_lights` | `eagleeye_msgs/TrafficLightArray` | control_node 신호 정지 (새로 읽을 때마다) | SensorData |

- `/ctrl_cmd` 를 BEST_EFFORT 로 내면 SIM 의 RELIABLE 구독자와 안 붙어 명령이 사라진다.
- 참값은 인지 결과(`/perception/pose` · `/perception/tracks`)와 같은 타입·배치로 낸다 — 받는 쪽이 같은 코드로 읽는다. 운영 경로에서는 아무도 구독하지 않는다(명세 07 `use_gt: false`).
- 신호 상태는 예외다 — 제어 노드가 운영 경로에서 구독한다. 카메라 신호 인지가 없어 시뮬레이터 신호 상태를 쓰고, 참값이라는 것이 드러나게 `/ground_truth/` 아래에 둔다. gRPC 로 읽으므로 Simulator Network ROS2 연결 없이 나온다.
- 26.R1.H3 은 gRPC 로 제어하는 동안 `/ego_vehicle_status` 발행자가 0 이다(2026-09-13 실측). 그동안 `/ground_truth/*` 도 나가지 않는다.

## 명세 책임 (§2.4-(7))

| 책임 | 여기서 하는 일 | 파일 |
|---|---|---|
| 단위 정규화 | 조향각 rad(좌측 +) → `CtrlCmd.front_steer` −1~1 · 부호 반대 / 참값 deg · deg/s · km/h → rad · rad/s · m/s | `convert.py` · `ground_truth.py` |
| 버전 전환 | MORAI 메시지 타입을 import 하는 한 곳 · MORAI 토픽 이름 파라미터(`topic.*`) | `convert.py` · `config/morai_io.yaml` |
| 전송 전환 | `control.transport` — gRPC `ControlVehicle`(기본) · ROS 2 `/ctrl_cmd` | `morai_io_node.py` |

## 제어권 · 끊김 제동

| 시점 | 동작 |
|---|---|
| 기동 | `AUTO_MODE(3)` · 기어 `D(4)` · 시뮬 `Start`/`Resume` → 차량 제원 로그 → 송신 펌프 시작(첫 명령은 제동) |
| `/control/cmd` 수신 | 유한값 검사(NaN · inf 면 제동) → 페달 0~1 · 조향 ±최대조향각으로 자름 → 펌프에 최신 명령 · `/ctrl_cmd` 발행 |
| `/control/cmd` 0.5 s 끊김 | 펌프가 제동 송신 · `/ctrl_cmd` 로 제동 20 Hz · 끊길 때와 이어질 때 로그 한 줄 (`control.stale_sec`) |
| `turn_signal` 이 바뀜 | gRPC `SetVehicleTailLight` · `/lamps` 로 한 번 보낸다. gRPC 가 실패하면 보낸 것으로 치지 않고 다음 명령에서 다시 보낸다. `/control/cmd` 가 끊겨도 마지막 상태를 둔다. 전환은 상태 줄 스레드가 `방향지시등 소등 → 좌 (전환 시각 …)` 로 찍는다 |
| 신호 상태 | 기동 때 `<mgeo_dir>/<map_name>/intersection_controller_set.json` 의 제어기(K-City 7곳)를 읽고, 조회 스레드가 차례로 `GetIntersectionTLInfo`(K-City 한 바퀴 11~20 ms · 2026-09-15 실측) → 제어기 응답에 없는 차량 신호는 `GetTrafficLightInfo` 로 하나씩(시뮬이 응답하는데 세 번 연달아 못 읽으면 더 묻지 않는다) → 새로 읽은 스냅숏만 발행. 로컬 MGeo(`ros2/data`)의 K-City `IntTL8` 을 시뮬이 몰라 신호 0개가 온다 — 그 3개는 id 로 읽는다(2026-09-15). 꺼 두거나(`traffic_light.enabled`) 제어기 파일이 없으면 내지 않는다 — 제어 노드가 신호 교차로마다 선다 |
| 종료 (Ctrl+C · SIGTERM) | 신호 조회 정지 → 제동 1 s → 펌프 정지 → 방향지시등 끔 → 기어 `P(1)` · `KEYBOARD(1)` 반납 |
| 차량 배치 | 이 노드를 띄우기 **전에** `scripts/place_on_route.py --go`. 배치하면 기어 P 로 서고, 기어 D 는 이 노드가 뜰 때만 건다 |

제어 노드는 몇 번을 다시 띄워도 기어가 풀리지 않는다. 제어 노드가 죽으면 0.5 s 뒤 제동한다.

## 센서 브리지 연결 (S15P21A205-197)

MORAI 화면에서 사람이 센서 5개를 **Disconnect → Connect** 하던 일을 gRPC 로 대신한다.
지금 주소를 읽어 **필요한 것만** 건다 — 판정은 `sensor_link.py` 다.

| 지금 상태 | 하는 일 |
|---|---|
| 센서 항목 주소 != 브리지 주소 | `SetVehicleNetwork` 3종 + `LoadSensorFile` |
| 주소는 맞는데 센서가 안 옴 | `LoadSensorFile` 만 — 제어를 건드리지 않는다 |
| 주소도 맞고 센서도 옴 | 아무것도 안 한다 |
| 제어 항목(`/ctrl_cmd` 771 · `/ghost_ctrl_cmd` 2817)이 다름 | 경고만 |

| 규칙 | 이유 |
|---|---|
| **주소가 다를 때만** `SetVehicleNetwork` 를 부른다 | 붙어 있는데 부르면 제어가 깎인다 — 전속 10 초에 88 → 6.6 km/h (2026-09-16 실측) |
| **차가 달리는 중이면 주소를 안 고친다** | 같은 이유. 제동 중이거나 명령을 받은 적이 없을 때만 건다. 그때는 경고만 남긴다 |
| 제어 두 항목은 판정에서 뺀다 | gRPC 로는 안 바뀐다 — 10 회 호출이 전부 성공 응답에 되읽으면 그대로였다 (2026-09-18 실측 · [서버2대 분리](../../docs/서버2대-시뮬제어-분리.md) §1.11). A 화면에서 고쳐야 한다 |
| `sensor_file` 이 비면 발행 재개를 안 건다 | 없는 이름을 걸면 시뮬레이터가 SUCCESS 를 돌려주고 센서를 지운다 (2026-09-16 실측) |
| 설정을 못 읽으면 아무것도 안 한다 | 못 읽은 것을 '주소가 다르다' 로 읽으면 멀쩡한 차의 제어를 깎는다 |

브리지 주소를 비워 두면 **시뮬레이터에 닿는 우리 쪽 주소를 스스로 찾는다.** 2대 구성에서
IP 를 적지 않아도 된다 — 시뮬 `192.168.50.1` 일 때 WSL2 안에서 찾은 값이 `192.168.50.2`
였다(2026-09-18 실측).

## 실행

한 번에 띄우기는 [`eagleeye_bringup`](../eagleeye_bringup/README.md) — `bringup.sh perception` → `common` → `patrol`. 아래는 노드를 하나씩 띄울 때다.

```bash
# 1) 브리지·인지 — 띄운 뒤 MORAI Sensor Settings 에서 센서 5개를 Disconnect → Connect
bash ../eagleeye_perception/scripts/perception.sh
# (선택) 차를 순환 코스 출발점으로 옮긴다 — 2) 보다 먼저
python3 scripts/place_on_route.py --map R_KR_PG_K-City --go
# 2) MORAI 경계 — 제어권 인수. 제어 명령이 올 때까지 제동한다
bash scripts/morai_io.sh
# 3) 판단 · 4) 제어 — 순찰 경로 인자(map_name · start_link)는 둘이 같게
bash ../eagleeye_decision/scripts/decision.sh -p map_name:=R_KR_PG_K-City
bash ../eagleeye_control/scripts/control.sh -p map_name:=R_KR_PG_K-City
# 주행 기록 — 차가 출발하기 전에 띄운다(환경은 morai_io.sh 와 같다)
ros2 run eagleeye_morai_io lap_recorder --ros-args -p map_name:=R_KR_PG_K-City
```

## 파라미터 (`config/morai_io.yaml`)

| 키 | 기본 | 뜻 |
|---|---|---|
| `vehicle_id` | `Ego` | 제어할 액터 |
| `grpc.endpoint` | `127.0.0.1:7789` | MORAI gRPC |
| `control.transport` | `grpc` | `grpc` · `ros2` |
| `control.grpc_hz` | 80.0 | `ControlVehicle` 송신 주기 |
| `control.stale_sec` | 0.5 | `/control/cmd` 끊김 판정 → 제동 |
| `vehicle.max_steering_deg` | 35.58 | `front_steer` 정규화 분모. `GetVehicleSpec` 이 주면 그 값 |
| `topic.ctrl_cmd` · `topic.lamps` · `topic.ego_status` · `topic.object_status` | `/ctrl_cmd` · `/lamps` · `/ego_vehicle_status` · `/object_status` | MORAI 토픽 이름 |
| `map_name` · `mgeo_dir` | `R_KR_PG_K-City` · `''` | 교차로 제어기 목록을 읽을 맵 — 판단 · 제어 노드와 같게. 비우면 `EAGLEEYE_MGEO_DIR` → 조상 폴더 |
| `traffic_light.enabled` · `traffic_light.hz` · `traffic_light.timeout_sec` | true · 10.0 · 0.1 | 신호 상태 조회 · 주기 · 제어기 한 곳 타임아웃 |
| `sensor_link.enabled` | true | 센서 브리지 연결을 gRPC 로 스스로 건다 (아래 「센서 브리지 연결」) |
| `sensor_link.bridge_ip` · `bridge_port` | `''` · `9090` | 브리지가 도는 기계. 비우면 시뮬레이터에 닿는 우리 쪽 주소를 찾는다 |
| `sensor_link.sensor_file` | `''` | 센서 설정 파일 이름(`SensorInfo_<차량>`). 비우면 발행 재개를 못 건다 |
| `sensor_link.check_sec` · `stale_sec` · `topic` | 5.0 · 3.0 · `/eagleeye/imu` | 확인 주기 · 센서 끊김 판정 · 볼 토픽 |

## 파일

| 파일 | 내용 |
|---|---|
| `morai_io_node.py` | ROS 2 배선 · 제어권 · 끊김 제동 · 참값 중계 · 상태 줄(5 초) |
| `convert.py` | `morai_ros2_msgs` 를 import 하는 유일한 파일 — 명령 정규화 · 단위 변환 · 방향지시 번호 → `Lamps` |
| `ground_truth.py` | 참값 → `Odometry` · `TrackedObjectArray` · 신호 상태 → `TrafficLightArray` |
| `sim_bootstrap.py` | gRPC 를 아는 유일한 파일 — 제어권 · 기어 · Start · 제원 · 주행 명령 · 방향지시등 · 배치 · 참값 조회 · 신호 상태 조회 |
| `sensor_link.py` | 센서 브리지 연결 판정 — 지금 주소와 센서 수신을 보고 무엇을 걸지 정한다. ROS · protobuf 없이 돈다 |
| `command_pump.py` | 최신 명령을 80 Hz 로 반복 송신 · 끊김 제동. ROS 없이 돈다 |
| `traffic_light_poller.py` | 교차로 제어기를 차례로 읽고, 응답에 없는 차량 신호는 id 로 읽어 최신 신호 스냅숏을 든다 — 명령 펌프 · ROS 콜백과 다른 스레드. ROS 없이 돈다 |
| `lap_recorder.py` | 주행 검증 기록기 — 경로 횡오차 · 측위 오차 · 완주. 구독만 한다 |
| `scripts/spawn_lead.py` | **시험용 앞차**를 순찰 경로 위에 놓는다 — 추적 · 추월 · 회피를 돌려 보려면 앞에 차가 있어야 한다 (S15P21A205-204) |
| `scripts/morai_io.sh` · `scripts/place_on_route.py` | 환경 · 사전 점검 · 실행 / 차량을 순환 코스 직선 구간으로 옮김(소스 트리에서 실행) |
| `vendor/morai/` · `reference/` | MORAI gRPC protobuf 생성 코드(원본) · MORAI 문서 사본 |

## 시험용 앞차 — `scripts/spawn_lead.py`

추적(FOLLOW) · 추월 · 회피는 **앞에 차가 있어야** 도는데, K-City 순찰 코스에는 시뮬 액터가
자차뿐이다. 이 도구가 순찰 경로 위 자차 앞에 NPC 를 놓는다.

```bash
python3 scripts/spawn_lead.py                      # 자차 앞 40 m 에 세워 둔다 (회피 시험)
python3 scripts/spawn_lead.py --drive              # 경로를 따라 몬다 (추적 시험)
python3 scripts/spawn_lead.py --drive --limit 30   # 30 km/h 로 묶어 몬다 (추월 시험)
python3 scripts/spawn_lead.py --clear              # 치운다
python3 scripts/spawn_lead.py --list               # 지금 있는 액터
```

경로는 제어 · 판단 노드와 **같은 코드**(`eagleeye_common.route`)로 만든다 — 다른 경로를 쓰면
자차가 안 가는 자리에 차를 놓게 된다.

| 실측으로 알아낸 것 (2026-09-15) | 내용 |
|---|---|
| `client_key` | 같이 보내야 요청한 id 가 지켜진다. 빼면 시뮬레이터가 0 · 1 · 2 … 를 매겨 Ego 와 겹치고, 자차가 주변 객체에서 자기 자신을 못 걸러 낸다 |
| 막힌 자리 | 스폰 지점이 막혀 있으면 `SpawnVehicle` 이 **성공을 돌려주고도 차를 안 만든다.** 그래서 반경 6 m 안의 액터를 먼저 치우고, 만든 뒤 목록으로 확인한다 |
| `SetAI(true)` | Ego 에는 거부되지만 **NPC 에는 먹는다** — 이것만으로 28~49 km/h 로 굴러간다 |
| 모델 | GV70 계열은 ego 전용이라 NPC 로 거부된다. `2021_Hyundai_G80` 을 쓴다 |

### 추적 검증 순서 (S15P21A205-204)

```bash
# 1) 시뮬 · 센서 · 경계 노드 — 센서 연결은 morai_io_node 가 알아서 건다(sensor_link)
bash eagleeye_perception/scripts/perception.sh
bash eagleeye_morai_io/scripts/morai_io.sh

# 2) 앞차를 놓는다
python3 eagleeye_morai_io/scripts/spawn_lead.py --drive --limit 30

# 3) 앞차 모드로 판단 · 제어
bash eagleeye_decision/scripts/decision.sh -p suspect.source:=ahead -p suspect.ahead_risk:=30.0
bash eagleeye_control/scripts/control.sh
```

| 볼 것 | 어디서 |
|---|---|
| 대상 지정 · OBSERVE 전이 | 판단 상태 줄 · `PatrolState.target_id` |
| 추적 중 공격성 5 단계 | 제어 상태 줄 끝 `공격성 5` · 전환 로그 |
| 갭 유지 (순찰 15 m · THW 1.2 s · 추적 5 m · 0.45 s) | 제어 FOLLOW 로그 |
| 앞차가 차로를 바꾸면 1 회 따라감 | 방향지시등 전환 · SAFE-06 |
| 앞차를 치우면 5 s 뒤 복귀 | `spawn_lead.py --clear` → 판단 SAFE-05 |
| TRACKING 까지 | `ahead_risk:=70` 으로 다시 |

## gRPC 제어 규약 (실측 2026-09-13 · K-City)

| 항목 | 규약 | 근거 |
|---|---|---|
| `steer` | 조향각 **rad**, 좌측 + | `tools/morai-grpc-tester` docs.json · 아래 대조 |
| `throttle` · `brake` | 0~1 (`LONG_CMD_TYPE_THROTTLE`) | — |
| `GetActorState.velocity` | **km/h** | 위치 변화로 잰 속력의 3.48 · 3.54 배 |
| 명령이 먹는 제어 모드 | `AUTO_MODE(3)` 만 | 아래 대조 |
| 송신 주기 | **80 Hz 이상** 반복 송신 — 한 번 보낸 명령은 잠깐만 반영된다 | 아래 주기 대조 |

같은 자리에서 명령별로 3초씩 잰 값 (20 Hz 송신):

| 명령 | AUTO_MODE | KEYBOARD |
|---|---|---|
| 없음 (기어 D) | 1.4 m · 2.2 km/h | 1.6 m · 2.4 km/h |
| throttle 1.0 | 7.3 m · 16.0 km/h | 2.4 m · 3.3 km/h |
| brake 1.0 | 12 km/h → 0 | 4.4 km/h 로 계속 굴러감 |
| steer +0.6 rad | heading +2.5° (좌) | +0.0° |

송신 주기만 바꿔 잰 값 (AUTO_MODE · throttle 0.3 · steer 0.2 rad · 3초):

| 송신 주기 | 실효 조향 ÷ 지령 | 가속 m/s² |
|---|---|---|
| 10 Hz | 속도가 안 나 못 잼 (주행 중 89 표본 중앙값 0.20) | +0.09 |
| 20 Hz | 0.59 | +0.24 |
| 40 Hz | 0.82 | +0.60 |
| 80 Hz | 0.99 | +0.94 (호출 지연 2 ms · 실패 0) |

- gRPC 를 쓰는 이유 — `/ctrl_cmd` 로 보내면 명령이 도달은 하는데(`EgoVehicleStatus.accel` 에 반영) `AUTO_MODE` 에서 가속하지 않았다. gRPC `ControlVehicle` 은 같은 조건에서 즉시 가속한다.
- `tools/morai-grpc-tester` 문서는 AUTO_MODE 에서 `ControlVehicle` 이 무시된다고 적었다. 그쪽은 스크립트가 스폰한 차량이고, 이 Ego 는 차량 네트워크가 ROS(rosbridge 9090)로 등록돼 있다(`GetVehicleNetworkSetting`).
- 조향은 제어 노드가 rad(좌측 +)로 내고 전송 규약은 여기서 붙인다 — ROS 2 는 `convert.to_front_steer`(−1~1 정규화 · 부호 반대), gRPC 는 `SimBootstrap.drive`(rad 그대로). ROS 2 값을 gRPC 로 보내면 경로 반대쪽으로 꺾는다(이탈 1.60 → 4.65 m).

### 차가 안 움직일 때

| 증상 | 볼 것 |
|---|---|
| 아예 안 움직임 | ① 제어 모드 `AUTO_MODE(3)` ② 기어 `D(4)` ③ 시뮬 Start/Resume. 셋 다 이 노드가 뜰 때 건다. 하나만 빠져도 `EgoVehicleStatus.accel` 은 1.0 인데 위치는 그대로다 |
| 상태 줄 `제동 중 — 제어 명령을 아직 못 받았다` | `control.sh` 가 안 떴다. 떠 있으면 `/control/cmd` QoS · DDS 번호(`dds_env`) |
| 배치 뒤 안 움직임 | 배치가 기어를 P 로 세웠다 — 이 노드를 다시 띄운다 |
| 2~3 km/h 로 기어가기만 하고 명령을 안 따름 | 제어 모드가 `KEYBOARD` — 명령 없음과 같다 |
| 경로 반대쪽으로 꺾음 | `steer` 규약 (위 표) |
| 조향·가속이 지령보다 약함 — 곡선에서 밀려 나감 | 상태 줄 `gRPC 송신 N Hz`. 80 Hz 가 안 나오면 실효 조향이 준다 |

### MORAI Network Settings — 채널이 셋이고 따로 연결한다

| MORAI 화면 | 여는 것 | 안 열면 |
|---|---|---|
| `Sensor Setting` | 센서 5종 (rosbridge :9090) | `/eagleeye/*` 가 0건 |
| `Simulator Network` → ROS2 → Connect | `/ego_vehicle_status` · `/object_status` · `/ctrl_cmd` | 발행자·구독자가 **0** |
| `Simulator Network` → GRPC | 기어 · 제어모드 · Start · 주행 명령 | `sim_bootstrap` 이 전부 실패 |

- **GRPC 탭에는 Connect 버튼이 없다.** 실측(26.R1.H3)에서 `Status: Disconnected` 인 채로 7789 소켓은 열려 있었다. TCP 연결과 HTTP/2 핸드셰이크까지 되는데 RPC 응답만 없고, 없는 메서드를 불러도 `UNIMPLEMENTED` 가 아니라 타임아웃이 난다. Simulator 가 여는 포트는 127.0.0.1:7788 · [::]:7789 (둘 다 같은 증상).
- gRPC 가 이 상태면 `morai_io.sh -p control.transport:=ros2` 로 우회한다. Simulator Network 를 ROS2 로 연결하면 `/ctrl_cmd` 구독자가 0 에서 1 이 된다. gRPC 가 하던 제어 모드 AUTO · 기어 D · 차량 배치는 SIM UI 에서 손으로 맞춘다.
- 진단은 [`ros2/scripts/check_sim_link.sh`](../scripts/check_sim_link.sh). `~/.ros_env` 가 없으면 거기서 멈추므로 먼저 만든다(`ROS_DOMAIN_ID=0` · `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`).

## MORAI 메시지 단위 (실측)

| 항목 | 문서 | 실측 |
|---|---|---|
| 메시지 패키지 | `morai_msgs` | `morai_ros2_msgs` (rosbridge 타입 문자열은 여전히 `morai_msgs/…`) |
| 제어 토픽 | `/ctrl_cmd_0` | `/ctrl_cmd` |
| 조향 필드 | `steering`(rad) | `front_steer`, 정규화 −1~1. 실제각 = 값 × 최대조향각 |
| `CtrlCmd.longl_cmd_type` | — | 넣지 않으면 0 으로 나가고 SIM 이 명령을 통째로 무시 |
| `CtrlCmd.brake = 1.0` | — | 9.09 m/s² (0.93 g) |
| 속도 단위 | — | `EgoVehicleStatus.velocity` 는 **m/s**, `ObjectStatus.velocity` 는 **km/h** |
| 각도 단위 | — | `EgoVehicleStatus.heading` · `front_steer_angle` 은 deg, `angular_velocity` 는 deg/s |
| `ObjectStatus.heading` | 단위 없음 | 미검증 — deg 로 본다(`convert.object_heading_rad`) |

## 실주행 검증 — K-City (S15P21A205-91)

인지 · 판단 · 제어 · MORAI 경계 네 노드로 검증 코스(`A219BS010323` · 78 링크 · 3893 m)를 돌렸다. 기록기는 참값(gRPC)으로 채점했다.

| 항목 | 첫 바퀴 (수정 전) | 수정본 1바퀴 |
|---|---|---|
| 완주 | 583.8 s · 3891 m · 사람 개입 없음 · ABORT 0 | 557.5 s · 3888 m · 사람 개입 없음 · ABORT 0 |
| 경로 횡오차 최대 · 95% (참값) | 0.232 · 0.133 m | 0.284 · 0.147 m (0.3 m 초과 0) |
| `/control/cmd` 수신 (5 s 창) | 중앙 28.4 Hz · 27.2~29.0 · 창 116 개 중 12 개가 28 Hz 미만 | 중앙 30.0 Hz · 29.7~30.2 · 창 113 개 전부 28~32 |
| gRPC 송신 | 79~80 Hz · 실패 0 · 감시 제동 0 | 79~80 Hz · 실패 0 · 감시 제동 0 |
| 제어 상태 줄 | 581/581 `위치 인지·객체 인지·판단 PATROL` | 565/565 같음 |

| 시험 | 방법 | 결과 |
|---|---|---|
| 끊김 제동 | 8.08 m/s 주행 중 `control_node` SIGKILL | 0.60 s 뒤 `제어 명령 끊김 0.5 s — 제동한다` · 1.44 s 뒤 정지(참값) |
| 제어 노드 재기동 | 같은 `start_link` 로 다시 띄움 | `제어 명령 수신` 뒤 PATROL 주행 재개 — 기어를 다시 걸지 않는다 |
| 경계 노드 재기동 | 정지 중 SIGTERM 뒤 다시 띄움 | 제동 → 기어 P · KEYBOARD 반납 → AUTO · 기어 D 인수 |
| 정리 | 제어 → 판단 → 기록기 → 경계 SIGINT | 끊김 제동 → `제어권 반납` · 참값 0.0 m/s · 트레이스백 0 |

| 관찰 | 내용 |
|---|---|
| `/control/cmd` 28 Hz | 리포가 /mnt/c(WSL 9P)라 rclpy 로그 한 줄이 92 ms(/tmp 0.28 ms). 1 s 상태 줄이 실행기를 막아 1.00 s 마다 76~138 ms 멈췄다. 상태 줄을 별도 콜백 그룹 · 스레드 2 로 떼어 해결(`a5c1b5d` · `25f170b`) |
| 기동 직후 끊김 제동 한 번 | 제어 노드가 첫 pose 에서 경로를 만드는 0.8 s 동안 명령이 끊긴다. 차가 서 있을 때 한 번뿐이다 |
| 인지 pose 도 같은 멈춤 | `/perception/pose` 1.00 s 마다 최대 123 ms — S15P21A205-95 |

## 상태

| 항목 | 상태 |
|---|---|
| 빌드 · 단위 테스트 | 성공 — 제어 · 판단 · 경계 세 패키지 2 min 1 s · 테스트 51 통과 (2026-09-14) · 공용 · 제어 · 경계 1 min 29 s · 테스트 공용 36 · 제어 52 · 경계 42 (2026-09-15) |
| gRPC 제어 경로 | 확인 — K-City 1바퀴 두 번 (위 검증) |
| ROS 2 `/ctrl_cmd` 제어 경로(`transport: ros2`) | 이번에 검증 안 함 — Simulator Network ROS2 미연결. 2026-09-09 기록은 "명령은 도달, AUTO_MODE 에서 가속 안 함" |
| 참값 중계 `/ground_truth/*` | 단위 테스트만 — gRPC 로 제어하는 동안 MORAI ROS 2 참값 발행자가 0 이라 실주행에서는 흐르지 않는다 |
| 방향지시등 `SetVehicleTailLight` (S15P21A205-94) | 확인 — K-City 1바퀴 전환 19회 · 제어 노드 전환 뒤 10~30 ms 안에 송신 · 실패 0 · 그동안 gRPC 주행 명령 76~80 Hz 유지 (2026-09-14) |
| 신호 상태 조회 · 발행 (S15P21A205-100) | 확인 — K-City 1바퀴 15 분 10.0 Hz · 최대 간격 0.224 s · 신호 43(제어기 7곳 + id 조회 3) · 조회 한 바퀴 21~22 ms · 그동안 gRPC 주행 명령 80 Hz · `traffic_light.enabled false` 면 발행 없음 ([제어 README](../eagleeye_control/README.md) 신호 정지 검증, 2026-09-15) |

## 더 읽을 것

- [`eagleeye_control`](../eagleeye_control/README.md) — `/control/cmd` 를 내는 제어 노드 · 실주행 검증 기록
- [`eagleeye_msgs`](../eagleeye_msgs/README.md) — `ControlCmd` · `TrackedObjectArray` 필드 정의
- 명세 — [§2.4-(7) morai_io 책임](../../docs/spec/03-ROS버전결정.md) · [ICD §3.4](../../docs/spec/06-토픽인터페이스ICD.md) · [인지 GT 사용 규칙](../../docs/spec/07-인지노드.md)
