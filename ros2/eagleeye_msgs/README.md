# eagleeye_msgs — 노드 간 계약 메시지

인지·판단·제어 결과를 프로세스 경계 너머로 보내기 위한 타입 선언. `ament_cmake` 빌드, 실행 코드 없음.

| 메시지 | 토픽 | 발행 → 구독 |
|---|---|---|
| `TrackedObjectArray` (`TrackedObject[]`) | `/perception/tracks` | `perception_node` → `control_node` |
| `TrackedObjectArray` | `/ground_truth/objects` (참값 중계) | `morai_io_node` → `control_node`(`use_gt`) |
| `PatrolState` | `/decision/state` | `decision_node` → `control_node` · comm |
| `FollowTarget` | `/decision/target` | `decision_node` → `control_node` |
| `ControlCmd` | `/control/cmd` | `control_node` → `morai_io_node` |
| `TrafficLightArray` (`TrafficLight[]`) | `/ground_truth/traffic_lights` (시뮬 신호 상태) | `morai_io_node` → `control_node` |
| `AnomalyScore` | `/ai/anomaly` | AI 파트 → `decision_node` |
| `SuspectEvent` | `/decision/event` | `decision_node` → comm |

## 왜 있나

| 질문 | 답 |
|---|---|
| 왜 필요한가 | 인지와 주행이 한 노드였을 때 Track 은 파이썬 객체라 선언이 필요 없었다. 노드를 쪼개면서 결과가 DDS 를 건너야 하고, 그러려면 `.msg` 로 선언된 타입이 있어야 한다 |
| 왜 별도 패키지인가 | `rosidl` 은 `ament_cmake` 에서만 돈다. `ament_python` 인 `eagleeye_perception` 안에 `.msg` 를 넣으면 빌드는 되지만 타입은 생기지 않는다 |
| 왜 인지 패키지 안이 아닌가 | 그러면 `eagleeye_control` 가 타입 하나 때문에 인지 패키지 전체를 의존한다 |

## TrackedObject

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `id` | `uint32` | 0 = 번호 없음 | 프레임 간 유지되는 추적 번호. **0 은 시간 연관을 하지 않은 검출**이라는 뜻이다 — 레이더 · LiDAR 모두 프레임 간 추적으로 번호를 물려받고(LiDAR 는 S15P21A205-132 부터), 두 센서가 번호 발급기를 같이 써서 겹치지 않는다 |
| `classification` | `uint8` | 0 UNKNOWN · 1 VEHICLE · 2 PEDESTRIAN · 3 OBSTACLE | LiDAR 는 군집 **크기**로 가른다(S15P21A205-162) — 가를 수 없으면 3 OBSTACLE 이다. 레이더는 무엇이든 1 VEHICLE 이지만 같은 자리에 LiDAR 가 사람을 보면 2 로 덮는다. 차종(승용 · 트럭)은 카메라가 붙어야 나온다 |
| `position` | `geometry_msgs/Point` | m, 맵 좌표계 | 센서 기준이 아니라 자차 pose 로 변환한 뒤의 값 |
| `velocity` | `geometry_msgs/Vector3` | m/s, 맵 좌표계 | MORAI 레이더 `rangerate` 가 항상 0 이라 프레임 간 추적으로 추정한 값 |
| `heading` | `float32` | rad | 진행 방향. 속도 크기가 작으면 의미 없음 |
| `source` | `string` | `'lidar'` · `'radar'` · `'fused'` · `'ground_truth'` | 값이 이상할 때 어느 경로를 볼지. 참값 중계는 `'ground_truth'`. 현재 융합은 겹치는 레이더 트랙을 그대로 남기므로 `'fused'` 는 아직 나가지 않는다 |
| `confidence` | `float32` | 0~1 | 추적 안정도. 한 프레임만 보인 물체는 낮다. 못 본 값은 0 으로 두므로 정지 물체와 속도 미상 물체는 이 값과 `source` 로만 갈라진다 |
| `size` | `geometry_msgs/Vector3` | m, 0 = 모른다 | 관측된 크기 — `x` 수평 긴 변 · `y` 수평 짧은 변 · `z` 지면 위 높이. **물체 방향은 모른다**: 같은 차가 뒤에서는 1.8 m, 옆에서는 4.5 m 로 잡혀 '길이 · 폭' 이 아니다. 레이더 단독 트랙과 분류 거리(40 m) 밖은 0 |

## TrackedObjectArray

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | `stamp` 는 **이 결과를 만든 센서 프레임 시각**. 발행 시각이 아니다 — 주행 쪽이 인지 결과의 지연을 재야 한다 |
| `objects` | `TrackedObject[]` | 한 프레임의 인지 결과. 비어 있어도 `header` 는 온다 |

## PatrolState

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` 는 발행 시각 |
| `state` | `uint8` | `STATE_PATROL` 0 · `STATE_OBSERVE` 1 · `STATE_REPORT` 2 · `STATE_TRACKING` 3 · `STATE_HANDOVER` 4 · `STATE_RETURN` 5 · `STATE_ABORT` 6 | 명세 §3.7-(1) 상태 코드 |
| `target_id` | `uint32` | 0 = 대상 없음 | 추적 대상의 `TrackedObject.id` |
| `risk_score` | `float32` | 0~100 | 명세 §3.7-(2) 위험도. 산정 전에는 0 |
| `observe_elapsed` | `float32` | s | OBSERVE 진입 뒤 경과 시간. OBSERVE 가 아니면 0 |
| `abort_reason` | `string` | ABORT 일 때만 | 예) `경로 이탈 6.3 m` · `과속 31.2 m/s` |

| 항목 | 값 |
|---|---|
| 주기 | 10 Hz — 바뀔 때만이 아니라 계속 낸다. 끊기면 판단 노드가 죽은 것 |
| QoS | RELIABLE · TRANSIENT_LOCAL · depth 10 (ICD §(4) 이벤트/상태) — 늦게 뜬 구독자도 마지막 상태를 받는다 |

## FollowTarget

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` 는 발행 시각 |
| `mode` | `uint8` | `MODE_PATROL` 0 · `MODE_FOLLOW` 1 · `MODE_HOLD` 2 · `MODE_RETURN` 3 | 차량 거동. `PatrolState.state` 와 다른 축 — 상태가 PATROL 이어도 경로·측위가 없으면 HOLD |
| `target_id` | `uint32` | 0 = 대상 없음 | 추종 대상의 `TrackedObject.id` |
| `desired_gap` | `float32` | m | FOLLOW 차간거리. 다른 모드에서는 0 |
| `desired_speed` | `float32` | m/s | FOLLOW 속도. 다른 모드에서는 0 — PATROL 속도는 제어 노드가 경로 곡률·제한속도로 정한다 |

| 항목 | 값 |
|---|---|
| 주기 | 10 Hz |
| QoS | RELIABLE · VOLATILE · depth 1 (ICD §(4) 제어 지령) — 지난 지령이 늦게 뜬 제어 노드에 배달되지 않는다 |
| 끊기면 | 제어 노드가 제동한다. 마지막 PATROL 을 믿고 달리지 않는다 |

## ControlCmd

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` 는 발행 시각 |
| `throttle` | `float32` | 0~1 | 가속 페달. 속도 PID 는 제어 노드가 하고 그 결과 페달값을 싣는다 |
| `brake` | `float32` | 0~1 | 브레이크 페달 |
| `steering` | `float32` | rad, 좌측 + | 앞바퀴 조향각. 최대조향각 안의 값 |
| `turn_signal` | `uint8` | 0 소등 · 1 좌 · 2 우 · 3 비상 (`TURN_SIGNAL_*`) | 방향지시등. 제어 노드가 순찰 경로로 정한다 — 교차로 좌·우회전 · 차선 변경 30 m 전부터 지날 때까지, 판단 ABORT 면 비상 (S15P21A205-94) |

| 항목 | 값 |
|---|---|
| 주기 | 30 Hz (ICD §(3)) |
| 방향지시등 전송 | `morai_io_node` 가 값이 바뀔 때 gRPC `SetVehicleTailLight`(번호가 같다)로 보내고 ROS 2 `/lamps` 도 낸다. 모르는 값은 소등 |
| QoS | RELIABLE · VOLATILE · depth 1 (ICD §(4) 제어 지령) — 지난 명령이 늦게 뜬 `morai_io_node` 에 배달되지 않는다 |
| 끊기면 | `morai_io_node` 가 0.5 s 뒤 제동한다. 마지막 스로틀을 계속 보내지 않는다 |
| 전송 규약 | `morai_io_node` 가 붙인다 — gRPC `ControlVehicle.steer` 는 rad 그대로, ROS 2 `CtrlCmd.front_steer` 는 최대조향각으로 나눈 −1~1 · 부호 반대 |

## TrafficLight · TrafficLightArray

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` 는 신호를 읽은 시각 |
| `source` | `string` | `'sim'` · `'camera'` | 어디서 온 상태인지. 지금은 `'sim'` 뿐이다 |
| `lights[].id` | `string` | MGeo `traffic_light_set.json` 의 `idx` | 받는 쪽이 같은 맵에서 그 신호가 물린 링크(정지선)를 찾는다. 시뮬레이터 gRPC 신호 id 와 같다 |
| `lights[].color` | `uint16` | 비트 조합 — `COLOR_RED` 1 · `COLOR_YELLOW` 4 · `COLOR_GREEN` 16(직진) · `COLOR_LEFT` 32(좌회전) | MORAI `TrafficLightColor` 와 같은 값. 48 = 직진 녹 + 좌회전 녹 · 20 = 황 + 직진 녹. 64 이상 비트도 받은 그대로 싣는다 |

| 항목 | 값 |
|---|---|
| 토픽 | `/ground_truth/traffic_lights` — 시뮬레이터 신호 상태는 참값이라 `/ground_truth/` 아래에 둔다(명세 07 GT 사용 규칙 · 리뷰에서 바로 보이게). 제어 노드가 운영 경로에서 구독하는 유일한 참값이다 |
| 주기 · QoS | 10 Hz · SensorData (BEST_EFFORT · VOLATILE · 1) |
| 빠진 신호 | 조회에 실패한 교차로의 신호는 목록에서 빠진다 — 받는 쪽은 신호마다 도착 시각으로 나이를 잰다 |
| 끊기면 | 제어 노드가 그 신호를 넘으면 안 되는 색으로 보고 정지선 앞에 선다(`traffic_light.stale_sec` 1 s) |
| 카메라 인지로 바꿀 때 | 같은 타입을 `/perception/traffic_lights` 로 `source` `'camera'` 를 달아 내고, 제어 노드 `traffic_light.topic` 만 바꾼다 |

## AnomalyScore

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` 는 AI 가 판정한 시각 |
| `track_id` | `uint32` | — | 점수를 매긴 `TrackedObject.id` |
| `score` | `float32` | 0~1 | 이상 점수 |
| `evidence_codes` · `evidence_values` | `string[]` · `float32[]` | 명세 12 §4.2 표준 코드 | 같은 순서. 표에 없는 코드는 판단 노드가 값과 함께 버린다 |
| `window_sec` | `float32` | s | 판정에 쓴 관측 구간 |
| `model_version` | `string` | 예) `iforest_v3` | 관제 DB 에 저장된다(명세 12 §4.3) |

| 항목 | 값 |
|---|---|
| 주기 | ≥ 5 Hz · 트랙마다 한 건(동시 대상 최대 5대) — 명세 12 §4.1 |
| QoS | 판단 노드 구독은 BEST_EFFORT · VOLATILE · depth 10 — 어느 발행 QoS 와도 맞는다. ICD §(4) 에 이 토픽 프로파일이 없다 |
| 끊기면 | 판단 노드가 1 s 뒤 α 1.0(룰 베이스만)으로 폴백하고 로그를 남긴다(명세 08 §3.7-(3)) |

## SuspectEvent

| 필드 | 타입 | 단위·값 | 의미 |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` 는 발행 시각 |
| `event_id` | `string` | UUID | 같은 사건의 REPORT · UPDATE · HANDOVER · ABORT 가 같은 값을 쓴다 |
| `event_type` | `uint8` | `EVENT_REGISTER` 0 · `EVENT_REPORT` 1 · `EVENT_UPDATE` 2 · `EVENT_HANDOVER` 3 · `EVENT_ABORT` 4 | 사건 종류 |
| `track_id` | `uint32` | — | 대상 `TrackedObject.id` |
| `plate_no` · `vehicle_desc` | `string` | 빈 문자열 | 카메라 인지 전 |
| `risk_score` | `float32` | 0~100 | `PatrolState.risk_score` 와 같은 값 |
| `suspect_lat` · `suspect_lon` · `patrol_lat` · `patrol_lon` | `float64` | WGS84 도 | 맵 좌표를 MGeo 원점(UTM 52N)으로 바꾼 값(`eagleeye_common.geo`). 원점을 모르면 0 |
| `suspect_heading` · `suspect_speed` | `float32` | rad(맵 x 축 0 · 반시계 +) · m/s | 대상 트랙 속도에서 |
| `evidence_codes` · `evidence_values` | `string[]` · `float32[]` | 표준 코드 | 룰 코드별 위험도 기여분(감쇠 뒤). AI 점수를 쓴 트랙이면 룰에 없는 AI 코드를 AI 값으로 붙인다 |

| 항목 | 값 |
|---|---|
| 내는 때 | REPORT 에 들어갈 때 `EVENT_REPORT`, 보고한 대상을 놓을 때(ABORT · 추종 포기) `EVENT_ABORT`. REGISTER · UPDATE · HANDOVER 는 S15P21A205-103 — 관제 API 는 확정 사건만 등록한다(명세 14 §7.5) |
| QoS | RELIABLE · TRANSIENT_LOCAL · depth 10 (ICD §(4) 이벤트/상태) |

## 왜 MORAI ObjectStatus 를 쓰지 않았나

| 항목 | `morai_ros2_msgs/ObjectStatus` | 결과 |
|---|---|---|
| `confidence`·`source` | 없음 | 속도 0 이 정지인지 미상인지 구분 불가 |
| `velocity` 단위 | km/h | 내부 표준 m/s 와 충돌. 경계마다 3.6 환산 |
| 참값과의 구분 | `/object_status`(시뮬 참값)와 같은 타입 | 인지 결과와 참값을 타입으로 구분 못 함 |
| 의존 방향 | `morai_ros2_msgs` 필요 | 인지 패키지가 MORAI 를 알게 됨 |

참값 중계(`/ground_truth/objects`, S15P21A205-91)는 이 타입을 쓴다. 인지 결과와의 구분은 타입이 아니라 토픽 이름과 `source`(`'ground_truth'`)로 하고, 운영 경로는 그 토픽을 구독하지 않는다(제어 노드 `use_gt: false`).

## 빌드 제약 — 한글 경로에서 실패

| 패키지 | 이 리포 경로 | ASCII 경로 |
|---|---|---|
| `eagleeye_perception` | 성공 (14.5s) | — |
| `eagleeye_control` | 성공 (26.0s) | — |
| **`eagleeye_msgs`** | **실패** | **성공 (8.1s)** |

리포 경로에 한글(`특화프로젝트`)이 들어 있어 `rosidl`(CMake)이 `.idl` 생성 단계에서 깨진다.
오류는 `CMake Error ... rosidl_generate_interfaces.cmake:240 (list): list index: 1 out of range`
이고, 메시지에 찍히는 경로는 한글 앞부분이 통째로 잘려 나와 원인이 드러나지 않는다.
같은 파일이 ASCII 경로에서는 빌드되므로 메시지 정의 자체는 정상이다.

| 해법 | 방법 | 대가 |
|---|---|---|
| 리포를 ASCII 경로에 둔다 | 리포 전체를 `~/eagleeye_ws` 등 한글 없는 경로로 옮겨 빌드 | 팀원 전원이 경로를 바꿔야 한다 |
| 별도 ASCII 워크스페이스 | `eagleeye_msgs` 만 ASCII 워크스페이스에 복사해 빌드 → `source <ws>/install/setup.bash` 후 나머지 빌드 | 메시지를 고칠 때마다 복사해야 한다 |

같은 원인으로 `cyclonedds.xml` 도 한글 경로에서 조용히 무시된다 (각 노드 README 참고).

## ICD 와의 관계 — MR 리뷰 필요

[토픽 인터페이스 ICD](../../docs/spec/06-토픽인터페이스ICD.md) §(3) 이 `/perception/tracks` 를 `eagleeye_msgs/TrackedObjectArray` 로 지정해 뒀으나 패키지가 없었다. 이 패키지가 그 구현이다.
**필드는 ICD 초안과 다르고 아직 팀 합의 전이다. 변경은 양 팀 리뷰 대상이다.**

| 항목 | ICD 초안 | 현재 | 이유 |
|---|---|---|---|
| 좌표 | `rel_x`·`rel_y` (자차 기준) | `position` (맵 좌표) | 주행이 맵 좌표로 경로를 따라간다 |
| 속도 | `rel_vx`·`abs_speed` (스칼라) | `velocity` (성분) | 진행 방향을 내려면 성분이 필요하다 |
| 분류 | `obj_class` 0:car 1:truck 2:bus 3:police | `classification` 0~3 | 센서만으로 차종을 못 가른다 |
| 없는 필드 | `bbox`·`age`·`lateral_offset`·`heading_rate`·`flow_speed` | 없음 | 카메라 인지·차로 인지 미구현 |
| 추가 필드 | — | `source`·`confidence` | 어느 센서에서 왔는지, 얼마나 믿을지 |

`PatrolState` · `FollowTarget` 은 필드가 ICD §3.5 와 같다.

| 메시지 | 필드 | ICD 에 없는 것 | 이유 |
|---|---|---|---|
| `PatrolState` | §3.5 그대로 | 상수 `STATE_*` | 상태 코드를 숫자 대신 이름으로 비교한다. 값은 §3.7-(1) 코드 |
| `FollowTarget` | §3.5 그대로 | 상수 `MODE_*` | 같은 이유. 값은 §3.5 주석(0 PATROL · 1 FOLLOW · 2 HOLD · 3 RETURN) |

`ControlCmd` 는 ICD §(3) 에 이름만 있고 필드가 없다(1주차 확정 예정이었다). 필드는 S15P21A205-91 착수 전에 정했다.

| 항목 | ICD | 현재 | 이유 |
|---|---|---|---|
| 필드 | 미정의 | `throttle` · `brake` · `steering` | 실주행으로 검증된 방식(스로틀 PID + gRPC 80 Hz 송신) 그대로 |
| 종방향 지령 | §3.4-(2) 속도 지령(`longl_cmd_type=2`)으로 시작 | 스로틀 · 브레이크 | 속도 PID 는 제어 노드에 두고 `morai_io` 는 송신만 맡는다 |

`TrafficLightArray` 는 ICD 에 없다 — 명세에 신호등 토픽 · 메시지 · 담당이 없어 S15P21A205-100 착수 때 정했다. ICD 반영은 S15P21A205-97.

`AnomalyScore` · `SuspectEvent` 는 필드가 ICD §3.5 와 같다 — `SuspectEvent` 에 상수 `EVENT_*` 만 더했고, ICD 에 없던 단위(위경도 도 · 방향 rad · 속력 m/s)를 주석에 적었다(S15P21A205-102).

## 상태

| 항목 | 상태 |
|---|---|
| 빌드 | ASCII 경로 성공 · 리포 경로 실패 (2026-09-11 실측). `PatrolState` · `FollowTarget` 추가 뒤 ASCII 경로 재빌드 성공 10.3 s (2026-09-13) · `ControlCmd` 추가 뒤 14.2 s (2026-09-14) |
| `PatrolState` · `FollowTarget` 필드 | `ros2 interface show` 결과가 ICD §3.5 와 일치 — 상수 `STATE_*` · `MODE_*` 만 더함 (2026-09-13) |
| 실제 송수신 | **검증** — `perception_node` 가 낸 `/perception/tracks` 를 제어 노드가 받아 K-City 순환 1바퀴 완주 (2026-09-13 · S15P21A205-76) |
| `PatrolState` · `FollowTarget` 송수신 | **검증** — `decision_node` → `control_node`, K-City 1바퀴 동안 각 6244건 · 10.00 Hz (2026-09-13 · S15P21A205-90) |
| `ControlCmd.turn_signal` 송수신 | **검증** — `control_node` → `morai_io_node`, K-City 1바퀴 전환 19회 · 전달 10~30 ms (2026-09-14 · S15P21A205-94) |
| `TrafficLight` · `TrafficLightArray` | ASCII 경로 빌드 10 s · 상수 1 · 4 · 16 · 32 확인 · **송수신 검증** — `morai_io_node` → `control_node`, K-City 1바퀴 15 분 10.0 Hz · 신호 43 · 정지선 14곳 위반 0 (2026-09-15 · S15P21A205-100) |
| `AnomalyScore` · `SuspectEvent` | ASCII 경로 빌드 22 s · `ros2 interface show` 필드 7 · 15 가 ICD §3.5 와 같음 · 상수 0~4 확인 · `AnomalyScore` **송수신 검증** — 가짜 발행 30건(5 Hz)을 `decision_node` 가 받아 결합 · 멈춘 뒤 1 s 에 폴백 로그. `SuspectEvent` 는 발행자만 확인 — REPORT 사건 내용은 이상주행 차량(시험 차량) 뒤 (2026-09-15 · S15P21A205-102) |
