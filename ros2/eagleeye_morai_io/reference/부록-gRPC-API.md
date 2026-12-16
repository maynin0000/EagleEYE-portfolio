# 부록 — MORAI gRPC API 전체 레퍼런스

93개 RPC 전수. 필드·enum 은 `grpc/proto/morai/` 의 정의 그대로이고, 설명은 [MORAI 공식 grpc-docs](https://morai-autonomous.github.io/grpc-docs/)(master 브랜치)와 대조했다. 공식 설명이 없는 항목은 `(proto 기준)` 으로 표시한다.

복원본은 MORAI 공개 저장소 `MORAI-DriveExample_GRPC` 의 생성 C# 에서 추출한 **24.R1 세대**다. 시뮬레이터는 26.R1.H3 이므로 서비스 레이아웃이 다를 수 있다.

**사용 표기** — ● 사용 · ◐ 조건부·대체 · ○ 미사용(사유 병기) · ? 미검토

---

## 0. 공통 규약

| 항목 | 내용 |
|---|---|
| 접속 | `127.0.0.1:7789`, TLS 없음 (`insecure_channel`) |
| 패키지 | `morai_sim_api` + 서비스별 하위(`.actor`, `.environment`, `.map`, `.scenario`, `.sensor`, `.simulation`, `.simualtor`(오타가 정본), `.infrastructure`, `.util`) |
| 스트리밍 | **없다. 93개 전부 unary.** 시계열은 ROS 2 토픽으로 받고 gRPC 는 설정·이벤트·단발 조회에 쓴다 |
| 공통 응답 | `Result { StatusCode status; string description; string custom_message; }` |
| `StatusCode` | `UNKNOWN_FAILURE = 0` · `SUCCESS = 1` — **실패가 0이다.** `if res.status:` 같은 진위 판정 대신 `== SUCCESS` 로 비교한다 |
| 공통 대상 | `ObjectInfo { ObjectIdentifier id; ObjectType object_type; string client_key; }` |
| `ObjectType` | `UNSPECIFIED=0 · VEHICLE=1 · PEDESTRIAN=2 · OBSTACLE=3 · SPAWN_POINT=4` |
| `client_key` | 세션 식별자. `Simulation.Start` 에서 정하고 이후 모든 호출에 같은 값을 넣는다. 빈 문자열이면 다른 세션의 액터까지 걸린다 |

---

## 1. Actor (38개)

차량·보행자·장애물의 생성·제어·조회. 이상주행 주입이 전부 여기 있다.

### 1-1. 생성 · 삭제

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `SpawnVehicle` | `VehicleSpawnParam` → `Result` | `spawn_info{actor_info, transform, model_name, label, color}` · `velocity` · `pause` · `multi_ego` | 차량 생성. **`multi_ego=true` 로 두 번째 Ego** | ● |
| `SpawnPedestrian` | `PedestrianSpawnParam` → `Result` | `spawn_info` · `velocity` · `active_dist` · `move_dist` · `start_action` · `waypoints` | 보행자 생성. `start_action` 은 `PedestrianBehavior` | ◐ |
| `SpawnObstacle` | `ObstacleSpawnParam` → `Result` | `spawn_info` · `scale` | 장애물 생성 | ◐ |
| `DestroyActor` | `ObjectInfo` → `Result` | — | 개별 삭제 | ● |
| `DestroyAllActors` | `StringValue`(client_key) → `Result` | — | **리셋 대용.** 전용 Reset RPC 가 없다 | ● |

`PedestrianBehavior` = `ONCE=1 · CLOSED_LOOP=2 · REPEAT=3 · LOOP=4 · NEW_PATH=5 · STAND=6`
`VehicleClass` = `SEDAN=1 · SUV=2 · BUS=3 · TRUCK=4 · WAGON=5 · MISC=6 · MPV=7 · CUSTOM=8 · RANDOM=9`

### 1-2. 제어

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `ControlVehicle` | `VehicleCtrlCmd` → `Result` | `long_cmd_type` · `throttle` · `brake` · `steer` · `velocity` · `acceleration` · `frame` | "차량 제어". **이상주행 8종 중 7종의 전달 경로** | ● |
| `ControlPedestrian` | `PedestrianCtrlCmd` → `Result` | `direction` · `speed` | "보행자 제어" | ○ 시나리오 배치로 충분 |
| `ControlObstacle` | `ObstacleCtrlCmd` → `Result` | `mode` · `frame` · `velocity_x` · `velocity_y` · `yaw_rate` · `height` | 장애물 제어. `mode` 는 `ObjectControlModeType` = `NORMAL=0 · WAYPOINT=1 · KINEMATICS=2` | ? |

### 1-3. 조회

| RPC | 요청 → 응답 | 응답 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `GetActorState` | `ObjectInfo` → `ActorState` | `bounding_box` · `transform` · `velocity` · `angular_velocity` · `acceleration` · `vehicle_state` · `global_velocity` | 단건 조회. **timestamp 가 없다** | ◐ |
| `GetAllActorsState` | `GetAllActorsFilter{client_key, vehicle, pedestrian, obstacle}` → `ActorStates` | `states[]` · `sync_mode_tick_count` · `timestamp` | **참값 취득의 주 경로.** 단일 호출이라 동시각 스냅샷이 보장된다 | ● |
| `GetVehicleSpec` | `ObjectInfo` → `VehicleSpec` | `sub_category` · `length` · `width` · `height` · `wheel_base` · `front_overhang` · `rear_overhang` · `dynamics_level[]` · `max_steering_angle` · `wheel_radius` | Pure Pursuit 파라미터, 조향 정규화 분모, 차폭 실측 | ● |
| `GetVehicleControlMode` | `ObjectInfo` → `CurVehicleControlMode{mode}` | — | 현재 제어모드 확인 | ● |
| `GetOptionName` | `ObjectInfo` → `StringValue` | — | 차량 옵션 이름 (proto 기준) | ○ |
| `GetVehicleNetworkSetting` | `ObjectInfo` → `NetworkProtocolSetting{comm_type, items[]}` | — | 차량 통신 설정 조회 | ○ |

`ActorState` 에 시각이 없고 `ActorStates.timestamp` · `sync_mode_tick_count` 에만 있다. 순찰차와 대상을 `GetActorState` 로 따로 조회하면 서로 다른 시점이 되어 상대속도·상대 횡위치가 오염된다.

### 1-4. 상태 설정

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `SetTransform` | `SetTransformParam` → `Result` | `transform` | 위치·자세 강제 지정 | ● |
| `SetVelocity` | `SetVelocityParam` → `Result` | `velocity` | 속도 지정 | ◐ 초기 속도 |
| `SetPause` | `EnableActor{enable}` → `Result` | — | "Pause/Resume" | ◐ |
| `SetAI` | `EnableActor{enable}` → `Result` | — | "AI On/Off" | ◐ |
| `SetPhysics` | `EnableActor{enable}` → `Result` | — | "Physics On/Off" | ○ 물리를 끄면 가속도 라벨이 가짜가 된다 |
| `SetScale` | `ActorScale{scale}` → `Result` | — | 크기 배율 | ○ |
| `SetVehicleGear` | `VehicleGear{gear}` → `Result` | `GearMode` = `M=0 · P=1 · R=2 · N=3 · D=4 · L=5` | 기어 | ○ 후진 시나리오 미채택 |
| `SetVehicleTailLight` | `VehicleTailLight{signal}` → `Result` | `VehicleTurnSignal` = `UNSPECIFIED=0(소등) · LEFT=1 · RIGHT=2 · ALL=3` | 지시등 | ● |
| `SetObstacleAnimation` | `AnimationParam` → `Result` | `enabled` · `object_type` · `animation_key` | `AnimationObjectType` = `CROSSING_GATE=1` — 차단기 | ○ |
| `SetTrainSignalLight` | `TrainSignalLightInfo{color}` → `Result` | — | 철도 신호등 | ○ |
| `SetPedestrianWaypoint` | `PedestrianWaypointInfo` → `Result` | `is_create` · `waypoints` | 보행자 경로 지정 | ◐ 횡단 보행자 대조군 |
| `SetVehicleNetwork` | `NetworkConfig` → `Result` | `enabled` · `comm_type` · `frame_rate` · `protocol_settings` · `ip_settings[]` | 차량 상태·제어 pub/sub 설정. `NetworkCommType` = `UDP=1 · TCP=2 · ROS=3 · LCM=4 · SERIAL=5 · ROS_AUTO=6 · APOLLO=7` | ◐ ROS 2 브리지 |

### 1-5. 거동 주입

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `SetVehiclePathOffset` | `VehiclePathOffset` → `Result` | `value` · `lat_bias_mode` | "차량의 Path offset 설정" | ◐ |
| `SetVehicleDisturbance` | `VehicleDisturbance` → `Result` | `situation` · `behavior` · `duration` · `magnitude` | "차량의 Disturbance 설정" | ◐ |
| `SetVehicleFaultInjection` | `VehicleFaultInjection` → `Result` | `type` · `control[]` · `tire[]` · `sensor[]` | "차량의 Fault injection 설정" | ○ 강도 필드 없음 |
| `SetVehicleLimiter` | `VehicleLimiter` → `Result` | `limiter_type` · `min_saturation` · `max_saturation` · `falling_rate` · `rising_rate` · `reset` | "차량의 Limiter 설정" | ● 가드·강도 제2축 |

### 1-6. 동역학

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `SetVehicleDynamicsSteer` | `VehicleDynamicsSteer` → `Result` | `max_steer_angle` · `reset` | 최대 조향각 | ○ **우리 조향 정규화식의 분모다. 바꾸면 실제 조향각이 조용히 재스케일된다** |
| `SetVehicleDynamicsSpeedLimit` | `VehicleDynamicsSpeedLimit` → `Result` | `speed_limiter` · `speed_limit` [m/s] · `reset` | 속도 상한 | ● 급가속 run 의 과속 캡 |
| `SetVehicleDynamicsMass` | `VehicleDynamicsMass` → `Result` | `mass` · `reset` | 질량 | ○ 트랙션 한계에서 무효 |

### 1-7. 주행 지시

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `SetVehicleRoute` | `VehicleRoute` → `Result` | `decision_range` · `links[]`(`LinkInfo{id, waypoint_idx}`) | "차량의 Route 설정" | ○ **크루즈 모드 전용.** 순찰차는 모드 3이라 못 쓴다 |
| `SetVehicleDestination` | `VehicleDestination` → `Result` | `decision_range` · `position` | 좌표로 목적지 지정 | ○ 위와 같음 |
| `SetVehicleEgoCruise` | `EgoCruiseControl` → `Result` | `cruise_on` · `cruise_type` · `link_speed_ratio` [%] · `constant_velocity` [m/s] | "Ego 차량의 Cruise 설정" | ● 정상 대조군 |
| `SetVehicleSteer` | `VehicleSteer{steer}` → `Result` | — | 조향 단발 지정 | ◐ unary 라 주기 제어엔 부적합 |
| `SetVehicleControlMode` | `VehicleControlModeParam{mode}` → `Result` | — | "차량의 제어 모드 설정" | ● |

---

### 보충 ① `ControlVehicle` — 이상주행의 전달 경로

```
message VehicleCtrlCmd { ObjectInfo actor_info=1; LongCmdType long_cmd_type=2;
                         double throttle=3; double brake=4; double steer=5;
                         double velocity=6; double acceleration=7; uint32 frame=8; }
LongCmdType  UNSPECIFIED=0 · THROTTLE=1 · SPEED=2 · ACCELERATION=3 · GHOST=4
```

| 필드 | 공식 설명 |
|---|---|
| `long_cmd_type` | "1: Throttle control, 2: Velocity control, 3: Acceleration control" |
| `throttle` / `brake` | "0~1 범위" |
| `steer` | "range : [-1,1]" — 조향각[rad] ÷ `max_steering_angle` |
| `velocity` | `long_cmd_type == 2` 일 때만 유효 |
| `acceleration` | `long_cmd_type == 3` 일 때만 유효 |
| `frame` | "sync mode일 때만 의미 있음" |

**조향과 가감속이 한 메시지에 들어가고 축 분리 플래그가 없다.** 모드 4·5 에서 사용하지 않는 축 필드가 무시되는지는 확인 대상이다(→ 05). `steer` 만 채우면 `long_cmd_type=UNSPECIFIED(0)` 에 `throttle=brake=0` 이 나가 차가 타력주행으로 멈춘다 — **종방향 지령을 반드시 함께 채운다.**

주기 제어는 동기 모드 + `frame` 으로 한다. `tick_period=100` 기준 10 Hz 는 5 프레임 간격이다.

### 보충 ② `SetVehicleControlMode` — 모드 7종

| 값 | 이름 | 조향(횡) | 가감속(종) | 등급 |
|:---:|---|:---:|:---:|:---:|
| 1 / 2 | `KEYBOARD` / `GAME_WHEEL` | 사람 | 사람 | |
| 3 | `AUTO_MODE` (AV-ExternalCtrl) | 외부 | 외부 | [확인] |
| 4 | `AUTO_MODE_LATERAL` | 외부 | 시뮬 | [미확인] |
| 5 | `AUTO_MODE_LONGITUDINAL` | 시뮬 | 외부 | [미확인] |
| 6 | `CRUISE_MODE` (AV-MORAI Built-In) | 시뮬 | 시뮬 | [확인] |
| 7 | `SYNCHRONOUS_MODE` | — | — | 동기 수집 시 전환 |

4·5 의 방향성은 enum 이름 기준 추론이다 — 모드 3이 전체 외부이므로 4·5 는 그 부분집합으로 읽는다. **24.R2 에서는 같은 숫자 4가 `cruisemode` 였으므로** 구버전 예제의 숫자를 그대로 쓰면 정반대 모드가 걸린다. 판정은 05, 반대로 나오면 이 표를 뒤집는다.

### 보충 ③ `SetVehiclePathOffset`

```
message VehiclePathOffset { ObjectInfo actor_info=1; float value=2; PathOffsetType lat_bias_mode=3; }
PathOffsetType  UNSPECIFIED=0 · FIX=1 · RANDOM_GAUSSIAN=2 · END=3
```

| 값 | 공식 설명 |
|---|---|
| `FIX` | "설정 값으로 고정" |
| `RANDOM_GAUSSIAN` | "Gaussian distribution (zero mean, unit variance)" — `value` 가 여기 곱해지는 스케일일 개연성 |

`value` 의 **단위·범위가 문서에 없다.** 매뉴얼 UI 표기는 −100~100 %. 내장 경로추종기에 거는 횡바이어스이므로 모드 6 차량에만 의미가 있을 것으로 보이며, Ego 적용 여부도 미확인이다(기능 출처가 "NPC Tracking Path Offset"). `scenario/spawn_point.proto` 에 이름·값이 동일한 쌍둥이 `LatBiasMode` 가 있다.

### 보충 ④ `SetVehicleDisturbance`

```
message VehicleDisturbance { ObjectInfo actor_info=1; DisturbanceLocation situation=2;
                             DisturbanceType behavior=3; float duration=4; float magnitude=5; }
DisturbanceLocation  ACCEL=0 · BRAKE=1 · STEER=2 · HAND_BRAKE=3
DisturbanceType      NONE=0 · PULSE=1
```

| 필드 | 공식 설명 |
|---|---|
| `situation` | "Accel 장애" / "Brake 장애" / "Steering 장애" / "Hand brake 장애" |
| `behavior` | **`NONE=0` = "continuous" · `PULSE=1` = "instantaneous"** |
| `duration` | "지속 시간 (초)" |
| `magnitude` | "장애 정도" — 범위 미문서화 |

**지속 외란과 순간 외란이 둘 다 있다.** 사행(지그재그)도 이 API 의 후보가 된다.

동시에 함정이다 — **`NONE=0` 은 "끄기"가 아니다.** `behavior` 를 안 채우면 0(continuous)이 들어가 의도치 않은 지속 외란이 걸리고, 끄는 enum 값이 없어 해제는 `duration` 만료뿐이다. 정상·대조군 코드는 이 메시지를 아예 만들지 않는다.

### 보충 ⑤ `SetVehicleLimiter`

```
message VehicleLimiter { ObjectInfo actor_info=1; VehicleLimiterType limiter_type=2;
                         float min_saturation=3; float max_saturation=4;
                         float falling_rate=5; float rising_rate=6; bool reset=7; }
VehicleLimiterType  ACCEL=0 · BREAK=1 · STEER=2
```

| 필드 | 공식 설명 |
|---|---|
| `min_saturation` | 가속·제동은 0, 조향은 −1 |
| `max_saturation` | 전부 1 |
| `falling_rate` | 가속·제동은 음수, 조향은 −rad/s |
| `rising_rate` | 가속·제동은 양수, 조향은 rad/s |

**값을 만들지 못하고 깎기만 하는 셰이퍼다.** 페달값(0~1)·조향값(−1~1)의 포화와 변화율을 제한한다. 급조향의 강도 제2축(STEER rate [rad/s] — 속도 비의존이라 매 tick 재계산이 사라진다)과 이상 강도 상한 고정에 쓴다. 내장 명령에도 걸리는지는 미확인이다.

### 보충 ⑥ `SetVehicleFaultInjection` — 미사용

```
message VehicleFaultInjection { ObjectInfo actor_info=1; VehicleFaultType type=2;
                                repeated FaultInjectionCtrl control=3;
                                repeated FaultInjectionTire tire=4;
                                repeated FaultInjectionSensor sensor=5; }
message FaultInjectionCtrl { VehicleFaultLocation fault_location=1;
                             VehicleFaultClass fault_class=2;
                             VehicleFaultSubclass fault_subclass=4; }   ← 필드 3 결번

VehicleFaultType      CONTROL=0 · TIRE=1 · SENSOR=2
VehicleFaultLocation  UNSPECIFIED=0 · ACCEL=2 · BRAKE=3 · STEERING=4
VehicleFaultClass     UNSPECIFIED=0 · TIMING=1 · DATA=2 · HARDWARE=3
VehicleFaultSubclass  LOSS_AND_TIMEOUT=101 · DELAYED=102          (TIMING)
                      OPEN=201 · SHORT=202 · OFFSET=203 ·
                      STUCK_IN_RANGE=204 · OUT_OF_DATA=205 ·
                      DRIFT_AND_OSCILLATION=206                    (DATA)
                      PUNCTURE=301 · TRANSFORM=302                 (HARDWARE)
```

이름만 보면 `DRIFT_AND_OSCILLATION`(조향 진동)·`OFFSET`(조향 편향)·`DELAYED`(제동 지연)가 이상주행 그 자체로 보인다. 배제한 이유는 셋이다.

1. **강도 파라미터 필드가 없다.** `FaultInjectionCtrl` 은 위치·분류·세부분류 3필드뿐이라 데이터셋의 강도 축을 만들 수 없다
2. 문서에서 확인되는 구현은 Timing 계열·타이어 펑크·센서 위치 오프셋뿐이고, **DATA 계열 201~206 은 설명이 없다**
3. 동작이 "고장 직전 마지막 입력값 유지" = 동결에 가깝다 — 노이즈가 아니다. 차량 결함 라벨이지 음주 라벨이 아니다

---

## 2. Simulation (16개)

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `Start` | `StartParam` → `Result` | `map_and_vehicle` · `ego_setting` · `ego_transform` · `ego_cruise_setting` · `mode` · `simulation_settings` · `client_key` | "시뮬레이션 시작". 맵 로드 + Ego 생성 + 시나리오·센서 설정을 한 호출로 | ● |
| `Stop` | `StringValue`(client_key) → `Result` | — | "시뮬레이션 종료" — 해당 client_key 의 차량이 삭제된다 | ● |
| `Pause` / `Resume` | `Empty` → `Result` | — | "시뮬레이션 일시 정지" / "재개" | ◐ |
| `GetSynchronousMode` | `Empty` → `SyncMode` | `type` · `tick_period` | "시뮬레이션 모드 조회" | ● |
| `SetSynchronousMode` | `SyncMode` → `Result` | `type` · `tick_period` | 동기 모드 설정. `SyncModeType` = `TIME_MANAGEMENT=1 · SYNCHRONOUS=2` | ● |
| `Tick` | `Int32Value` → `SyncTimestamp{frame_count, elapsed_time}` | — | **"동기 모드일 때 설정한 시간만큼 Tick 진행"** — 인자는 틱 수가 아니라 **밀리초** | ● |
| `WaitForTick` | `Empty` → `Int64Value` | — | **"비동기 모드일 때 사용하는 rpc로 다음 틱이 돌아오면 리턴"** — 동기 루프에 섞지 않는다 | ○ |
| `SetSimulationMode` | `SimulationModeParam{mode}` → `Result` | `SimulationModeType` = `NORMAL=0 · SCENARIO_RUNNER=1 · DATAGEN=2` | `DATAGEN` 이 무엇을 바꾸는지 공개 문서에 설명이 없다 | ? |
| `SendMessage` | `SendMessageParam{type, message}` → `Result` | — | 임의 메시지 전송 (proto 기준) | ? |

### 보충 ⑦ Resim — 기록·재생 (6개)

```
SetResimRecordMode   ResimRecordParam { status; interval; filepath }
GetResimRecordStatus Empty → ResimRecordStatusParam { status }
ResimReplayInit      ResimReplayInitParam { weather_list[]; time_list[]; scenario_file_path;
                                            resim_file_Path; save_sensor_file_path }
ResimReplayStart     Empty → Result
GetResimReplayStatus Empty → ResimReplayStatusParam { frame_number; replay_status }
AddResimReplayRange  ResimReplayRangeParam { start; end }

ResimRecordStatusType  INIT=0 · START=1 · STOP=2
ResimReplayStatusType  INIT=0 · RUN=1 · DONE=2 · ERROR=3
```

**`ResimReplayInit` 이 `weather_list[]` 와 `time_list[]` 를 배열로 받고, `save_sensor_file_path` 로 센서 데이터를 저장한다.** 한 번 기록한 주행을 여러 날씨·시간대로 재생하며 센서 데이터를 뽑는 구조로 읽힌다. `AddResimReplayRange` 로 구간을 지정한다.

같은 이상주행 궤적을 맑음·비·야간으로 복제하는 데이터 증강 경로가 될 수 있다. 공식 문서에 설명이 없어 **미검토**로 둔다.

---

## 3. Sensor (9개)

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `AddSensor` | `AddSensorParam` → `Result` | `vehicle_id` · `sensor_type` · `transform` | 센서 부착. **3필드뿐이라 해상도·FOV·토픽을 줄 수 없다** | ○ |
| `RemoveSensor` | `SensorInfo` → `Result` | `vehicle_info` · `sensor_id` · `sensor_type` | 센서 제거 | ○ |
| `SetSensorSetting` | `SensorSetting{sensor_info, gt_sensor}` → `Result` | — | **현재 GT 센서만 지원** | ◐ |
| `GetSensorData` | `SensorInfo` → `SensorData{sensor_info, ground_truth}` | — | **현재 GT 센서만 지원.** 카메라·라이다 원본은 안 나온다 | ◐ |
| `SaveSensorData` | `SensorDataSaveConfig` → `Result` | `is_custom_file_name` · `custom_file_name` · `file_dir` | **"모든 센서의 데이터를 동기화하여 저장"** | ● Phase 2 |
| `LoadSensorFile` | `StringValue` → `Result` | — | 센서 설정 `.json` 로드. **센서 구성의 유일한 실용 경로** | ● |
| `GetSensorInfos` | `ObjectInfo` → `SensorInfos` | — | 부착된 센서 목록 | ◐ |
| `SetSensorCaptureMode` | `SensorCaptureModeParam{sensor_id, is_sensor_capture_mode_on}` → `Result` | — | 센서 캡처 모드 (proto 기준) | ? |
| `GetSensorCaptureMode` | `ObjectIdentifier` → `Result` | — | 위 조회 | ? |

`SensorType` = `CAMERA=1 · LIDAR3D=2 · LIDAR2D=3 · GPS=4 · IMU=5 · RADAR=6 · ULTRASONIC=7 · GROUNDTRUTH=8`

센서 해상도·FOV·ROS 토픽·Bridge IP 는 gRPC 로 못 준다. GUI 의 Sensor Edit Mode 에서 `.json` 으로 저장한 뒤 `LoadSensorFile` 로 로드한다. Multi-Ego 에서 센서는 Ego_0(순찰차)에만 붙는다.

---

## 4. Environment (9개)

| RPC | 요청 → 응답 | 값 | 우리 |
|---|---|---|:---:|
| `GetWeather` / `SetWeather` | `Weather{type, instantly}` | `SUNNY=0 · CLOUDY=1 · FOGGY=2 · STORM=3 · RAINY=4 · SNOWY=5` | ● |
| `GetTime` / `SetTime` | `SimulationTime{hour, data_only, instantly}` | 0~23시 | ● |
| `GetSeason` / `SetSeason` | `Season{type}` | `WINTER=0 · SPRING=1 · SUMMER=2 · FALL=3` | ◐ |
| `GetRoadFriction` / `SetRoadFriction` | `FloatValue{value}` | 노면 마찰. 범위 미문서화 | ● |
| `SetVisibility` | `EnvVisibility{type, is_visible}` | `EnvVisibilityType` 은 `PUDDLE=0` **하나뿐** — 물웅덩이 토글 | ◐ |

**시정(가시거리) 전용 RPC 는 없다.** `FOGGY` 로 대체한다. 환경 값은 설정 후 `Get*` 으로 되읽어 run 메타에 기록한다 — 지시가 씹혔을 때 메타데이터가 거짓말하지 않게.

---

## 5. Scenario (5개)

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `LoadMoraiScenario` | `StringValue` → `Result` | 파일명 | 시나리오 로드. 배경 NPC·보행자 일괄 배치. 경로 기준은 `GetDataPath` 하위 | ● |
| `CreateVehicleSpawnPoint` | `CreateVehicleSpawnPointParam` → `Result` | `spawn_point_info` · `config` | NPC 스폰 포인트 생성 | ● |
| `CreatePedestrianSpawnPoint` | `CreatePedestrianSpawnPointParam` → `Result` | `spawn_point_info` · `config` | 보행자 스폰 포인트 | ◐ |
| `EnableSpawnPoint` | `EnableSpawnPointParam{object_info, is_active}` → `Result` | — | 배경 교통 on/off | ● |
| `CreateFrictionControlArea` | `CreateFrictionControlAreaParam` → `Result` | `transform` · `object_name` · `vertical_radius` · `horizontal_radius` · `height` · `multiplier` | 구역 저마찰 | ◐ |

`VelocityType` = `LINKVELOCITY=1 · CUSTOMVELOCITY=2` · `DrivingParamType` = `CONSTANT=1 · VARIABLE=2` · `SpawnPointType` = `VEHICLE=1 · PEDESTRIAN=2` · `LatBiasMode` = `FIX=1 · RANDOM_GAUSSIAN=2`

스폰 포인트 config 의 `RANDOM` / `VARIABLE` 파라미터는 난수원이다. 재현성이 필요한 run 에서는 쓰지 않고 `LoadMoraiScenario` 의 고정 파일로 배치한다.

---

## 6. Infrastructure (5개)

| RPC | 요청 → 응답 | 필드 | 설명 | 우리 |
|---|---|---|---|:---:|
| `GetTrafficLightInfo` | `GetTrafficLightInfoParam{type, value}` → `TrafficLightInfo{id, color}` | `GetTrafficLightInfoType` = `BY_LINK_ID=1 · BY_TL_ID=2` | 신호 상태 조회 | ● |
| `SetTrafficLightState` | `TrafficLightStateParam{info, is_impulse, set_sibling}` → `Result` | — | 신호 강제 지정. `set_sibling` 은 연동 신호등 동시 적용. **관리 페이지의 신호 제어가 쓴다**(S15P21A205-226) — 지정이 유지되는지는 미검증이라 읽은 색이 다르면 1 Hz 로 다시 건다 | ● |
| `GetIntersectionTLInfo` | `ObjectIdentifier` → `IntersectionState{traffic_lights[], phase}` | — | 교차로 전체 신호 상태. `morai_io_node` 의 신호 조회와 관리 페이지가 쓴다 — K-City 7곳 한 바퀴 11~20 ms | ● |
| `SetIntersectionPhase` | `IntersectionPhase{id, phase}` → `Result` | — | 교차로 현시 지정 | ◐ |
| `SetIntersectionSchedule` | `IntersectionSchedule{id, vehicle[], yellow[], pedestrian[]}` → `Result` | — | 교차로 신호 주기 전체 지정 | ◐ |

`TrafficLightColor` 는 비트 조합이다 — `R=1 · Y=4 · SG=16 · LG=32 · RG=64 · UTG=128 · ULG=256 · URG=512 · LLG=1024 · LRG=2048`, 조합값 `R_WITH_Y=5 · Y_WITH_G=20 · Y_WITH_GLEFT=36 · G_WITH_GLEFT=48 · R_WITH_GLEFT=33` 등.

신호 제어는 "정당한 급제동"(적색 신호에 따른 감속) 대조군을 재현 가능하게 만드는 수단이다. 배경 NPC 의 난수적 신호 대기에 의존하지 않는다.

**색 표기는 요청과 응답이 다르다.** 요청의 enum 에는 숫자를 그대로 넣을 수 있고(이름에 없는 조합도 실린다), 응답은 `TL_COLOR_G_WITH_GLEFT` 처럼 **이름**으로 온다. 읽는 쪽은이름을 비트로 되번역해야 한다 (`eagleeye_scenario/sim/world.tl_bits`). `TL_COLOR_UNDEFINED(-1)` · `TL_COLOR_NOT_DETECTED(-2)` 는 색이 아니라 "모른다" 는 답이다.

---

## 7. Map (3개)

| RPC | 요청 → 응답 | 설명 | 우리 |
|---|---|---|:---:|
| `GetMGeo` | `StringValue` → `MGeoData{objects[{filename, compressed_data}]}` | 정밀지도 취득. 차선 중심선·링크. **세션당 1회 캐시**. `compressed_data` 가 `bytes` 가 아니라 `string` 이라 인코딩 확인이 필요하다 | ● |
| `GetNeighborLink` | `GetNeighborLinkParam{type, target_link_id}` → `StringList` | 인접 링크 조회. `NeighborLinkType` = `LEFT=1 · RIGHT=2 · FROM=3 · TO=4`. 차선변경 가능 판정 | ● |
| `GetVehiclesOnLink` | `LinkInfo{id, waypoint_idx}` → `ObjectInfos` | 링크 위 차량 목록. **`ObjectInfo` 만 반환하므로 위치·속도가 없다** | ◐ 간극 확인용 |

---

## 8. Simulator (7개)

| RPC | 요청 → 응답 | 설명 | 우리 |
|---|---|---|:---:|
| `GetSimulatorVersion` | `Empty` → `StringValue` | 버전 문자열. 접속 확인의 첫 호출 | ● |
| `GetTimestamp` | `Empty` → `Int64Value` | 시뮬 시각 | ● |
| `GetAvailableMaps` | `Empty` → `StringList` | 맵 문자열 목록 | ● |
| `GetAvailableObject` | `CategoryObstacles{vehicle, pedestrian, obstacle, spawn_point, map_object}` → `AvailableObject{ego_vehicle[], surround_vehicle[], pedestrian[], obstacle[], spawn_point[], map_object[]}` | **`model_name` 목록.** 스폰 전에 확인 | ● |
| `GetDataPath` | `Empty` → `StringValue` | 시나리오·센서 파일의 기준 경로 | ● |
| `SetRenderingMode` | `RenderingMode{enable, size}` → `Result` | 렌더링 on/off·크기. 끄면 배치 처리량이 오를 가능성 | ◐ |
| `CheckLatency` | `Empty` → `Empty` | 왕복 지연 측정 | ◐ |

---

## 9. Util (1개)

| RPC | 요청 → 응답 | 설명 | 우리 |
|---|---|---|:---:|
| `RayCast` | `RaycastParam{source, target, max_dist}` → `FloatValue` | 두 점 사이 레이캐스트. **거리 하나만 반환하고 히트 객체를 모른다** | ◐ 가림 판정 |

---

## 10. 정리

| 서비스 | 개수 | ● | ◐ | ○ | ? |
|---|---:|---:|---:|---:|---:|
| Actor | 38 | 14 | 11 | 10 | 3 |
| Simulation | 16 | 6 | 2 | 1 | 7 |
| Sensor | 9 | 2 | 3 | 2 | 2 |
| Environment | 9 | 6 | 3 | 0 | 0 |
| Simulator | 7 | 5 | 2 | 0 | 0 |
| Scenario | 5 | 3 | 2 | 0 | 0 |
| Infrastructure | 5 | 1 | 4 | 0 | 0 |
| Map | 3 | 2 | 1 | 0 | 0 |
| Util | 1 | 0 | 1 | 0 | 0 |
| **합계** | **93** | **39** | **29** | **13** | **12** |

미검토 12개는 Resim 6개, `SetSimulationMode`, `SendMessage`, 센서 캡처 모드 2개, `ControlObstacle` 등이다.

## 출처

- [MORAI grpc-docs](https://morai-autonomous.github.io/grpc-docs/) — `master` 브랜치. RPC·필드 설명의 공식 출처
- [MORAI-DriveExample_GRPC](https://github.com/MORAI-Autonomous/MORAI-DriveExample_GRPC) — `.proto` 복원 원천 (24.R1)
- 로컬 `.proto` 전수 — `grpc/proto/morai/`
