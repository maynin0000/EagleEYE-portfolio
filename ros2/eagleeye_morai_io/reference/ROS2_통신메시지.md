# MORAI SIM: Drive — ROS2 통신 메시지 정리

출처: `ROS.pdf` (파일명은 `ROS.pdf` 지만 내용은 **ROS2 통신 메시지** 문서다. MORAI SIM: Drive / 주요 기능 / 네트워크 / 통신 메시지 프로토콜, 26.R1 기준)

Network Settings 에서 제공하는 **Ego Network** 및 **Simulator Network** 에서 ROS2 통신 방식에 따라 주고받는 메시지 타입, 메시지 토픽, 메시지 구조를 정리한다.

---

## 0. 사전 준비

- **ROS2 메세지 파일 다운로드 링크** `26.R1.0 UPDATE`
  - 개발용 Linux 환경에 직접 다운로드 가능하도록 GitHub 링크를 제공한다. (문서 내 "ROS2 메세지 파일 다운로드 Github 링크")
- ⚠️ ROS2 를 사용하기 위해서는 ROS 환경이 설정되어 있어야 하며, 아래 명령어를 통해 **반드시 cyclone 설치가 필요** 하다.

```bash
sudo apt install ros-$ROS_DISTRO-rmw-cyclonedds-cpp
```

- 모든 메시지의 QOS Profile 은 **Default** 이다.
- 메시지 패키지는 `morai_ros2_msgs` 를 사용한다.

---

## 메시지 요약표

### Ego Network

| 방향 | 메시지 | Node/Handler | Message Type | Default Topic |
|---|---|---|---|---|
| Publisher (SIM → User) | Ego Vehicle Status | MoraiInfoPublisher | `morai_ros2_msgs/msg/EgoVehicleStatus` | `/ego_vehicle_status` |
| Publisher (SIM → User) | Object Info | MoraiObjectInfoPublisher | `morai_ros2_msgs/msg/ObjectStatusList` | `/object_status` |
| (하위 타입) | Object Status | — (Topic 없음) | `morai_ros2_msgs/msg/ObjectStatus` | — |
| Publisher (SIM → User) | Collision Data | CollisionData | `morai_ros2_msgs/msg/CollisionData` | `/collision_data` |
| Publisher (SIM → User) | Get TrafficLight Status | TLStatusPublisher | `morai_ros2_msgs/msg/GetTrafficLightStatus` | `/traffic_light_status` |
| Publisher (SIM → User) | Get Intersection Status | IntersectionStatusPublisher | `morai_ros2_msgs/msg/IntersectionStatus` | `/intersection_status` |
| Subscriber (User → SIM) | Ego Ctrl Cmd | MoraiCmdController | `morai_ros2_msgs/msg/CtrlCmd` | `/ctrl_cmd_0` |
| Subscriber (User → SIM) | Ghost Ctrl Cmd | Ghost Mode Ego | `morai_ros2_msgs/msg/GhostCmd` | `/ghost_ctrl_cmd` |
| Subscriber (User → SIM) | Set Traffic Light Control | TLCtrlSubscriber | `morai_ros2_msgs/msg/SetTrafficLight` | `/traffic_light_control` |
| Subscriber (User → SIM) | Set Intersection Control | IntersectionControlSubscriber | `morai_ros2_msgs/msg/IntersectionControl` | `/intersection_control` |
| Subscriber (User → SIM) | Save Sensor Data | SensorSyncDataSubscriber | `morai_ros2_msgs/msg/SaveSensorData` | `/save_sensor_data` |
| Subscriber (User → SIM) | Turn Signal Lamp Control | Lamps | `morai_ros2_msgs/msg/Lamps` | `/lamps` |
| Subscriber (User → SIM) | Sensor Pose Subscriber | — | `morai_ros2_msgs/msg/SensorPosControl` | `/sensor_pos_control` |

### Simulator Network

| 방향 | 메시지 | Node/Handler | Message Type | Default Topic |
|---|---|---|---|---|
| Publisher (SIM → User) | NPC Vehicle Collision Data | VehicleCollisionInfoPublisher | `morai_ros2_msgs/msg/VehicleCollisionData` | `/vehicle_collision_data` |
| (하위 타입) | Vehicle Collision | — (Topic 없음) | `morai_ros2_msgs/msg/VehicleCollision` | — |
| Subscriber (User → SIM) | Multi Ego Setting | MultiEgoTransformHandler | `morai_ros2_msgs/msg/MultiEgosetting` | `/multi_ego_setting` |
| Service (Sim ←→ User) | Scenario Load | MoraiSLServiceProvider | Srv: `morai_ros2_msgs/srv/ScenarioLoad`<br>Req: `morai_ros2_msgs/msg/ScenarioLoad`<br>Res: `morai_ros2_msgs/msg/MoraiSrvResponse` | `/scenario_load` |
| Publisher (SIM → User) | Sim Proc Status | MoraiSimProcStatusPublisher | `morai_msgs/MoraiSimProcStatus` | — |

> Simulator Network 에는 **Frame Rate Setting**(Target Frame(hz), 기본 50) 항목도 함께 제공된다.

---

# Ego Network — 통신 방식: Publisher (SIM → User)

## 1. Ego Vehicle Status — 차량 상태 정보

- **MoraiInfoPublisher**
- Message Type : `morai_ros2_msgs/msg/EgoVehicleStatus`
- Default Topic : `/ego_vehicle_status`
- QOS Profile : Default
- 타입 설명 : 제어 차량의 상태 정보를 나타내는 메시지

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | Message header |
| 2 | unique_id | int32 | - | 오브젝트의 unique id 값 |
| 3 | acceleration | Vector3 | m/s² | ego 차량의 현재 가속도 벡터 값 |
| 4 | position | Vector3 | m | ego 차량의 현재 위치 |
| 5 | velocity | Vector3 | m/s | ego 차량의 현재 속도 벡터 값 |
| 6 | angular_velocity | Vector3 | deg/s | 차량의 중심 기준 회전 각속도 |
| 7 | heading | float64 | deg | 차량의 heading 을 나타냄 |
| 8 | accel | float32 | - | 차량의 가속 페달의 상태 값, 0~1 범위를 가진다 |
| 9 | brake | float32 | - | 차량의 브레이크 페달의 상태 값, 0~1 범위를 가진다 |
| 10 | front_steer_angle | float32 | deg | 차량의 현재 앞 바퀴 조향각 |
| 11 | rear_steer_angle | float32 | deg | 차량의 현재 뒷 바퀴 조향각 |
| 12 | tire_lateral_force_fl | float32 | N | Tire force - 앞축 왼쪽 휠 |
| 13 | tire_lateral_force_fr | float32 | N | Tire force - 앞축 오른쪽 휠 |
| 14 | tire_lateral_force_rl | float32 | N | Tire force - 뒷축 왼쪽 휠 |
| 15 | tire_lateral_force_rr | float32 | N | Tire force - 뒷축 오른쪽 휠 |
| 16 | side_slip_angle_fl | float32 | deg | 사이드 슬립 앵글 - 앞축 왼쪽 휠 |
| 17 | side_slip_angle_fr | float32 | deg | 사이드 슬립 앵글 - 앞축 오른쪽 휠 |
| 18 | side_slip_angle_rl | float32 | deg | 사이드 슬립 앵글 - 뒷축 왼쪽 휠 |
| 19 | side_slip_angle_rr | float32 | deg | 사이드 슬립 앵글 - 뒷축 오른쪽 휠 |
| 20 | tire_cornering_stiffness_fl | float32 | N/deg | Cornering Stiffness - 앞축 왼쪽 휠 |
| 21 | tire_cornering_stiffness_fr | float32 | N/deg | Cornering Stiffness - 앞축 오른쪽 휠 |
| 22 | tire_cornering_stiffness_rl | float32 | N/deg | Cornering Stiffness - 뒷축 왼쪽 휠 |
| 23 | tire_cornering_stiffness_rr | float32 | N/deg | Cornering Stiffness - 뒷축 오른쪽 휠 |
| 24 | distance_left_lane_boundary | float32 | m | 가장 가까운 Link 의 좌측 차선 경계선까지의 거리 (원본 데이터에 차선 경계 정보가 없으면 미출력) |
| 25 | distance_right_lane_boundary | float32 | m | 가장 가까운 Link 의 우측 차선 경계선까지의 거리 (원본 데이터에 차선 경계 정보가 없으면 미출력) |
| 26 | cross_track_error | float32 | m | 좌측 차선 거리 − 우측 차선 거리 (원본 데이터에 차선 경계 정보가 없으면 미출력) |

## 2. Object Info — 주변 물체 정보

- **MoraiObjectInfoPublisher**
- Message Type : `morai_ros2_msgs/msg/ObjectStatusList`
- Default Topic : `/object_status`
- QOS Profile : Default
- 타입 설명 : 사용자가 배치한 주변 물체들에 대한 정보를 나타내는 메시지

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | num_of_npcs | int32 | - | 사용자가 배치한 npc 차량의 개수 |
| 3 | num_of_pedestrian | int32 | - | 사용자가 배치한 pedestrian 의 개수 |
| 4 | num_of_obstacle | int32 | - | 사용자가 배치한 obstacle(static objects)의 개수 |
| 5 | npc_list | ObjectStatus | - | npc 차량 정보 (아래 ObjectStatus 타입 참고) |
| 6 | pedestrian_list | ObjectStatus | - | pedestrian 정보 (아래 ObjectStatus 타입 참고) |
| 7 | obstacle_list | ObjectStatus | - | obstacle 정보 (아래 ObjectStatus 타입 참고) |

## 3. Object Status

`ObjectStatus` 는 **MoraiObjectInfoPublisher** 에서 사용하는 목록으로 Topic 이 없음

- Message Type : `morai_ros2_msgs/msg/ObjectStatus`
- **NOTE** 차량의 위치 값은 **ENU 좌표계** 로 표시됨 (x: east, y: north, z: up)

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | unique_id | int32 | - | 물체의 unique id 값 |
| 2 | type | int32 | - | 0: Pedestrian, 1: NPC vehicle, 2: Static object (obstacle), -1: Ego-vehicle |
| 3 | name | string | - | 물체의 이름 |
| 4 | heading | float64 | - | 물체의 heading 을 나타냄 |
| 5 | velocity | Vector3 | km/h | 물체의 현재 속도 벡터 값 |
| 6 | acceleration | Vector3 | m/s² | 물체의 현재 가속도 벡터 값 |
| 7 | size | Vector3 | m | 물체의 크기 (width, length, height) |
| 8 | position | Vector3 | m | 물체의 현재 위치 |

## 4. Collision Data — 충돌 정보

- **CollisionData**
- Message Type : `morai_ros2_msgs/msg/CollisionData`
- Default Topic : `/collision_data`
- QOS Profile : Default
- 타입 설명 : Ego 차량과의 충돌 데이터를 나타내는 메시지

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | global_offset_x | float32 | | The x-axis position of the collided object w.r.t the map coordinate system |
| 3 | global_offset_y | float32 | | The y-axis position of the collided object w.r.t the map coordinate system |
| 4 | global_offset_z | float32 | | The z-axis position of the collided object w.r.t the map coordinate system |
| 5 | collision_object | ObjectStatus[] | - | Ego 와 충돌한 Object 정보 |

## 5. Get TrafficLight Status — 신호등 상태 정보

- **TLStatusPublisher**
- Message Type : `morai_ros2_msgs/msg/GetTrafficLightStatus`
- Default Topic : `/traffic_light_status`
- QOS Profile : Default
- 타입 설명 : TrafficLight 에 대한 정보를 나타내는 메시지

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | traffic_light_index | string | - | TrafficLight 의 unique index 값 |
| 3 | traffic_light_type | int16 | - | TrafficeLight 의 LightType 값 (아래 참조) |
| 4 | traffic_light_status | int16 | - | Traffic Light 의 상태 정보 (아래 참조) |

**traffic_light_type**

| 값 | 구성 |
|---|---|
| 0 | Red / Yellow / Green |
| 1 | Red / Yellow / Green_with_left_arrow |
| 2 | Red / Yellow / Green_with_left_arrow / Green |
| 100 | Yellow / Yellow / Yellow |

**traffic_light_status**

| 값 | 상태 |
|---|---|
| 1 | RED |
| 4 | Yellow |
| 5 | Red with Yellow |
| 16 | Green |
| 20 | Green with Yellow |
| 32 | Left Arrow |
| 33 | Left Arrow with Red |
| 36 | Left Arrow with Yellow |
| 48 | Left Arrow with Green |

## 6. Get Intersection Status — 교차로 정보

- **IntersectionStatusPublisher**
- Message Type : `morai_ros2_msgs/msg/IntersectionStatus`
- Default Topic : `/intersection_status`
- QOS Profile : Default
- 타입 설명 : 교차로 신호등 정보

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | intersection_index | int32 | - | 교차로 index |
| 3 | intersection_status | int16 | - | 교차로 상태 |
| 4 | intersection_status_time | float32 | - | 현재 교차로 상태로 지난 시간 (s) |

---

# Ego Network — 통신 방식: Subscriber (User → SIM)

## 7. Ego Ctrl Cmd — 차량 제어 명령

- **MoraiCmdController**
- Message Type : `morai_ros2_msgs/msg/CtrlCmd`
- Default Topic : `/ctrl_cmd_0`
- QOS Profile : Default
- 타입 설명 : Ego 차량을 제어하기 위한 메시지

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | longl_cmd_type | int32 | - | 제어 방식을 결정하는 인덱스<br>1: Throttle control, 2: Velocity control, 3: Acceleration control |
| 3 | accel | float64 | - | 차량의 가속 페달 값을 의미하며 0~1 범위를 가진다 |
| 4 | brake | float64 | - | 차량의 브레이크 페달 값을 의미하며 0~1 범위를 가진다 |
| 5 | front_steer | float64 | - | 전륜 조향 제어 명령<br>• 횡방향 제어 입력값 (-1 ~ 1)<br>• 실제 제어 값 = 원하는 조향각 / 최대 조향각<br>  ex) 최대 조향각 : Niro = 36.25, ioniq = 36.25 |
| 6 | rear_steer | float64 | - | 후륜 조향 제어 명령<br>• 횡방향 제어 입력값 (-1 ~ 1)<br>• 실제 제어 값 = 원하는 조향각 / 최대 조향각<br>  ex) 최대 조향각 : Niro = 36.25, ioniq = 36.25<br>• 해당 기능이 지원되는 차량만 사용 가능 |
| 7 | velocity | float64 | km/h | ( Only active if CmdType == 2 ) |
| 8 | acceleration | float64 | m/s² | ( Only active if CmdType == 3 ) |

## 8. Ghost Ctrl Cmd — 차량 제어 명령

- **Ghost Mode Ego**
- Message Type : `morai_ros2_msgs/msg/GhostCmd`
- Default Topic : `/ghost_ctrl_cmd`
- QOS Profile : Default
- 타입 설명 : Ghost Mode 이용 Ego 차량을 제어하기 위한 메세지
  - Ghost Mode : 차량을 원하는 위치에 생성 할 수 있는 모드이다.

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | position | Vector3 | m | ego 차량의 위치 지정 (X, Y, Z) |
| 3 | rotation | Vector3 | deg | ego 차량의 회전 지정 (roll, pitch, yaw) |
| 4 | velocity | float64 | km/h | ego 차량의 속도 |
| 5 | steer_angle | float64 | deg | ego 차량 앞바퀴 조향 각도 |

## 9. Set Traffic Light Control — 신호등 상태 제어

- **TLCtrlSubscriber**
- Message Type : `morai_ros2_msgs/msg/SetTrafficLight`
- Default Topic : `/traffic_light_control`
- QOS Profile : Default
- 타입 설명 : TrafficLight 의 상태를 제어하기 위한 메시지

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | traffic_light_index | string | - | TrafficLight 의 unique index 값 |
| 3 | traffic_light_status | int16 | - | Traffic Light 의 상태 정보<br>1: RED, 4: Yellow, 5: Red with Yellow, 16: Green, 20: Green with Yellow,<br>32: Left Arrow, 33: Left Arrow with Red, 36: Left Arrow with Yellow, 48: Left Arrow with Green |

## 10. Set Intersection Control — 교차로 제어

- **IntersectionControlSubscriber**
- Message Type : `morai_ros2_msgs/msg/IntersectionControl`
- Default Topic : `/intersection_control`
- QOS Profile : Default
- 타입 설명 : 교차로 신호등 제어 정보

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | intersection_index | int32 | - | 교차로 index |
| 3 | intersection_status | int16 | - | 교차로 상태 |
| 4 | intersection_status_time | float32 | s | 현재 교차로 상태로 지난 시간 |

## 11. Save Sensor Data — 센서 Data 저장

- **SensorSyncDataSubscriber**
- Message Type : `morai_ros2_msgs/msg/SaveSensorData`
- Default Topic : `/save_sensor_data`
- QOS Profile : Default

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | is_custom_file_name | bool | - | Determines if the save file name is custom input by the user |
| 3 | custom_file_name | string | - | The custom save file name input by the user |
| 4 | file_dir | string | - | The full path string of the save file |

## 12. Turn Signal Lamp Control

- **Lamps**
- Message Type : `morai_ros2_msgs/msg/Lamps`
- Default Topic : `/lamps`
- QOS Profile : Default

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | turn_signal | int8 | - | 0: No signal, 1: Left turn signal, 2: Right turn signal |
| 3 | emergency_signal | int8 | - | 0: No signal, 1: Emergency lamps on |

## 13. Sensor Pose Subscriber

- Message Type : `morai_ros2_msgs/msg/SensorPosControl`
- Default Topic : `/sensor_pos_control`
- QOS Profile : Default

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | sensor_index | int16[] | - | 위치를 제어할 센서 인덱스 번호 이름. Index 는 센서 옆 번호로 한다 (`Camera-1`, `Lidar3D-2`, `Lidar2D-3`, `GPS-4`, `IMU-5`). |
| 3 | pose_x | float32[] | m | |
| 4 | pose_y | float32[] | m | |
| 5 | pose_z | float32[] | m | |
| 6 | roll | float32[] | rad | Sensor roll angle |
| 7 | pitch | float32[] | rad | Sensor pitch angle |
| 8 | yaw | float32[] | rad | Sensor yaw angle |

> UDP 의 Sensor Control 은 회전 단위가 **deg** 인 반면, ROS2 의 Sensor Pose 는 **rad** 를 사용한다.

---

# Simulator Network — 통신 방식: Publisher (SIM → User)

## 14. NPC Vehicle Collision Data — NPC 차량 충돌 정보

- **VehicleCollisionInfoPublisher**
- Message Type : `morai_ros2_msgs/msg/VehicleCollisionData`
- Default Topic : `/vehicle_collision_data`
- QOS Profile : Default

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | collisions | VehicleCollision[] | - | 충돌한 NPC 차량의 목록 |

## 15. Vehicle Collision

`Vehicle Collision` 은 **VehicleCollisionInfoPublisher** 에서 사용하는 목록으로 Topic 이 없음

- Message Type : `morai_ros2_msgs/msg/VehicleCollision`

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | crashed_vehicles | ObjectStatus[] | - | 충돌한 NPC 차량의 정보 |

---

# Simulator Network — 통신 방식: Subscriber (User → SIM)

## 16. Multi Ego Setting — Multi_Ego 제어 명령

- **MultiEgoTransformHandler**
- Message Type : `morai_ros2_msgs/msg/MultiEgosetting`
- Default Topic : `/multi_ego_setting`
- QOS Profile : Default
- 타입 설명 : MultiEgo 에 대한 정보 메세지 타입

| No | Name | Type | Unit | Remarks |
|---|---|---|---|---|
| 1 | header | Header | - | |
| 2 | number_of_ego_vehicle | int32 | - | Multi_ego vehicle 의 수 |
| 3 | camera_index | int32 | - | Multi_ego 세팅 시 바라볼 차량의 unique index |
| 4 | ego_index | int32[] | - | 제어할 Multi_ego 의 unique index |
| 5 | global_position_x | float64[] | - | Multi_ego 의 현재 X-axis 위치 |
| 6 | global_position_y | float64[] | - | Multi_ego 의 현재 Y-axis 위치 |
| 7 | global_position_z | float64[] | - | Multi_ego 의 현재 Z-axis 위치 (elevation) |
| 8 | global_roll | float32[] | - | Multi_ego 의 현재 roll 각도 |
| 9 | global_pitch | float32[] | - | Multi_ego 의 현재 pitch 각도 |
| 10 | global_yaw | float32[] | - | Multi_ego 의 현재 heading 각도 |
| 11 | velocity | float32[] | - | Multi_ego 의 velocity |
| 12 | gear | int8[] | - | 1: Parking, 2: Reverse, 3: Neutral, 4: Drive |
| 13 | ctrl_mode | int8[] | - | 1: keyboard mode, **16: automode** |

> ROS2 판은 표 맨 앞에 `header` 필드가 있고 Topic 이 `/multi_ego_setting` 인 반면, ROS 판은 `header` 가 없고 Topic 이 `/ego_setting` 이다.

> UDP 의 Multi Ego Setting 은 ctrl_mode 가 `1: Keyboard / 2: Automode` 인 반면, ROS2 는 `1: keyboard / 16: automode` 이다. 값이 다르므로 주의.

---

# Simulator Network — Service

> 아래 두 항목은 문서 본문에 별도 표가 없고, Simulator Network 설정 화면(Network Settings → Simulator Network → ROS2)에 표시된 값이다.

## 17. Scenario Load

- **MoraiSLServiceProvider**
- Service Name : `/scenario_load`
- Srv : `morai_ros2_msgs/srv/ScenarioLoad`
- Request Message Type : `morai_ros2_msgs/msg/ScenarioLoad`
- Response Message Type : `morai_ros2_msgs/msg/MoraiSrvResponse`

## 18. Sim Proc Status

- **MoraiSimProcStatusPublisher** (Sim → User)
- Message Type : `morai_msgs/MoraiSimProcStatus`
