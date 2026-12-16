> EagleEye 시스템 명세서 v0.7 · [문서 인덱스](README.md)
>
> **동결 대상** — 1주차 금요일 확정. 이후 변경은 버전 태그(`v1.1`) + 양 팀 합의 필요.
>
> **v0.7 변경(동결 전)** — ① MORAI 인터페이스 토픽·필드명을 ROS 2 기준으로 정정, ② UDP `TrajectoryTrackingCmd` 정의 추가(2-1), ③ `control`이 `/ctrl_cmd`를 직접 발행하던 것을 `/control/cmd` → `morai_io` 경유로 변경. **아직 실측 검증 전이므로 `[확인]` 항목은 1주 화요일 계측 후 확정한다.**

### 3.4 토픽 인터페이스 정의서 (ICD)

#### (1) MORAI → 차량 SW

토픽명은 **ROS 2 기준**이다(§2.4). `[확인]`은 1주 화요일 실측으로 확정한다.

| 토픽 | 타입 | 주기 | 경로 | 소비 노드 |
|---|---|---|---|---|
| `/image_jpeg/compressed` `[확인]` | `sensor_msgs/CompressedImage` | 15 Hz | PC-A → **PC-C 직결** | perception |
| LiDAR 포인트클라우드 `[확인]` | `sensor_msgs/PointCloud2` | 10 Hz | PC-A → **PC-C 직결** | perception |
| `/imu` `[확인]` | `sensor_msgs/Imu` | 50 Hz | PC-A → PC-B · PC-C | perception, control |
| `/gps` `[확인]` | `morai_msgs/GPSMessage` | 10 Hz | PC-A → `morai_io` | perception, comm |
| `/ego_vehicle_status` `[확인]` ×2 (Ego #1 순찰차 / Ego #2 이상주행 차량) | `morai_msgs/EgoVehicleStatus` | 50 Hz | PC-A → `morai_io` | 전 노드 · `gt_adapter` |
| `/radar` `[확인]` | `[확인]` | 20 Hz | PC-A → `morai_io` | perception |
| `/object_status` `[확인]` | `morai_msgs/ObjectStatusList` | 20 Hz | PC-A → `morai_io` | **평가 전용** (§3.6 주의) |

> **v0.6까지 이 표에 있던 `/Ego_topic` · `/Object_topic` · `/ctrl_cmd`는 ROS 1 토픽명이다.** ROS 2 확정(§2.4)과 불일치하므로 정정했다. ROS 2에서는 필드명도 `longlCmdType` → `longl_cmd_type`, `speed` → `velocity`로 다르다. Multi-Ego에서 토픽이 Ego별 인덱스 접미사로 분리되는지는 게이트 **G-B**에서 확인한다.
>
> 표준 타입(`sensor_msgs`) 센서는 PC-C가 `morai_io`를 거치지 않고 직접 구독한다(§2.2.1-(b)). 이는 "상위 노드는 `morai_msgs`를 직접 import하지 않는다"는 제약을 깨지 않는다.

#### (2) 차량 SW → MORAI (ROS 2)

| 토픽 | 타입 | 주기 | 발행 노드 | 대상 |
|---|---|---|---|---|
| `/ctrl_cmd_0` `[확인]` | `morai_msgs/CtrlCmd` | 30 Hz | **morai_io** | Ego #1 순찰차 |
| `/lamps` `[확인]` | `morai_msgs/Lamps` | 이벤트성 | morai_io | Ego #1 순찰차 |

`CtrlCmd` 주요 필드 (공식 문서 확인): `longl_cmd_type`(1=Throttle control, 2=Velocity control, 3=Acceleration control), `accel`(0~1), `brake`(0~1), `steering`(rad, 앞바퀴 각도), `velocity`(km/h, Type 2에서만 유효), `acceleration`(m/s², Type 3에서만 유효).
→ **1~2주차는 `longl_cmd_type=2`(속도 지령)로 시작**하고, 3주차 이후 필요 시 1로 전환한다. 처음부터 스로틀/브레이크 튜닝에 시간을 쓰면 일정이 무너진다.

> **제어 노드는 `CtrlCmd`를 직접 발행하지 않는다.** `control`은 내부 타입으로 `/control/cmd`를 발행하고, `morai_io`가 이를 `CtrlCmd`로 변환해 `/ctrl_cmd_0`으로 내보낸다(§2.4-(7)). v0.6의 "control이 `/ctrl_cmd`를 직접 발행" 서술은 `morai_msgs` 직접 import 금지 규칙과 충돌하므로 정정했다.

> **주의 — 단위 불일치.** `EgoVehicleStatus.velocity`는 **m/s**, `ObjectStatus.velocity`는 **km/h**다. 조향각은 `CtrlCmd`에서 rad, `EgoVehicleStatus.wheel_angle`은 deg다. 흐름 속도 비교(`FLOW_DEV`)와 조향 제어에서 단위를 섞으면 조용히 틀린 값이 나온다. **`morai_io` 어댑터에서 전부 SI 단위(m/s, rad)로 정규화한 뒤 상위로 올린다.**

#### (2-1) 차량 SW → MORAI (UDP) — 이상주행 차량 제어

이상주행 차량(Ego #2)은 **UDP `TrajectoryTrackingCmd`로만** 제어한다. 26.R1.0에서 UDP에만 추가된 인터페이스이며 ROS·ROS 2 메시지 목록에는 없다(§3.10-(1)). **UDP 링크는 이 하나로 제한한다. 두 번째 UDP 메시지를 추가하지 않는다.**

| 항목 | 값 |
|---|---|
| 헤더 | `"TrajectoryTrackingCmd"` (21 Byte) |
| 전체 패킷 | 최대 **531 Bytes** (Trajectory 30개 기준) / 데이터 최대 490 Bytes |
| 주요 필드 | `timestamp_sec` · `timestamp_nanosec` · `sequence`(0–255) · `trajectory_count`(0–30) · `trajectories[]` |
| Trajectory (16 B) | `point`(x, y, z — ENU 좌표계 Global Position, m) + `t`(이전 point에서 이번 point까지의 목표 도달 시간, s) |
| 최소 `t` | 0.01 s |
| 입력 한계 | 두 점 사이 delta yaw — 차량 −90 ~ 90 deg |
| 정지 구간 | point 간격이 0.1 m 이내면 해당 구간을 정지로 인식 |
| 발행 노드 | `trajectory_sender` → `morai_io` (PC-B → PC-A, L6) |

**입력 시 주의 (공식 문서)**

- 구간 간격이 차량 전장보다 짧으면 정확한 제어 추종이 불가능하다.
- 두 점 사이 delta yaw가 클수록, 간격이 클수록 **의도한 path와 실제 vehicle의 path가 달라진다.**
- 주행 중 새 Trajectory를 입력할 때 heading과 velocity를 충분히 고려해야 한다. 그렇지 않으면 경로를 지나치거나 point에 도달하지 못한다.

> **추종 오차가 존재하는 제어다.** 따라서 명령 궤적은 참값이 아니며, 정답 라벨은 Ego #2의 실측 상태에서 재계산한다(§3.10-(4)). 미세 사행이 실제로 재현되는지는 게이트 **G-E**에서 확인한다.

#### (3) 노드 간 내부 토픽

| 토픽 | 타입 | 주기 | Pub → Sub |
|---|---|---|---|
| `/perception/lane` | `eagleeye_msgs/LaneInfo` | 15 Hz | perception → decision, anomaly |
| `/perception/tracks` | `eagleeye_msgs/TrackedObjectArray` | 15 Hz | perception → anomaly, decision |
| `/perception/frame` | `sensor_msgs/CompressedImage` | 10 Hz | perception → comm (관제 스트림용) |
| `/ai/anomaly` | `eagleeye_msgs/AnomalyScore` | 5 Hz | anomaly → decision |
| `/decision/state` | `eagleeye_msgs/PatrolState` | 10 Hz | decision → control, comm |
| `/decision/target` | `eagleeye_msgs/FollowTarget` | 10 Hz | decision → control |
| `/decision/event` | `eagleeye_msgs/SuspectEvent` | 이벤트성 | decision → comm |
| `/comm/command` | `std_msgs/String` (JSON) | 이벤트성 | comm → decision (관제 응답 하향) |
| `/control/cmd` | `eagleeye_msgs/ControlCmd` `[확인]` | 30 Hz | control → morai_io (→ `/ctrl_cmd_0`) |
| `/scenario/trajectory` | `eagleeye_msgs/TrajectoryCmd` `[확인]` | 궤적 갱신 주기 | trajectory_sender → morai_io (→ UDP) |

> `/control/cmd`와 `/scenario/trajectory`는 **내부 타입으로 MORAI 지령을 표현**하기 위한 토픽이다. 커스텀 메시지 2종의 필드는 1주차에 `eagleeye_msgs` v1.0과 함께 확정한다. `/perception/*`과 `/ai/anomaly`는 PC-C에서 발행되어 머신을 건넌다(§2.2.1-(c) L3·L4).

#### (4) QoS 정책

| 대상 | Reliability | Durability | Depth |
|---|---|---|---|
| 카메라/센서 | BEST_EFFORT | VOLATILE | 1 |
| 제어 지령 | RELIABLE | VOLATILE | 1 |
| 이벤트/상태 | RELIABLE | TRANSIENT_LOCAL | 10 |

> 센서 토픽에 RELIABLE + depth 10을 쓰면 네트워크가 밀릴 때 **오래된 프레임이 쌓여 제어가 과거를 보고 판단**한다. 임베디드 면접에서 자주 물어보는 지점이기도 하니 이유를 설명할 수 있게 정리해 둘 것.

### 3.5 커스텀 메시지 정의 (초안 — 1주차 동결 대상)

```
# LaneInfo.msg
std_msgs/Header header
bool     valid
float32  lane_width            # m
float32  ego_lateral_offset    # 자차 중심 - 차로 중심, 우측 +
float32[3] left_coeff          # 차량좌표계 2차 다항식 a,b,c
float32[3] right_coeff
float32  confidence            # 0.0 ~ 1.0
```

```
# TrackedObject.msg
uint32   track_id
uint8    obj_class             # 0:car 1:truck 2:bus 3:police 9:unknown
float32  rel_x                 # 자차 기준 종방향 거리 (m)
float32  rel_y                 # 횡방향 (m, 우측 +)
float32  rel_vx                # 상대 종방향 속도 (m/s)
float32  abs_speed             # 절대 속도 (m/s)
float32  lateral_offset        # 대상 차량의 차로 중심 편차 (m)
float32  heading_rate          # rad/s
uint16[4] bbox                 # x, y, w, h (픽셀)
float32  confidence
uint32   age                   # 연속 추적 프레임 수
```

```
# TrackedObjectArray.msg
std_msgs/Header header
TrackedObject[] objects
float32  flow_speed            # 주변 교통 흐름 평균 속도 (m/s)
```

```
# AnomalyScore.msg      ← AI팀과의 계약 (4장)
std_msgs/Header header
uint32   track_id
float32  score                 # 0.0 ~ 1.0
string[] evidence_codes        # 예: ["LANE_CROSS","SWERVE","HARD_BRAKE"]
float32[] evidence_values
float32  window_sec            # 판정에 사용한 관측 구간 길이
string   model_version         # 예: "iforest_v3" / "rule_baseline_v1"
```

```
# FollowTarget.msg
std_msgs/Header header
uint8    mode                  # 0:PATROL 1:FOLLOW 2:HOLD 3:RETURN
uint32   target_id
float32  desired_gap           # m
float32  desired_speed         # m/s
```

```
# PatrolState.msg
std_msgs/Header header
uint8    state                 # §3.7 상태 코드
uint32   target_id
float32  risk_score            # 0 ~ 100
float32  observe_elapsed       # s
string   abort_reason          # ABORT 시에만
```

```
# SuspectEvent.msg
std_msgs/Header header
string   event_id              # UUID
uint8    event_type            # 0:REGISTER 1:REPORT 2:UPDATE 3:HANDOVER 4:ABORT
uint32   track_id
string   plate_no              # §10-5 참고 (미확보 시 빈 문자열)
string   vehicle_desc          # "빨간색 세단"
float32  risk_score
float64  suspect_lat
float64  suspect_lon
float32  suspect_heading
float32  suspect_speed
float64  patrol_lat
float64  patrol_lon
string[] evidence_codes
float32[] evidence_values
```

---

**관련 문서** — [3.3 ROS 패키지 구조](05-ROS패키지구조.md) · [4. AI 계약](12-AI계약.md) · [5.4 REST/WS 계약](14-API계약.md)
