# eagleeye_perception — 센서 인지

센서 5종을 받아 자차 pose 와 주변 물체를 만든다. 시뮬레이터 참값(`EgoVehicleStatus` ·
`ObjectStatusList`)은 쓰지 않는다.
주행과의 접점은 `/perception/pose` · `/perception/tracks` 두 토픽뿐이다.
Story `S15P21A205-50` (Epic `S15P21A205-48`) · 실행 머신 **PC-B**

## 노드·토픽

| 노드 | 구독 | 발행 |
|---|---|---|
| `sensor_bridge` | rosbridge `:9090` (MORAI 가 클라이언트로 붙는다) | `/eagleeye/*` |
| `perception_node` | `/eagleeye/{gps,imu,lidar,radar}` | `/perception/pose` · `/perception/tracks` |
| `sensor_monitor` | rosbridge `:9090` (자체) | 없음 — 터미널 표. ROS 노드가 아닌 CLI 도구라 `sensor_bridge` 와 동시에 못 쓴다 |

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/eagleeye/{gps,radar}` | `morai_ros2_msgs/{GPSMessage,RadarDetections}` | 원본 재발행 |
| `/eagleeye/{imu,lidar,image}` | `sensor_msgs/{Imu,PointCloud2,CompressedImage}` | `image` 는 발행만 한다 — `perception_node` 가 아직 구독하지 않는다 |
| `/perception/pose` | `nav_msgs/Odometry` | `pose.pose.position`(x,y) · `pose.pose.orientation`(yaw) · `twist.twist.linear.x`(종방향 m/s). frame `map` / child `base_link` |
| `/perception/tracks` | `eagleeye_msgs/TrackedObjectArray` | 맵 좌표 물체 목록. `header.stamp` 는 발행 시각이 아니라 **센서 프레임 시각** |
| `/perception/tracks_ai` | 같음 | **AI 판별 전용 — 센서 프레임마다 한 번(약 5 Hz).** 내용은 위와 같고 시각만 다르다 |

### `/perception/tracks_ai` 는 왜 따로 있나

제어는 20 Hz 를 쓰지만 AI 계약(`ai/configs/pipelines/active_model.yaml`)은 5 Hz 다.
`eagleeye_ai.anomaly.streaming` 이 표본 간격을 **200 ms ± 80 ms** 로 보고 벗어나면 창을 버려서,
20 Hz(50 ms)를 그대로 물리면 **추론이 한 번도 안 돈다**(2026-09-24 실측 — 차량 관측 308건 · 추론 0).

| 맞춘 것 | 왜 |
|---|---|
| **LiDAR 프레임마다 한 번** 발행 | LiDAR 는 실제로 5 Hz(`sensorPeriod 0.2`)이고 20 Hz 발행은 마지막 측정을 다시 내는 것이라 정보 손실이 없다 |
| 시각을 **센서 헤더 시각**으로 | 도착 시각은 rosbridge·WSL 지연이 섞여 99~351 ms 로 흔들린다. `header.stamp` 와 각 객체의 `measurement_stamp` 를 **같이** 바꿔야 한다 — 한쪽만 바꾸면 age 가 음수가 되어 통째로 버려진다 |

결과 — 유효 피처 3 → 102 · **추론 0 → 33회**. AI 노드는 `/perception/tracks` 를 코드에 박아 두었으므로
런치에서 remap 한다(`anomaly_tracks_topic` 인자로 되돌릴 수 있다).

### 상태 품질 표시 (`velocity_valid` · `heading_valid` · `tracking_status`)

AI 는 **유효하다고 표시된 트랙만** 피처로 쓴다. 우리 자료형은 "무엇을 못 봤는지 남기는" 것이라
아는 대로 채운다 — 판정은 순수 함수 [`perception/track.py`](eagleeye_perception/perception/track.py) 의 `quality_flags()` 다.

| 필드 | 규칙 |
|---|---|
| `velocity_valid` | 추적기가 이전 프레임과 짝지었을 때(`confidence ≥ 0.9`) 또는 속도가 0 이 아닐 때 |
| `heading_valid` | 위가 참이고 속도 > 0.5 m/s — `heading` 은 `atan2(vy, vx)` 라 정지하면 무의미하다 |
| `tracking_status` | 늘 `MEASURED` — 예측을 발행하지 않는다. 얼마나 지난 측정인지는 `measurement_stamp` 에 있다 |

실측 — `velocity_valid 82 %`(갓 생긴 트랙만 무효) · `MEASURED 100 %`.

- 전부 **BEST_EFFORT**(`qos_profile_sensor_data`) 로 발행한다. RELIABLE 구독자는 매칭 자체가 안 되고 증상은 "데이터 0건" 하나뿐이다.
- **pose 가 없으면 tracks 도 내지 않는다.** 센서 좌표를 맵 좌표로 바꾸려면 자차 위치·방향이 있어야 한다. 원점 기준으로 내보내면 주행 쪽에 거짓 장애물로 보인다.
- `TrackedObject` 필드 정의는 [`eagleeye_msgs`](../eagleeye_msgs/README.md).

## 실행

```bash
bash scripts/perception.sh   # 이전 인지 노드 정리 → 환경 → 브리지 → 인지 노드
bash scripts/monitor.sh      # 센서만 볼 때 (브리지와 동시 사용 불가)
# 윈도우: wsl -d Ubuntu-22.04 bash /mnt/c/.../eagleeye_perception/scripts/<...>.sh
# 손으로: ros2 run eagleeye_perception sensor_bridge  →  MORAI 센서 5개 Disconnect → Connect
#         ros2 run eagleeye_perception perception_node --ros-args -p publish.rate_hz:=20.0
```

**MORAI 에서 센서 5개를 Disconnect → Connect 하는 것은 사람이 한다.** 스크립트가 대신하지
못한다. 순서와 이유는 [센서연동-구현.md §2](센서연동-구현.md).

| 파라미터 | 기본값 | 내용 |
|---|---|---|
| `publish.rate_hz` | 20.0 | pose·tracks 발행 주기 |
| `lidar.stride` | 2 | LiDAR 점 샘플링 간격. 키우면 가벼워지는 대신 작은 물체를 놓친다 |
| `lidar.max_lag_sec` | 1.9 | 가장 최근 IMU 자세보다 이만큼 넘게 늦은 LiDAR · 레이더 프레임은 버린다. 자세 기록 창(2 s) 안이어야 그 프레임 시각의 pose 를 낼 수 있다 |
| `use_lidar` · `use_radar` | true | 한쪽만 끄고 값을 볼 때 |
| `lidar.x_min` · `lidar.x_max` | −40.0 · 60.0 | LiDAR 관심영역 뒤 · 앞 끝(m, 센서 기준). 뒤쪽은 차선 변경 전 옆 · 뒤 차로 차량을 본다 (S15P21A205-132) |
| `lidar.track_match_m` · `lidar.track_hold_sec` | 2.5 · 0.5 | LiDAR 프레임 간 추적 — 짝 거리(옆 차로 약 3.5 m 보다 짧게) · 빠진 클러스터 번호를 기억하는 시간 |
| `frame_id` · `rosbridge.port`(브리지) | `map` · 9090 | 좌표 프레임 이름 · MORAI 가 붙어 오는 포트 |

노드를 여러 개 띄우려면 프로세스마다 다른 ParticipantIndex 가 필요하다 — [`eagleeye_common/dds_env.py`](../eagleeye_common/eagleeye_common/dds_env.py)
가 기동 때 덮어쓴다(브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 · 판단 10 · MORAI 경계 12 · 측정 도구 13~14). 근거는 [센서연동-구현.md §3-2](센서연동-구현.md).

## 모듈

| 파일 | 하는 일 |
|---|---|
| `perception_node.py` | 인지 본체 — 센서 구독 → pose · tracks 발행 |
| `perception/localization.py` | GPS+IMU → 맵 좌표 pose. WGS84→UTM52, 안테나 오프셋 보정, 위치 미분 속도 · 헤더 시각의 pose(`pose_at`) |
| `perception/pose_history.py` | 헤더 시각별 GPS 위치 · IMU yaw 기록(2 s). LiDAR · 레이더 프레임을 그 프레임 시각의 pose 로 옮기는 데 쓴다 |
| `perception/lidar_cluster.py` | PointCloud2 → 관심영역(뒤 40 m ~ 앞 60 m)·지면 제거 → 격자 연결요소 클러스터링 → `Track` → 프레임 간 추적(번호 · 속도) |
| `perception/point_tracker.py` | 프레임 간 추적 — 최근접 짝짓기 · 속도 저역통과 · 속도 예측(LiDAR) · 빠진 물체 번호 기억 · 레이더와 번호 발급기 공유 (S15P21A205-132) |
| `perception/radar_tracker.py` | RadarDetections → 유효 검출 병합 → 프레임 간 속도 추정 → `Track`. `fuse()` 도 여기 |
| `perception/track.py` | 인지 결과 자료형(ROS 비의존). 못 본 값을 `source`·`confidence` 로 드러낸다 |
| `sensor_bridge_node.py` | 브리지 노드 — rosbridge JSON → ROS 2 메시지로 `/eagleeye/*` 재발행 |
| `sensor_monitor.py` | CLI 진단 도구. `perception_node` 와 같은 파싱 모듈을 호출한다 |

전송 경계 파일(`rosbridge_server` · `sensor_json` · `morai_sensors` · `morai_topics`)은 [센서연동-구현.md §5](센서연동-구현.md) 의 코드 지도에 있다. `dds_env` 는 [`eagleeye_common`](../eagleeye_common/README.md) 으로 옮겼다(S15P21A205-112).
`morai_sensors.py` 는 GPS · 레이더를 MORAI 센서 타입(`morai_ros2_msgs`) 그대로 받는다 — 브리지가 원본을 재발행하기 때문이고, 이 패키지에서 MORAI 타입을 아는 파일은 이것 하나다.
클러스터링·레이더 병합·GPS 변환의 구현 근거는 [센서연동-구현.md §4](센서연동-구현.md) 에 있다.

## 인지 실측값

문서와 다르거나 문서에 없는 것들이다. 패키지를 쪼개기 전 측정했고, 센서 경로와 파싱 모듈은 파일째 옮겨 왔다.
여기에는 수치만 둔다 — 처리 방법과 함정은 [센서연동-구현.md §4](센서연동-구현.md) 가 주인이다.

| 항목 | 문서 | **실측** |
|---|---|---|
| 센서 주기 | — | GPS 10 Hz · IMU 20 Hz · **LiDAR 4.9 Hz**(헤더 간격 0.204 s, 2026-09-13 — 09-11 모니터 실측은 10 Hz) · Radar 15 Hz · Camera 10 Hz(47~69 KB, 640×480) |
| 센서 도착 지연 (수신 − 헤더 시각) | — | 브리지 · 인지만 — GPS 0.075 · IMU 0.082 · **LiDAR 0.224 s**. 판단 · 제어 · 기록기까지 띄운 주행 — 고치기 전 브리지 CPU 113% · **LiDAR 1.99 s · 4.5 Hz**, 고친 뒤 **0.079 s · 4.8 Hz** ([센서 브리지 처리 시간](#센서-브리지-처리-시간-s15p21a205-93)). 늦게 온 프레임의 처리는 [센서 프레임 시각 정합](#센서-프레임-시각-정합-s15p21a205-92) |
| LiDAR 점 수 | — | **57,600 고정** — `width` 57600 · `point_step` 16(x · y · z · intensity float32) · 921,600 바이트, rosbridge 프레임으로 1.23 MB (2026-09-13 PointCloud2 실측). 모니터의 `14400점(1/4)` 은 1/4 로 솎은 수다. 변하는 건 관심점·클러스터다 |
| 레이더 `detections` | — | **길이 180 고정 배열**, `amplitude > 0` 인 슬롯만 유효 |
| 레이더 거리 오차 | — | 마운트 3.6 m 보정 후 참값 `rel_x` 와 중앙 오차 **−1.16 m** (선행차 뒷면을 맞히므로 음수가 정상) |
| 레이더 `rangerate` | 상대속도 | **항상 0.** 속도는 프레임 간 추적으로 추정한다 |
| GPS 안테나 오프셋 | — | **1.368 m** — 자차 heading 으로 회전해 빼야 차량 원점 |
| GPS 속도 | — | **안 준다.** 위치를 헤더 시각으로 미분한다. 수신 시각이면 10 배가 나온다(실측 2.15 → 25.98 m/s) |
| rosbridge 필드 이름 | `sec`/`nanosec` · `east_offset` | **`secs`/`nsecs` · `eastOffset`** |
| `confidence` | — | LiDAR 는 `점 수 ÷ (min_points × 4)` — 기본 `min_points=8` 이므로 32 점에서 1.0, 갓 나타난 클러스터(속도 모름)는 그 반. 레이더는 직전 프레임과 매칭되면 0.9 · 갓 나타났으면 **0.4** |
| `id` · `velocity` | — | 레이더 · LiDAR 모두 프레임 간 추적으로 번호를 물려받고 속도를 추정한다. 번호 발급기를 같이 써서 센서가 달라도 겹치지 않는다. LiDAR 는 한 프레임이 약 0.2 s 라 속도로 위치를 예측해 짝짓는다 (S15P21A205-132) |
| `classification` | — | LiDAR 는 군집 크기로 가른다(S15P21A205-162) — 수평 1.2 m 안이고 높이가 넓이보다 크면 `2 PEDESTRIAN`, 수평 1.6~7 m · 높이 0.8~2.8 m 면 `1 VEHICLE`, 아니면 `3 OBSTACLE`. 40 m 밖은 점이 성겨 가르지 않는다. 레이더 검출은 `1 VEHICLE` 이되 같은 자리 LiDAR 가 사람이면 그 값을 따른다 |
| `size` | — | 군집의 수평 긴 변 · 짧은 변 · 지면 위 높이 (m). 레이더 단독 트랙은 0(모른다) |

## 센서 프레임 시각 정합 (S15P21A205-92)

| 항목 | 내용 |
|---|---|
| 증상 | K-City (108, 1184) 교차로 우회전에서 경로 오른쪽 3.3 m 기둥이 경로 1.4 m 로 옮겨져 제어 노드 ACC 가 차를 세웠다 — 두 바퀴 연속 |
| 원인 | LiDAR 는 IMU 보다 0.14 s(부하 시 1.8 s) 늦게 도착하는데, 도착 순간의 최신 pose 로 맵에 옮겼다. 요레이트 38°/s 에서 0.14 s 는 5.3° — 20 m 앞 물체가 1.9 m 옆으로 밀린다 |
| 조치 | GPS 위치 · IMU yaw 를 헤더 시각과 함께 2 s 기록하고(`pose_history.py`), LiDAR · 레이더 프레임은 **그 프레임 헤더 시각의 pose** 로 옮긴다 |
| 시각 기준 | 전부 센서 헤더 시각(MORAI 시계). 노드 시계와 섞지 않는다 — 원점이 같다는 보장이 없고, 필요한 것은 센서끼리의 앞뒤뿐이다 |
| 같은 프레임 대조 (주행 중 61 표본) | 도착 순간 pose — 기둥 위치 오차 최대 18.0 m · 경로 1.6 m 안 7건 / 헤더 시각 pose — 최대 4.95 m(옆 기둥) · 0건 |
| 상태 줄 `지연 lidar · radar` | 프레임 헤더가 가장 최근 IMU 자세보다 몇 초 앞서는지. 음수는 그 프레임이 IMU 보다 새것 — 마지막 두 표본으로 0.2 s 까지 연장한다 |
| 버리는 프레임 | `lidar.max_lag_sec`(1.9 s) 넘게 늦으면 버린다 — 상태 줄 `lidar 버림 N`. 자세 기록 창은 이 값 + 0.5 s 로 따라간다 |
| 고친 뒤 곡선 통과 | 통로 안 객체 13건 → 0건 · ACC 0회. `lidar.max_lag_sec:=5.0` 으로 프레임을 하나도 버리지 않아도 0건 · ACC 0회 — 버림이 아니라 시각 정합이 고쳤다 |
| K-City 1바퀴 (판단 · 제어 · 기록기 함께) | ACC 걸린 제어 상태 줄 17 → 0 · (114, 1188) 곡선 참값 최저 속력 0.02 → 3.34 m/s · 첫 바퀴 587.0 → 571.1 s · 최대 횡오차 0.237 m |

## 센서 브리지 처리 시간 (S15P21A205-93)

판단 · 제어 · 기록기까지 띄운 주행에서 브리지 CPU 113% · LiDAR 4.5 Hz · 헤더보다 1.99 s 늦게 나갔다. 단계별로 잰 값(실측 크기 합성 프레임, 중앙값):

| 단계 (LiDAR 한 장 · rosbridge 프레임 1.23 MB) | 처리 시간 |
|---|---|
| WebSocket 마스크 해제 (`_unmask`) | 6.0 ms |
| UTF-8 해석 + `json.loads` | 1.3 ms |
| base64 복원 | 2.1 ms |
| `PointCloud2.data` 대입 — `bytes` (고치기 전) | **103 ms** |
| `PointCloud2.data` 대입 — `array('B')` (`sensor_json.b64_uint8`) | 0.12 ms |
| 발행 | 0.14 ms |

| 항목 | 내용 |
|---|---|
| 원인 | Humble 생성 대입자는 uint8[] 필드에 array.array 가 아닌 값이 오면 원소마다 int · 0~255 인지 파이썬 루프로 검사한다(`__debug__`). 한 장 약 113 ms 라 10 Hz(100 ms)를 못 따라가고 수신 소켓에 밀린다 |
| 조치 | base64 를 `array.array('B')` 로 풀어 대입한다 — 복원 포함 112.9 → 2.3 ms. 카메라 JPEG 도 같다 |
| 상태 줄 `처리 ms` | 토픽별 콜백(복원 · 조립 · 발행) 평균/최대 — 5 초 창. 마스크 해제 · JSON 은 수신 스레드에서 따로 걸린다 |
| 고친 뒤 (브리지 · 인지만) | LiDAR 수신 − 헤더 0.037 s(고치기 전 부하 주행 1.99 s) · 콜백 평균 14 ms · 최대 18 ms · 브리지 CPU 27% · 9090 수신 대기(Recv-Q) 6 연결 모두 0 |
| 고친 뒤 (판단 · 제어 · 기록기 · 감시까지 띄운 주행 중) | LiDAR 수신 − 헤더 중앙 0.079 s · 최대 0.136 s · 4.8 Hz · 헤더 간격 0.208 s = 수신 간격 0.209 s · 역순 0 · 콜백 평균 14~16 ms · 브리지 CPU 40%(고치기 전 113%) · Recv-Q 0 |
| 고친 뒤 K-City 1바퀴 (같은 조건) | 인지가 버린 LiDAR 프레임 **0**(고치기 전 362) · 인지 LiDAR 지연(IMU 대비) 중앙 0.01 · 95% 0.07 · 최대 0.13 s · 브리지 4.82 Hz · 콜백 평균 14.6 · 최대 32.8 ms · ACC 0 · 최대 횡오차 0.245 m |
| LiDAR 주기 | 헤더 간격 0.204 s(4.9 Hz) 그대로 빠짐없이 전달한다. 09-11 모니터 실측 10 Hz 와 달라 MORAI 센서 주기 설정을 확인해야 한다 |
| 고치기 전 순서 뒤섞임 | 부하 주행 기록에서 LiDAR 헤더 시각이 도착 순서와 어긋났다(연속 간격 −16 ~ +17 s). 고친 뒤 0.200~0.221 s 로 단조 증가 |

## 상태 줄 로그 분리 (S15P21A205-95)

| 항목 | 내용 |
|---|---|
| 증상 | 주행 중 25 s — `/perception/pose` 19.71 Hz · **1.00 s 마다** 최대 123 ms 간격 23 번 |
| 원인 | 리포가 /mnt/c(WSL 9P)라 rclpy 로그 한 줄이 호출 위치를 찾느라 92 ms(/tmp 0.28 ms). 1 s 상태 줄이 같은 스레드의 발행 타이머를 막았다 |
| 조치 | 센서 구독 · 발행 타이머는 `MutuallyExclusiveCallbackGroup` 하나, 상태 줄은 다른 그룹 · `MultiThreadedExecutor(num_threads=2)` — `control_node` · `morai_io_node` 와 같은 방식(S15P21A205-91) |
| 상태 줄 `처리 ms` | 콜백별(gps · imu · lidar · radar · 발행) 처리 시간 평균/최대 — 1 s 창 |
| 상태 줄 `발행 간격 최대` | 노드 안에서 잰 pose 발행 간격 최대 — 1 s 창. 받는 쪽 간격에 섞이는 DDS · 수신 프로세스 지연과 가른다 |
| 센서 브리지 | 발행은 rosbridge 수신 스레드, 로그는 실행기 스레드라 갈라져 있다. 주행 중 40 s — 명목 1.6 배 넘는 간격이 상태 줄 시각 0.4 s 창에 든 수 imu 5/56 · gps 1/5 · radar 5/57 (우연히 겹칠 비율 8%). 고치지 않는다 |

| `/perception/pose` 간격 (명목 50 ms) | 고치기 전 | 고친 뒤 |
|---|---|---|
| 정지 · 받는 쪽 | 19.60 Hz · 최대 142.8 ms | 20.00 Hz · 최대 80.4 ms |
| 주행 · 받는 쪽 | 25 s — 19.71 Hz · 1.00 s 마다 최대 123 ms 23 번 | 60 s — 20.00 Hz · 최대 87.0 ms · 60 ms 초과 14 · 80 ms 초과 3 · 긴 간격 사이 0.6~14.6 s(1.00 s 주기 없음) |
| 주행 · 노드 안 (같은 60 s) | — | 최대 86 ms · 60 ms 넘은 초 7 · 80 ms 넘은 초 2 · 콜백 최대 lidar 8.0 · 발행 2.3 ms |
| K-City 1바퀴 (판단 · 제어 · 기록기 함께) | — | 첫 바퀴 582.3 s · 최대 횡오차 0.203 m · ACC 0 · ABORT 0 · `/control/cmd` 29.6~30.0 Hz |

남은 긴 간격 대조 — 주행 중 **같은 60 s** 에 함께 쟀다.

| 대상 | 60 ms 초과 | 80 ms 초과 | 최대 |
|---|---|---|---|
| 인지 노드 · 받는 쪽 | 9 | 1 | 92.3 ms |
| 인지 노드 · 노드 안 (1 s 창 수) | 4 | 1 | 87 ms |
| 대조 — rclpy 20 Hz 타이머 하나 (부하 · 로그 · 스레드 없는 프로세스) | 11 | **7** | 101.5 ms |
| 대조 — 파이썬 50 ms 수면 루프 (rclpy 없음 · 늦음 10 · 30 ms 초과로 환산) | 10 | 4 | 90.9 ms |

| 항목 | 내용 |
|---|---|
| 콜백 | 같은 60 s 콜백 최대 lidar 9.7 · radar 5.0 · 발행 2.0 ms. 앞선 두 60 s 측정에서 80 ms 넘은 초의 콜백 최대는 4~6 ms |
| 수면 루프와 겹침 | 다른 60 s — pose 60 ms 초과 25 번 중 수면 루프가 10 ms 넘게 늦은 구간과 겹친 것 0 |
| 합성 부하 재현 (센서 없음 · 주행 중 같은 VM · 30 s) | 80 ms 초과 — `MultiThreadedExecutor(2)` 1 · `(4)` 2 · `SingleThreadedExecutor` + 상태 줄 별도 스레드 1 |

## 확인 방법

**순서대로 본다.** 앞이 막혀 있으면 뒤는 증상이 같아서 구분이 안 된다.

```bash
ros2 topic hz /eagleeye/gps                        # 1) 브리지 — GPS 10 Hz · LiDAR 10 Hz
ros2 topic echo /eagleeye/radar --once | head -40  #    amplitude 10.0 인 슬롯이 있어야 한다
ros2 topic hz /perception/pose                     # 2) 인지 — publish.rate_hz (기본 20)
ros2 topic echo /perception/pose --field pose.pose.position   #    (0,0) 근처면 GPS 미수신. 맵 좌표는 수백~수천 m
ros2 topic echo /perception/tracks --once          # 3) objects 가 비어도 header 는 온다. source·confidence 를 본다
ros2 topic info /perception/pose                   # 4) Subscription count ≥ 1 — 이름·QoS 오류를 가르는 유일한 지표
```

`ros2 topic list` 에 이름이 보이는 것은 아무 증거도 아니다. 구독만 해도 뜬다. ROS 없이 센서만 볼 때는 `bash scripts/monitor.sh` —
측위·클러스터링·레이더 추적은 인지 노드와 같은 모듈을 호출한다. 다만 PointCloud2 디코딩 경로는 다르다(모니터는 rosbridge JSON,
인지 노드는 ROS 2 메시지). 화면 읽는 법은 [센서연동-구현.md §6](센서연동-구현.md).

## 상태

| 항목 | 확인 방법 | 상태 |
|---|---|---|
| GPS 좌표·속도 | 좌표 미분과 대조 | **검증** — 비율 1.0~1.5, 정지 시 0.00 |
| IMU yaw · 카메라 | 주행 중 변화 · 프레임 수신 | **검증** — 카메라 10 Hz · 47~60 KB |
| LiDAR · 레이더 | 클러스터 수 변화 · 참값 `rel_x` 대조 | **검증** — 관심 3046→1118, 클러스터 8→2 · 중앙 오차 −1.16 m |
| `colcon build` (이 패키지) | 2026-09-11 실측 | **성공** (14.5 s) |
| `eagleeye_msgs` 빌드 | 2026-09-11 실측 | **실패** — 리포 경로의 한글 때문. 상세는 [`eagleeye_msgs`](../eagleeye_msgs/README.md) |
| `perception_node` 실행 | 2026-09-13 실주행 | **검증** — `eagleeye_msgs` 는 ASCII 경로(`~/eagleeye_msgs_ws`)에 따로 빌드해 얹는다 |
| `/perception/pose` · `/perception/tracks` 발행 | 참값(gRPC) 대조 · K-City 1바퀴 | **검증** — 측위 오차 평균 0.39 · 95% 1.00 m. 오차는 거의 진행 방향 지연(80 ms 안팎) |
| 제어 노드와의 연결 | K-City 순환 1바퀴 | **검증** — 인지 결과만으로 완주, 경로 횡오차 최대 0.275 m (S15P21A205-76) |
| 센서 프레임 시각 정합 | 단위 테스트 · 곡선 통과 · K-City 1바퀴 | **검증** — 7 통과 · 곡선 통로 안 객체 13 → 0 · 1바퀴 ACC 상태 줄 17 → 0 (2026-09-13, 위 절) |
| 센서 브리지 처리 | 벤치마크 · 주행 중 측정 · K-City 1바퀴 | **검증** — LiDAR 대입 103 → 0.12 ms · 주행 중 수신 − 헤더 1.99 → 0.079 s · 1바퀴 버린 LiDAR 프레임 362 → 0 (2026-09-13 · S15P21A205-93) |
| 상태 줄 로그 분리 | 주행 중 pose 간격(받는 쪽 · 노드 안) · 같은 구간 대조 타이머 · K-City 1바퀴 | **검증** — 1.00 s 주기 멈춤 사라짐 · 60 s 80 ms 초과 인지 노드 1 / 빈 rclpy 타이머 7 · 1바퀴 최대 횡오차 0.203 m (2026-09-14 · S15P21A205-95) |

위 표의 GPS · IMU · LiDAR · 레이더 검증은 **패키지를 쪼개기 전** 결과다. LiDAR 최근접 `0.0 m` 는 자기 차체였고 차체 박스로 뺐다.
남은 것 — 놓친/거짓 물체 수치화, 카메라 인지로 차종 분류 채우기, 인지 yaw 흔들림(참값 대비 ±3°) 줄이기, MORAI LiDAR 원천 주기 4.9 Hz 확인(09-11 모니터 실측은 10 Hz).

## 더 읽을 것

| 문서 | 다루는 것 |
|---|---|
| [센서연동-구현.md](센서연동-구현.md) | rosbridge 를 왜 쓰는지, WebSocket 조각 재조립, 언마스킹 성능, 연결 절차, WSL2↔MORAI DDS. **센서를 다루기 전에 먼저 본다** |
| [`eagleeye_msgs`](../eagleeye_msgs/README.md) · [`eagleeye_control`](../eagleeye_control/README.md) | `TrackedObject` 필드 정의 · 제어·gRPC·차가 안 움직일 때 |
| [TROUBLESHOOTING.md](../TROUBLESHOOTING.md) | MORAI 연결 · 실행 절차 · 막혔을 때 3분 진단 |
| 명세 | [인지 §3.6](../../docs/spec/07-인지노드.md) · [ICD §3.4](../../docs/spec/06-토픽인터페이스ICD.md) · [패키지 구조 §3.3](../../docs/spec/05-ROS패키지구조.md) |
