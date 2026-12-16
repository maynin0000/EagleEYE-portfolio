# run 산출물 규격 — 시나리오 노드 ↔ AI 파트 계약

`eagleeye_scenario` 가 한 번의 주행(run)으로 남기는 것과, AI 파트가 그것을 어떻게
읽는지를 정한다. **두 파트의 유일한 계약면이다.** 여기 적힌 경로·열 이름·단위가
바뀌면 양쪽 MR 이 함께 가야 한다.

- 대상 티켓: `S15P21A205-134 [SIM] 관리 페이지 학습 데이터 수집 기능 추가`
- 맞물리는 티켓: `S15P21A205-119` (데이터 확보) · `118` (시퀀스) · `120` (모델)

## 기준 문서

수치와 형식은 **AI 브랜치 문서를 우선한다.** 이 문서는 그것을 시나리오 노드가
무엇을 써야 하는지로 옮긴 것이고, 충돌하면 아래가 이긴다.

| 문서 | 정하는 것 |
|---|---|
| `ai/README.md` 「이상주행 모델 확정 기준」 | 주기·피처·시퀀스·모델 구조. **`기법3_..._v2/v3` 가이드보다 우선한다** (같은 문서에 명시) |
| `ai/feature/PREPROCESSING_INTERFACE.md` | 전처리 관측값 형식, GT 비교 대응표, 검증 항목 |
| `ai/feature/FEATURES.md` | 7피처 정의·순서·단위, 저장 데이터 검증 경로 |
| `ai/docs/AI_협업_구조_및_ERD_연동_결정.md` | 입력 센서 구성, 모듈 경계 |

확정값 중 이 문서가 따르는 것:

| 항목 | 값 | 출처 |
|---|---|---|
| 입력 센서 | Camera · 3D LiDAR · GPS · IMU · MGeo | 협업구조 §2 |
| **2D LiDAR · Radar** | **사용하지 않는다** | 협업구조 §2 (09-14 갱신) |
| 피처 생성 주기 | 5 Hz | `ai/README.md` |
| GT 사용 범위 | 라벨 생성과 평가 전용. 운영 입력에서 제외 | `ai/README.md` |
| 정상 행동 5종 | 직진 · 좌회전 · 우회전 · 왼쪽 차로변경 · 오른쪽 차로변경 | `ai/README.md` 「학습 데이터 구성」 |
| 이상 유형 | 차선 내외 지그재그 · 직선/코너 차선침범 · 반복 가감속, 각 약·중·강 | 〃 |

> **Radar 를 뺀 것이 운용을 바꾼다.** `collect_suspect.py` 는 레이더를 rosbridge 로
> 받느라 MORAI 에서 `Disconnect → Connect` 를 사람이 눌러야 했다
> ([데이터수집-사용법.md §2-3](../../../docs/데이터수집-사용법.md)). 레이더가 빠지면서
> **run 한 번에 사람 손이 필요 없다.** 반복 실행이 여기서 가능해진다.

## 디렉터리 배치

**AI 검증 코드가 여는 경로를 그대로 쓴다.** 변환 단계를 두지 않기 위해서다.
AI 파트는 run 디렉터리를 `ai/feature/sample_data/` 에 걸기만 하면 기존 스크립트가
그대로 돈다.

```
ros2/runs/<YYYYMMDD-HHMMSS>-scenario/
├── manifest.json                    봉인 기록. 없으면 학습에 쓰지 않는다 (SIM-20)
├── meta.json                        실행 조건 전체
├── events.jsonl                     행동 구간 · 주입 · 실측 재계산 이벤트
├── target_gt/
│   └── gt.csv                       5-1. 43열 + 시나리오 고유 열
├── npc_gt/                          주변 NPC 참값. **NPC 가 있었던 run 에만 있다**
│   └── gt.csv                       한 틱에 NPC 수만큼 행
├── ego/                             자차(PATROL) motion 보정용
│   ├── gps-2.bin
│   └── imu-3.bin
├── target_measurements/             대상 차량 관측용
│   ├── lidar3d-1.bin
│   └── camera-4.bin
└── context/
    ├── sensors.json                 센서 구성 원본 사본 (장착 위치·포트)
    ├── camera_info.json             K · D · FOV · extrinsic
    ├── capture_summary.json         센서별 수신 통계와 누락 구간
    └── mgeo/
        ├── link_set.json
        ├── node_set.json
        └── global_info.json         local_origin_in_global — GPS 변환에 필수
```

경로 근거 — `ai/feature/validation/` 의 실제 참조다.

| 경로 | 읽는 곳 |
|---|---|
| `target_gt/gt.csv` | `prepare_preprocessed_sample_data.py:39` |
| `ego/gps-2.bin` · `ego/imu-3.bin` | `lidar_sample_data_adapter.py:39,59` |
| `target_measurements/lidar3d-1.bin` | `lidar_sample_data_adapter.py:98` |
| `context/sensors.json` | `lidar_sample_data_adapter.py:125` |
| `context/mgeo/global_info.json` | `lidar_sample_data_adapter.py:123` |
| `context/mgeo/link_set.json` | `lidar_sample_data_adapter.py:127` |

> `global_info.json` 은 **필수다.** `local_origin_in_global` 이 없으면 GPS 의
> WGS84 → UTM 결과를 지도 좌표로 옮길 수 없다 (adapter:124).

### 센서 파일 이름은 `<타입>-<unique_id>.bin` 이다

`unique_id` 는 MORAI 센서 구성(`sensor_revise.json`)의 `m_SensorUniqueID` 다.
AI 어댑터가 **파일명을 그대로 박아 두고 있으므로** 센서 구성에서 이 번호를 바꾸면
조용히 파일을 못 찾는다.

| 센서 | unique_id | 파일 | destinationPort | 주기 |
|---|---:|---|---:|---|
| Camera | 4 | `camera-4.bin` | 9092 | 0.1 s |
| 3D LiDAR | 1 | `lidar3d-1.bin` | 2368 | 0.2 s |
| GPS | 2 | `gps-2.bin` | 9094 | 0.1 s |
| IMU | 3 | `imu-3.bin` | 9195 | 0.05 s |

3D LiDAR 주기 0.2 s 가 곧 피처 5 Hz 의 근거다. 관측값 생성 주기를 여기에 맞춘다.

## `target_gt/gt.csv`

`collect_suspect.py` 의 43열을 **열 이름·순서 그대로** 쓰고, 시나리오 노드 고유 열을
뒤에 덧붙인다. AI 파서가 `csv.DictReader` 라 추가 열은 무시된다.

43열을 그대로 쓰는 이유는 호환 때문만이 아니다. `PREPROCESSING_INTERFACE.md`
「GT 비교 권장」이 **열 이름을 직접 지정하고 있다.**

| 전처리 결과 | 비교할 GT 열 |
|---|---|
| `relative_x` · `relative_y` | `rel_x` · `rel_y` |
| `position_x` · `position_y` | `sus_x` · `sus_y` |
| `heading_rad` | `sus_yaw` 를 rad 로 |
| `ego_heading_rad` | `pat_yaw` 를 rad 로 |
| `speed_mps` | `sus_speed_kph` 를 m/s 로 |

### 43열

| 묶음 | 열 |
|---|---|
| 시각·단계 (4) | `t` `t_sim_us` `tick` `stage` |
| PATROL (17) | `pat_x` `pat_y` `pat_z` `pat_roll` `pat_pitch` `pat_yaw` `pat_vx` `pat_vy` `pat_speed_kph` `pat_ax` `pat_ay` `pat_yaw_rate` `pat_throttle` `pat_brake` `pat_steer` `pat_s` `pat_cte` |
| SUSPECT (17) | `sus_x` `sus_y` `sus_z` `sus_roll` `sus_pitch` `sus_yaw` `sus_vx` `sus_vy` `sus_speed_kph` `sus_ax` `sus_ay` `sus_yaw_rate` `sus_s` `sus_cte` `sus_bbox_len` `sus_bbox_width` `sus_bbox_height` |
| 상대량 (5) | `rel_x` `rel_y` `rel_range` `rel_speed_kph` `rel_heading_deg` |

`*_yaw_rate` 둘을 빼면 전부 `GetAllActorsState` 가 이미 돌려주는 필드에서 나온다
— `transform`, `global_velocity`, `acceleration`, `vehicle_state`,
`bounding_box`. 새 데이터 원천이 필요 없다.

#### `*_yaw_rate` 는 yaw 를 미분해 만든다 (2026-09-17)

`angular_velocity.z` 를 그대로 쓰던 열이 **차가 도는 것과 무관했다.**
`runs/20260917-142704-batch-turn` 의 교차로 회전 run 7개에서 —

| | `angular_velocity.z` | `sus_yaw` 미분 |
|---|---|---|
| yaw 미분과의 상관 | **0.0** (양 차량 · 7 run 전부) | — |
| 최대 크기 [rad/s] | 0.15 ~ 0.40 | 0.52 ~ 0.84 |
| 적분하면 | 뜻 없는 값 | **−81 ~ −90도** (경로의 회전각 −86 ~ −93도와 일치) |
| 88도 우회전 중 | **+0.36** (좌회전) 이 찍힌다 | 부호가 맞는다 |

급조향 같은 **과도에만** 반응하는 값이라, 3초 넘게 도는 회전 구간에서는 0 에
가깝고 진입부에서만 튄다. 그래서 `SWERVE` 가 엉뚱한 시점에 찍히고(run 당 0~16개)
정작 회전은 놓쳤다. 지금은 `transform.rotation.z` 를 0.25초 창으로 뒤로 차분해
만든다 (`runtime/recorder.py` 의 `_YawRate`) — 반응이 창의 절반만큼 늦는 대신
값이 물리와 맞는다. **이전 run 은 `*_yaw` 열이 남아 있으므로 같은 방법으로
다시 계산할 수 있다.**

> 요레이트는 이제 **판정에 쓰지 않는다.** 회전을 사행으로 세던 것이 그 때문이었다
> — 아래 「사행은 요레이트가 아니라 횡편차로 본다」.

### `gt.csv` 는 30 Hz 다 — 쓰기 전에 5 Hz 로 리샘플링할 것

주행 루프가 30 Hz 라 `gt.csv` 도 30 Hz 로 나온다. 실제 주기는 `meta.json` 의
`sampling_rate_hz` 에 적힌다. 피처 계약은 5 Hz 이므로
[`PREPROCESSING_INTERFACE.md`] 의 전처리 순서 1번 **"timestamp 정렬 및 5 Hz
리샘플링"을 건너뛰면 안 된다.**

**건너뛰면 조용히 틀린다.** 실측 (run `20260916-121159`, 1,608행) — 같은
`gt.csv` 를 `FeatureSampleCalculator` 에 그대로 먹인 것과 6개마다 솎아 5 Hz 로
먹인 것의 차이다.

| | `a_long` 최소 | `a_long` 최대 | `a_lat` 범위 |
|---|---:|---:|---|
| 30 Hz 그대로 | **-103.01** | **+104.08** | ±6.2 |
| 5 Hz 로 솎음 | -6.03 | +5.99 | ±4.2 |

30 Hz 쪽은 물리적으로 불가능한 값인데 **오류를 내지 않고 그냥 나온다.** 속도·
가속도 계산기가 0.2초 간격을 전제로 맞춰져 있어서다. `v_long` 은 두 경우가 거의
같아(13.56 / 13.26) 속도만 보면 이상을 못 느낀다 — 가속도에서만 드러난다.

`ai/feature/validation/prepare_preprocessed_sample_data.py` 는 개발용 스크립트라
리샘플링을 하지 않는다. 학습 데이터를 만들 때는 그 앞에 리샘플링을 넣어야 한다.

### 단위와 부호

| 항목 | 규약 |
|---|---|
| `t` | 주행 시작 기준 경과 초 |
| `t_sim_us` | **epoch 마이크로초.** `Simulator/GetTimestamp` 원본값 |
| `*_speed_kph` | **이미 km/h 다.** 3.6 을 곱하면 안 된다 |
| `*_yaw` 계열 | degree. **차체 방향(`rotation.z`)이고 이동 방향이 아니다** |
| `*_yaw_rate` | rad/s. **좌회전이 양수.** `*_yaw` 를 0.25초 창으로 미분한 값이다 (위 「yaw 를 미분해 만든다」) |
| `rel_x` | PATROL 기준. 앞이 양수 |
| `rel_y` | PATROL 기준. **왼쪽이 양수** |
| `sus_bbox_*` | 사이드미러가 포함돼 제원보다 넓다. 정확한 값은 `meta.json` 의 `vehicle_spec` |

> `sus_yaw` 가 차체 방향인 것이 중요하다. `FEATURES.md` §3 이 "GT 의 `heading_rad`
> 는 차체 방향, 센서 샘플은 이동 방향 추정값" 으로 둘을 구분한다. 저속 구간에서
> 두 값이 갈리는데, GT 쪽을 이동 방향으로 바꾸면 그 비교가 무의미해진다.

### `stage` 는 실측에서 재계산한 정상 행동이다

`collect_suspect.py` 의 `stage` 는 **계획된 주행 단계**였다. 시나리오 노드에서는
뜻이 다르다 — **실측 상태에서 재계산한 행동 라벨**이다.

| 값 | 뜻 |
|---|---|
| `STRAIGHT` | 아래 어디에도 해당하지 않는 구간 |
| `LEFT_TURN` · `RIGHT_TURN` | 경로 접선 방향 누적 변화와 요레이트 부호로 판정 |
| `LANE_CHANGE_LEFT` · `LANE_CHANGE_RIGHT` | 횡방향 오프셋 전이와 `sus_link` 변경으로 판정 |
| `STOPPED` | 정지 구간. **정상 주행 증거로 누적하지 않는다** (`ai/README.md`) |

명세 §3.10-(4) 다 — **지령이 곧 결과가 아니다.** TrajectoryTracking 은 추종 오차가
있는 제어이므로 "무엇을 시켰는가" 를 라벨로 쓰면 조용히 틀린다. 의도한 쪽은
`events.jsonl` 의 주입 기록에 따로 남고, 둘의 차이가 추종 오차의 정량 지표다.

판정 임계값은 `events.jsonl` 로도 나가므로, 임계값이 바뀌면 **재수집 없이 라벨만
다시 만든다.**

### 시나리오 노드 고유 열 (43열 뒤)

주행 해석에 필요하지만 GT 계약은 아니다.

| 열 | 내용 |
|---|---|
| `zone` | 지금 들어가 있는 주입 구간 index. 없으면 빈칸 |
| `sus_link` | SUSPECT 의 현재 MGeo 링크. **주행 판단에는 안 쓴다** — 차로 이탈 사후 확인용 |
| `avoid_offset` · `avoid_blocked` · `avoid_speed_limit` | SUSPECT 회피 상태 |
| `pat_avoid_offset` · `pat_avoid_blocked` · `pat_avoid_speed_limit` | PATROL 회피 상태 |
| `pat_target_kmh` · `pat_throttle` · `pat_brake` | PATROL 이 무엇을 지령했는지 |
| `sus_lane_offset` | SUSPECT 가 **PATROL 경로 기준** 어느 쪽에 얼마나 [m]. 좌측 양수. SUSPECT 가 다른 경로를 탈 때만 채워진다 (옆 차선 주행 · 차선 변경) |
| `sus_overtake` · `sus_overtake_offset` | SUSPECT 추월 기동 상태와 그 기동이 경로를 옆으로 민 양 [m]. 기동 중이 아니면 빈칸 |

> `sus_cte` 와 `sus_lane_offset` 은 다른 것을 담는다. 옆 차선 주행에서 `sus_cte`
> 는 **SUSPECT 자기 차선** 기준 유지 오차(0 근처)이고, `sus_lane_offset` 이 차선
> 관계(-3.5 근처)다. 한 열에 담으면 "차선을 하나 옆으로 잡고 달린 것" 과 "차선을
> 3.5 m 벗어난 것" 이 구분되지 않는다.

> **추월은 `avoid_offset` 으로 알 수 없다.** 추월 기동 중에는 참값 AD 가 회피
> (lattice)를 쉬게 하므로 그 열이 0 인데 차는 옆 차로에 있다. 주입 구간 밖에서
> 튄 요레이트의 출처를 가릴 때 `sus_overtake` 를 같이 봐야 한다. 느린 앞차
> 추월은 2026-09-21(S15P21A205-198)부터 켜져 있다.

> **차선 변경 run 은 이 열이 움직이는 것으로 드러난다** — 0 에서 ∓3.5 로 넘어간
> 구간이 곧 그 기동이고, 언제 넘어가라고 시켰는지는 `meta.json` 의
> `suspect_route.lane_change` 에 있다. `sus_cte` 는 그동안에도 0 근처다 (SUSPECT
> 는 자기 경로를 따라가고, 그 경로 자체가 옆으로 옮겨 간다).

> 회피 기동은 이상주행과 **구분되지 않는 횡방향 움직임**이다. 이 열이 없으면
> 주입 구간 밖 요레이트가 오염됐는지 사후에 가릴 수 없다. PATROL 쪽도 마찬가지로
> 중요하다 — 카메라를 든 쪽이 비껴가면 SUSPECT 를 담은 구도가 그 구간만 달라진다.

## `npc_gt/gt.csv` — 주변 NPC 참값

주변 교통으로 놓은 NPC 하나하나의 참값이다. **NPC 가 한 대라도 있었던 run 에만
있다** — 파일이 있고 없음이 곧 "이 run 에 주변 트래픽이 있었는가" 다.

### 43열에 붙이지 않고 따로 낸다

NPC 대수는 run 마다 다르다 (대량 수집의 `npc_count` 는 0~14). 열로 펴면
`npc1_x`·`npc2_x`… 처럼 **run 마다 스키마가 달라지고**, 한 배치의 산출물을
한 표로 읽을 수 없게 된다. 한 틱에 NPC 수만큼 행을 내면 대수와 무관하게 열이
고정된다.

`target_gt/gt.csv` 와는 **`tick` 으로 붙는다.** 두 파일은 같은 호출에서 같은
틱 번호로 쓰이므로(`runtime/recorder.py:sample`) `t` 도 같다.

```python
import csv, collections
gt   = list(csv.DictReader(open('target_gt/gt.csv', encoding='utf-8')))
npcs = collections.defaultdict(list)
for row in csv.DictReader(open('npc_gt/gt.csv', encoding='utf-8')):
    npcs[row['tick']].append(row)          # 그 틱에 살아 있던 NPC 전부
```

### 열 (32)

| 묶음 | 열 |
|---|---|
| 시각·차량 (7) | `t` `t_sim_us` `tick` `npc_id` `npc_slot` `npc_kind` `npc_arrived` |
| 상태 (15) | `npc_x` `npc_y` `npc_z` `npc_roll` `npc_pitch` `npc_yaw` `npc_vx` `npc_vy` `npc_speed_kph` `npc_ax` `npc_ay` `npc_yaw_rate` `npc_bbox_len` `npc_bbox_width` `npc_bbox_height` |
| 위치 (1) | `npc_link` |
| PATROL 기준 (5) | `rel_x` `rel_y` `rel_range` `rel_speed_kph` `rel_heading_deg` |
| SUSPECT 기준 (4) | `sus_rel_x` `sus_rel_y` `sus_rel_range` `sus_rel_speed_kph` |

`npc_kind` 가 **누가 몰았는지**를 가른다 — `DRIVING`·`STOPPED`·`WAITING` 은
시뮬레이터 내장 AI 가 몬 NPC 이고, **`ESCORT` 는 우리 참값 AD 가 몬 동행 차량**
이다 (`runtime/escorts.py`). 두 종류는 거동이 다르므로 학습·분석에서 섞으면 안
된다. 무엇을 어떻게 놓았는지는 `meta.json` 의 `escorts` 명부에 있다.

상태 15열은 43열의 `sus_*` 묶음과 **같은 순서·같은 출처**다 (`_block`). 단위와
부호 규약도 같다 — 속도는 km/h, `*_yaw` 는 차체 방향(deg), `*_yaw_rate` 는
rad/s 로 좌회전이 양수이고 yaw 를 0.25초 창으로 미분해 만든다.

**상대량을 두 기준으로 낸다.** 쓰임이 다르기 때문이다 —

| 기준 | 물음 |
|---|---|
| `rel_*` (PATROL) | 카메라·라이다에 **무엇이 담겼는가.** 43열의 `rel_*` 와 같은 규약이라 SUSPECT 와 한 축에서 비교된다 |
| `sus_rel_*` (SUSPECT) | 대상 차량 **주변에 차가 몇 대 어디에** 있었는가. 이상주행 판정이 주변 교통 때문인지 가릴 때 쓴다 |

### `npc_slot` · `npc_arrived`

| 열 | 뜻 |
|---|---|
| `npc_slot` | 대량 수집이 놓은 자리 (`AHEAD_1` · `RIGHT_SUS` · `BEHIND_2` …). 사람이 지도에 찍은 NPC 는 빈칸이다 |
| `npc_arrived` | 목적지에 닿아 더 안 움직이면 1. **대량 수집에서는 0이어야 한다** — 1이 찍힌 run 은 트래픽이 도중에 사라진 run 이다 |

`DESTROY` 로 지워진 NPC 는 그 틱부터 행이 없다. 빈 상태로 행을 남기면 좌표
0,0 짜리가 쌓여 "원점에 차가 있었다" 가 된다.

### `meta.json` 의 `escorts`

동행 차량 명부 — **우리가 몬 주변 차량**이다 (`runtime/escorts.py`). `npcs` 와
따로 두는 까닭은 모는 주체가 달라 손잡이도 다르기 때문이다.

| 키 | 뜻 |
|---|---|
| `id` · `kind` | `escort_1` … · 늘 `ESCORT` |
| `max_velocity_kmh` | **목표** 속도. NPC 의 `speed_kmh`(상한)와 다르다 |
| `goal` | 도착점. 닿으면 그 자리에 선다 (사라지지 않는다) |
| `model` · `color` | 띄운 차종과 색 |
| `vehicle_spec` | 시뮬레이터에서 읽은 축거·전장·최대조향. **차종마다 다르다** |

### `meta.json` 의 `npcs`

무엇을 어떻게 놓았는지의 명부다. **지령이 실제로 먹었는지를 같이 남긴다** —
속도 지정은 상한이라 안 걸릴 수 있고, 경로 지정은 이 빌드에서 시뮬레이터가
그 길을 끝까지 따라가는지가 아직 실측 전이다.

| 키 | 뜻 |
|---|---|
| `id` · `slot` · `kind` | 어느 차가 어느 자리에 |
| `speed_kmh` | 걸려고 한 최고 속도 |
| `speed_limited` | `SetVehicleDynamicsSpeedLimit` 이 **에러를 안 냈는가.** 참이어도 건 속도가 그 도로의 AI 속도보다 높으면 아무 제한도 안 걸린다 — 실제 속도는 `npc_gt/gt.csv` 의 `npc_speed_kph` 로 본다. **2026-09-24 이전 run 은 단위 버그로 전부 제한이 안 걸렸다** (m/s 자리에 km/h 를 보냈다) |
| `routed` · `links` | `SetVehicleRoute` 가 먹었는가와 건넨 링크 수. 거짓이면 목적지만 주고 경로는 시뮬레이터가 짰다 — 그 차는 run 마다 다른 길로 간다. **2026-09-25 이전 run 은 요청 모양 버그로 전부 거짓이다** (링크를 문자열 목록으로 보내 직렬화에서 깨졌다) |
| `goal` · `on_arrival` | 도착점과 도착 동작 |

## `events.jsonl`

한 줄이 한 이벤트다. `{"t": 경과초, "event": 이름, ...}`.

| event | 언제 | 추가 필드 |
|---|---|---|
| `BEHAVIOR` | 정상 행동 구간의 시작·끝 | `name` (5종) · `phase` (`start`\|`end`) |
| `INJECT` | 외란을 실제로 쏜 순간 | `zone` · `type` · `severity` · `magnitude` · `duration` · `s` |
| `HARD_BRAKE` · `HARD_ACCEL` | 실측 가속도가 임계값을 넘음 (±3.0 m/s²) | `accel_x` |
| `SWERVE` | **횡편차 부호 반전 + 진폭 > 0.3 m, 2초 이내** | `amplitude` (m) · `seconds` |
| `ZIGZAG` | `SWERVE` 3회 이상 / 6초 | `reversals` · `seconds` |
| `NPC_ARRIVED` | NPC 가 도착 동작 수행 | `id` · `action` · `distance` · `speed_kmh` |
| `PATROL_BLOCKED` | 회피할 곳이 없어짐 | `blocked` |
| `CAPTURE_DOWN` | 캡처 프로세스가 죽음 | 센서 태그 |
| `ABORT` | 주행 중단 | `reason` |
| `END_NEAR` | 경로 끝 **앞에서 멈춘 것**을 도착으로 봤다 | `remain` (남은 m) |
| `END` | 정상 종료 | 요약 |

`END_NEAR` 는 참값 AD 의 종단 제동 때문에 생긴다 — 마지막 점 1.8~2.9 m 앞에 서고
거기서 더 나아가지 않는다 (실측 `runs/20260917-142704-batch-turn` 의 회전 7개).
`remain` 이 크면(수 m) 그 run 의 마지막 구간이 기록에 없다는 뜻이다.

**`INJECT` 는 지령이고 `HARD_BRAKE`·`SWERVE` 는 실측이다.** 둘을 같은 파일에 두되
섞지 않는다. 라벨은 실측 쪽에서 나온다.

#### 사행은 요레이트가 아니라 횡편차로 본다 (2026-09-17)

전에는 `abs(yaw_rate) >= 0.20` 한 표본으로 `SWERVE` 를 찍었다. **그 값으로는
교차로 회전과 사행이 갈리지 않는다** — 실측 비교:

| | 요레이트 최대 | 0.20 초과 | 부호 전환 | 횡편차 폭 |
|---|---|---|---|---|
| 주입 사행 (`20260916-161409`) | +0.64 | 4.0초 | **4회** | **2.22 m** |
| 교차로 우회전 (`20260917-142900`) | −0.72 | 3.5초 | 1회 | 0.43 m |
| 같은 run 의 직선 구간 | 0.02 | 0초 | 0회 | 0.08 m |

크기와 지속 시간은 사실상 같고(회전이 더 크다) 갈리는 것은 **부호 전환 횟수와
차선 기준 횡편차**다. 회전하는 차는 자기 경로를 정확히 따라가고, 사행하는 차는
경로를 좌우로 벗어난다 — 사행은 *경로에 대한 이탈의 반복*이고 회전은 *경로
자체가 도는 것*이다.

지금 기준은 `docs/spec/08-판단노드.md` 의 증거 표를 그대로 옮긴 것이고(SWERVE
가중치 12 · ZIGZAG 25), AI 쪽 정의와도 같다 —
`ai/docs/MORAI_이상주행_AI_학습_탐지_정의.md` §4.2 의 `lane_center_offset` ·
`lateral_reversal_count`, 기법3 가이드 §6.2 *"월드 절대좌표를 그대로 입력하면
곡선도로 정상주행을 횡이동으로 오인할 수 있으므로 C1·C2·C4 에는 차선 기준
좌표가 필수"*, §9.2 *"정상 차로변경 한 번은 C1 로 라벨링하지 않는다"*(= 반복을
요구하는 `ZIGZAG`).

바꾼 기준을 기록된 run 에 다시 돌린 결과 (`test/test_swerve_runs.py` 가 같은
것을 확인한다):

| run | 옛 기준 | 새 기준 |
|---|---|---|
| 사행 주입 `20260916-144035` | 6.8초치 표본 | **SWERVE 4 · ZIGZAG 1** |
| 사행 주입 `20260916-161409` | 4.0초치 | **SWERVE 2** |
| 교차로 회전 7개 | run 마다 2.8~3.9초치 | **전부 0** |

**판정 근거를 이벤트에 같이 싣는다** (`amplitude`·`seconds`·`reversals`). 문턱을
나중에 바꿀 때 기존 run 을 다시 볼 수 있어야 한다.

명세 표에는 아직 안 내는 증거가 남아 있다 — `LANE_TOUCH`·`LANE_CROSS`(차선 폭과
차량 외곽이 필요하다. `sus_bbox_*` 는 이미 기록 중이다)와 `FLOW_DEV`. `161409`
의 첫 ±1.65 m 이탈처럼 **2초보다 느린 큰 편차**는 사행이 아니라 그쪽에서 잡힐
거동이다.

## `context/capture_summary.json`

패킷 수만으로는 부족하다. `ai/README.md` 가 "측정값, 보간값, 예측값과 누락 상태를
구분한다", "짧은 누락은 보간할 수 있지만 `valid_mask` 에는 실제 측정이 아님을
기록한다" 를 요구한다. **AI 가 `valid_mask` 를 채우려면 언제 끊겼는지가 있어야 한다.**

```json
{
  "sensors": {
    "lidar3d-1": {
      "packets": 35401,
      "bytes": 45182976,
      "first_ns": 1788931172345678900,
      "last_ns": 1788931220987654300,
      "measured_hz": 4.98,
      "gaps": [{"from_ns": 1788931190000000000, "to_ns": 1788931191400000000, "ms": 1400}]
    }
  },
  "gap_threshold_ms": {"lidar3d-1": 600, "camera-4": 300, "gps-2": 300, "imu-3": 150},
  "errors": []
}
```

- 한 패킷도 못 받은 센서는 **파일을 만들지 않되 요약에는 줄을 남긴다.** 줄이
  없으면 왜 없는지 알 길이 없다. 포트 바인드에 실패한 센서도 마찬가지다.
- `gaps` 는 주기의 3배를 넘긴 구간만 적는다. 임계값을 같이 적어 사후에 기준을
  알 수 있게 한다.

### 송신하는 센서는 MORAI 가 만든 것뿐이다

**시작 전에 MORAI 센서 편집 화면에서 `sensor_revise.json` 을 한 번 불러와야 한다.**
이것을 안 하면 run 은 GT 만 남는다.

그 뒤로는 `Simulation/Start` 가 Ego 를 만들 때마다 센서를 함께 만들어 준다.
**sensor id 가 출처를 말해 준다** (2026-09-16 실측).

| 만든 주체 | sensor id | UDP |
|---|---|---|
| MORAI 센서 구성 (GUI 로 불러온 것) | **4 · 1 · 2 · 3 · 5** (= 파일의 `m_SensorUniqueID`) | **나온다** |
| `AddSensor` | 0 · 1 · 2 · 3 · 4 (순번) | **0 패킷** |

`AddSensor` 요청에는 id 필드가 없다 — `vehicle_id` · `sensor_type` · `transform`
뿐이라 포트도 해상도도 넣을 수 없다. 그런데 `GetSensorInfos` 에는 나타나므로
**"붙었다" 로 잘못 읽힌다.** 그래서 운용 경로에서는 부르지 않는다
(`sim/world.py:attach_sensors` 는 진단 전용으로만 남겼다).

`Sensor/LoadSensorFile` 도 쓰지 않는다. `STATUS_CODE_SUCCESS` 를 돌려주면서
**센서를 지운 적이 있고**(5개 → 0개), 같은 절차를 반복했을 때 결과가 갈렸다.

그래서 `runner._ensure_simulation` 은 **센서가 모자란 것도 새로 시작할 사유로**
본다. 센서가 멀쩡하면 지금처럼 맵 로드를 건너뛰어 빠르고, 사라졌을 때만 한 번
느리다. 그래도 안 생기면 관리 페이지 로그에 "MORAI 센서 편집 화면에서 불러올 것"
이라고 남기고 주행은 보낸다 — GT 만 있는 run 도 Oracle 실험에는 쓸모가 있다.

> 이 규칙이 없던 동안 **센서가 사라진 채 54초를 달리고 GT 만 남긴 run** 이 여러 개
> 나왔다. 당시 `capture_summary.json` 은 "4개 포트 바인드 성공 · 0 패킷 · 오류
> 없음" 이라 원인이 어디에도 없었다.

### WSL 에서는 캡처만 Windows 프로세스로 돈다

MORAI 센서의 `destinationIP` 는 `127.0.0.1` 이다. 개발 환경은 한 PC 안에서
갈리는데(MORAI 는 Windows, ROS 2 노드는 WSL2), `.wslconfig` 가 **NAT 모드**라
**Windows 의 `127.0.0.1` 은 WSL 에 닿지 않는다.**

실측 (2026-09-16) — Windows 에서 같은 포트로 40발을 쏘고 WSL 에서 받아 봤다.

| 목적지 | WSL 수신 |
|---|---:|
| `127.0.0.1` (MORAI 설정값) | **0 / 20** |
| `172.20.144.241` (WSL eth0) | 20 / 20 |

gRPC 는 나가는 방향이라 게이트웨이로 우회되지만(`sim/client.py:default_targets`),
센서는 들어오는 방향이라 그 우회가 통하지 않는다. `collect_suspect.py` 로 받던
시절에는 PowerShell 에서 돌려 **Windows 프로세스**였기 때문에 문제가 없었다.

그래서 `runner._capture_host` 가 WSL 을 감지하면 캡처를 Windows python 으로
띄우고 `--out` 을 `wslpath -w` 로 바꾼다. 레포가 `/mnt/c` 에 있어 두 쪽이 같은
run 디렉터리를 본다. 캡처는 표준 라이브러리만 쓰므로 그대로 돈다.

WSL 에서 잰 A/B — 같은 조건에서 Windows 프로세스로 127.0.0.1 에 120발을 쐈다.

| 캡처를 어디서 | 수신 |
|---|---:|
| Windows (지금) | **120 / 120** |
| WSL (예전) | 0 / 120 |

Windows python 을 못 찾거나 경로를 못 바꾸면 WSL 로 떨어지되 **로그에 이유를
남긴다.** 조용히 빈 데이터를 만들지 않기 위해서다. 경로는 `EAGLEEYE_WIN_PYTHON`
으로 지정할 수 있다.

**PC-B 가 진짜 Ubuntu 인 3대 배치로 가면 이 분기는 쓰이지 않는다.** 그때는
`destinationIP` 가 그 PC 의 주소라 문제 자체가 없다.

### 캡처는 stdin 을 닫아서 세운다 — `terminate()` 가 아니다

**윈도우에서 `Popen.terminate()` 는 `TerminateProcess` 라 파이썬 시그널 핸들러가
아예 돌지 않는다.** 그러면 캡처가 이 요약을 쓰지 못한 채 죽고, 누락 구간을
모르는 데이터가 남는다 — AI 가 `valid_mask` 를 채울 수 없으니 그 run 은 못 쓴다.

그래서 시나리오 노드는 캡처의 stdin 을 쥐고 있다가 닫는 것으로 정지 신호를
준다. 이 경로는 두 OS 가 같고, 부모가 갑자기 죽었을 때도 같은 방식으로 동작한다
— 고아 캡처가 포트를 물고 있으면 **다음 run 이 조용히 0 패킷이 된다.**

### 캡처가 준비되기 전에 주행을 시작하지 않는다

캡처는 포트를 전부 연 뒤 `READY ["camera-4", ...]` 한 줄을 stdout 으로 낸다.
시나리오 노드는 그 줄을 보고 주행을 시작한다. UDP 는 받는 쪽이 없으면 조용히
버려지므로, 기다리지 않으면 **주행 첫머리가 비는 형태로 나타난다.**

## `manifest.json`

명세 §7.3 필드를 따른다. **manifest 가 없는 산출물은 학습에 쓰지 않는다** (SIM-20).

```json
{
  "run_id": "20260916-143329-scenario",
  "scenario_id": "SC-03", "seed": 20260930, "severity": "MEDIUM",
  "map": "R_KR_PG_KIAPI", "lighting": "day", "duration_s": 62.3,
  "sim_build": "26.R1.H3", "git_sha": "1ef1bdb",
  "params": { "zones": [], "patrol": {}, "suspect": {}, "environment": {} },
  "result": "ok",
  "artifacts": [
    { "path": "target_gt/gt.csv", "bytes": 412883, "sha256": "..." }
  ]
}
```

`seed` 는 **실제로 무언가를 흔들어야 한다.** 대량 수집에서는 흔든다 — 유형별
변동 요소(위치·거리·속도·간격·날씨·시간대)를 `seed` 에서 뽑는다
(`runtime/factors.py`). 주입의 **크기·지속·반복 간격**도 요소라 변동으로 두면
run 마다 `seed` 에서 뽑힌다 (2026-09-21). 수동 실행 한 번에서는 여전히 저장만
되고 주입 판정이 결정론적이다 — 한 run 안에서 펄스마다 흔드는 jitter 는 아직
없다 (G-d).

## 대량 수집 산출물

배치로 모은 run 은 **배치 디렉터리 아래**에 쌓이고, 같은 곳에 색인이 남는다.

```
ros2/runs/20260917-143012-batch-lane_relative/
├── batch.json                        이 배치가 무엇을 모았는가
├── 20260917-143015-scenario/         run 1 — 배치가 아닌 run 과 배치가 같다
├── 20260917-143128-scenario/         run 2
└── ...
```

run 디렉터리의 내부 배치는 수동 실행과 **완전히 같다.** AI 파트가 run 하나를
복사해 쓰는 흐름(위 G-a 실측)이 그대로 성립한다.

### 주변 트래픽은 `intent.npcs` 에 남는다

`npc_count` 를 건 배치는 run 마다 **건 대수와 실제로 선 대수**를 나란히 남긴다.
맵에 옆 차선이 없거나 길이 run 보다 먼저 끝나면 그만큼 덜 선다.

| 키 | 뜻 |
|---|---|
| `requested` | 화면에서 건 대수 |
| `placed` | 실제로 놓은 대수 |
| `speed_base_kmh` | 트래픽의 **기준** 속도. 자리별 배수는 여기에 곱한다 |
| `speed_base_from` | 그 기준이 어디서 왔는가. `NPC_SPEED`(요소로 걸었다) · `SUSPECT`(그 run 의 SUSPECT 목표를 따라갔다) |
| `slots` | 놓은 자리마다 `slot` · `link` · `start` · `speed_kmh` · `corridor_m` |
| `skipped` | 못 놓은 자리마다 `slot` · `why` (`no_lane` · `off_route` · `too_close` · `no_road` · `short_road`) |

`corridor_m` 은 그 NPC 가 밟을 길의 길이다. **run 경로보다 길어야 한다** — 짧으면
주행 중에 도착해 사라지므로, 그런 자리는 애초에 `short_road` 로 건너뛴다.

### `meta.json` 에 붙는 두 블록

| 블록 | 내용 |
|---|---|
| `batch` | `id` · `kind` · `index`/`count` · `seed` · **`run_seed`** · `factors` · `picked` |
| `intent` | **무엇을 모으려 한 run 인지** — 유형, 차선 방향과 실측 차선 간격, 회전 방향과 각도, 기준 링크, 경로 길이 |
| `intent.lane_offset_m` | 기준 경로에 대한 **부호 있는** 횡편차 [m]. 좌측 양수. 라벨(`lane_side`)이 맞는지의 근거다 |
| `intent.road_shape` · `bend_max_deg` | 옆 차선 주행에서 **곧은 길만 골랐는가**(`STRAIGHT_ONLY` · `ANY`)와 **실제로 달린 경로**의 최대 굴곡 [도]. 후보 값이 아니라 달린 경로에서 다시 잰다 — 연장이 커브를 물고 와도 후보 값은 곧았다고만 말한다 (직선 주행이 같은 까닭으로 남긴다 · S15P21A205-202) |
| `intent.base_link` | 회전 run 에서는 **꺾이는 교차로 연결로**의 링크 id 다 (`link_type` 1). 그 run 이 교차로를 지났다는 근거다 — 링크 안의 커브를 회전으로 모았던 일이 있다 (`README.md` 「회전은 교차로다」) |
| `intent.lane_change_side` · `change_start_s` · `change_length_m` | 차선 변경 run 에서 **어느 쪽으로 · SUSPECT 경로 몇 m 지점부터 · 몇 m 에 걸쳐** 바꿨는가. 전이 거리는 목표 속도 × 4초다 (`runtime/kinds.py:LaneChange`) |
| `intent.target_lane_rel` · `into_patrol_lane` | 도착 차선이 PATROL 기준 몇 칸 옆인가 (좌측 양수). 0 이면 SUSPECT 가 **PATROL 차선으로 끼어든** run 이다 |
| `intent.approach_m` · `exit_m` | 회전 전 직선 진입 길이와 회전 후 진출 길이 [m] |
| `intent.gap_m` · `gap_requested_m` | 실제로 쓴 추적 간격과 뽑힌 값. 진입 직선이 짧으면 SUSPECT 가 교차로 안에서 출발하므로 간격을 줄인다. 줄이지 않았으면 `gap_requested_m` 은 `null` |
| `intent.drive_requested_m` · `drive_reached_m` | 요청한 주행 거리와 **실제로 달린 거리** [m]. 위치 후보는 MGeo 링크 하나 안이라 요청보다 짧을 수 있고, 그때 길을 이어 늘린다 (`mgeo/shapes.py:extend_route`) |
| `intent.place_id` · `base_start_m` | 뽑힌 **출발점**. 링크 하나에서 100 m 마다 여러 개를 뽑으므로 (`shapes.CANDIDATE_START_STEP_M`) `base_link` 만으로는 두 run 을 구분할 수 없다. `place_id` 는 `<링크>@<링크 안 호길이>` 다 |
| `intent.drive_short_reason` | 요청을 못 채운 이유. 채웠으면 `null` — `no_road`(이어 붙일 길이 없다) · `kind_breaks`(옆 차선이 끊기거나 길이 휜다) · `no_route`(그 목적지까지 경로가 없다). **실제 길이만 남기면 “1000 m 를 걸었는데 왜 132 m 인가” 를 기록만 보고 알 수 없다** |
| `suspect_route` | SUSPECT 가 다른 경로를 탔을 때만. 차선 방향 · 링크 목록 · 길이 |
| `suspect_route.lane_change` | 차선 변경 run 에서만. 바꾼 쪽 · 시작 호길이 · 전이 길이 · 실측 횡편차 · 오간 링크. **`sus_cte` 가 그 구간에서 왜 움직였는지**를 이 블록 없이는 기록만 보고 알 수 없다 |

`run_seed` 는 `"<seed>:<번호>"` 다. 이 문자열만 있으면 **그 run 하나를 단독으로
재현**할 수 있다 — 배치 난수원을 순서대로 쓰면 3번째 run 을 다시 뽑기 위해 앞의
두 번을 같은 순서로 다시 뽑아야 한다.

> **라벨과 실측을 같이 남기는 것이 실제로 결함을 잡았다.** 2026-09-17 배치에서
> `lane_side: RIGHT_1` 로 적힌 run 3개가 실제로는 좌측 차선을 달렸다 (MGeo 의
> 좌/우 플래그가 기하와 어긋난 구간 — `README.md` 참고). `sus_lane_offset` 열의
> **부호**가 그것을 드러냈다. 라벨만 남겼다면 틀린 라벨로 학습에 들어갔을 것이다.

> **`intent` 는 라벨이 아니다.** 명세 §3.10-(4) 대로 라벨은 실측에서 재계산한다
> (`stage` 열 · `events.jsonl`). `intent` 는 "무엇을 시켰는가" 이고, 둘의 차이가
> 곧 생성기가 의도한 것과 실제로 일어난 것의 차이다. 예를 들어 우회전을 모으려
> 했는데 `stage` 에 `RIGHT_TURN` 이 안 나온 run 은 버릴 대상이 아니라 **봐야 할
> 대상**이다.

### `batch.json`

```json
{
  "batch_id": "20260917-143012-batch-lane_relative",
  "status": "DONE", "kind": "LANE_RELATIVE", "kind_label": "서로 다른 차선 주행",
  "map": "R_KR_PG_KIAPI", "count": 100, "seed": 20260930,
  "factors": { "lane_side": {"mode": "fixed", "value": "RIGHT_1"},
               "suspect_kmh": {"mode": "vary", "range": [30.0, 50.0]} },
  "capture": false, "ok": 97, "failed": 3,
  "runs": [
    { "index": 1, "seed": "20260930:0", "result": "ok",
      "run_dir": "20260917-143015-scenario", "samples": 1862, "seconds": 64.2,
      "intent": { "kind": "LANE_RELATIVE", "lane_side": "RIGHT_1",
                  "lane_gap_m": [3.84, 3.82, 3.87], "base_link": "A219AR140164",
                  "drive_requested_m": 1000.0, "drive_reached_m": 1002.3,
                  "drive_short_reason": null } },
    { "index": 2, "seed": "20260930:1", "result": "fail",
      "reason": "경로 이탈 — 차가 경로를 8 m 넘게 벗어났다" }
  ]
}
```

**이 파일이 없으면 100개 run 을 사람이 `meta.json` 을 하나씩 열어 분류해야 한다.**
run 하나가 끝날 때마다 다시 쓰므로 배치가 중간에 죽어도 그때까지의 결과가 남는다.

실패한 run 의 디렉터리도 **지우지 않는다.** 부분 기록이 진단에 쓸모가 있고,
`batch.json` 이 그 run 을 `fail` 로 표시하므로 학습에 섞이지 않는다.

## 시각 정렬

세 시계가 같다. 별도 동기화 없이 붙일 수 있다.

```
gt.csv 의 t_sim_us × 1000  ==  .bin 머리의 host_epoch_ns
```

`.bin` 은 패킷을 이어 붙인 것이고 패킷마다 12바이트 머리가 붙는다.

```
반복: <uint32 LE payload_len><uint64 LE host_epoch_ns><payload ...payload_len 바이트>
```

payload 는 해석하지 않은 원본이다. **이 형식을 유지해야 하는 이유**는 호환 때문만이
아니다. `ai/README.md` 가 "저장 데이터 Replay 와 실시간 입력이 같은 피처 계산 코드를
사용한다" 를 요구하므로, 저장본이 실시간 스트림과 같은 모양으로 재생돼야 한다.

`t_sim_us` 를 매 틱 `GetTimestamp` 로 받으면 30 Hz 제어 루프에 gRPC 왕복이 하나 더
얹힌다. **1초마다 재동기하고 그 사이는 monotonic 으로 외삽한다.** 정합은 아래
게이트로 실측 확인한다.

## 검증

`PREPROCESSING_INTERFACE.md` 「최소 확인 항목」을 그대로 쓴다.

- 위치·방향 MAE 와 최대 오차
- 유효 관측률과 미검출 구간
- GT 와 센서 timestamp 차이
- `tracking_id` 변경 횟수
- 차로 매칭 성공률

출력은 같은 문서가 지정한 대로 **비교 CSV 와 시간에 따른 GT·센서값 그래프**다.
"비교 CSV 와 그래프를 함께 제공하면 피처 계산 오류와 전처리 오류를 구분하기 쉽다."

### 통과 게이트

| | 내용 |
|---|---|
| G-a | `gt.csv` 가 `prepare_preprocessed_sample_data.py` 를 KeyError 없이 통과 | **통과** (2026-09-16) |
| G-b | `t_sim_us × 1000` 과 `.bin` 의 `host_epoch_ns` 시차 < 100 ms | **미확인** — 센서 캡처 0 패킷 |
| G-c | 캡처를 붙인 상태에서 최대 횡편차 < 1 m | **미확인** — 위와 같은 이유 |
| G-d | 같은 seed 두 번 → `events.jsonl` 의 `INJECT` 시퀀스 동일 | 예정 (run 안의 펄스 jitter 뒤). run 사이의 크기·간격은 seed 에서 뽑는다 — G-f |
| G-f | 같은 seed 두 번 → 배치가 뽑는 run 파라미터 시퀀스 동일 | **통과** — `test/test_batch.py` |
| G-g | 옆 차선 run 의 두 경로 횡간격이 차선 폭 ±1.5 m | **통과** (기하) · 주행 실측은 미확인 |
| G-e | 정상 행동 5종이 각각 한 번 이상 `stage` 에 나타난 run 확보 | 예정 (라벨 구현 뒤) |

### G-a 실측 (run `20260916-121159`, 54.3초 · 1,608행)

run 디렉터리를 `ai/feature/sample_data/` 로 **복사만** 하면 AI 스크립트가 그대로
돌았다. 이름을 바꾸거나 변환하는 단계가 없었다.

| 항목 | 값 |
|---|---|
| 전처리 관측값 | 1,608 / 1,608 `valid` |
| `lane_id` 매칭 | 100 % |
| `confidence: HIGH` | 95.5 % |
| 7피처 전부 유효 | 93.3 % (나머지는 `LOW_CONFIDENCE`) |

시계도 같이 쟀다 — `t` 경과 54.268 s 대 `t_sim_us` 경과 54.271 s 로 **54초에
3.4 ms** 다. 1초마다 재동기하고 사이를 외삽하는 방식으로 충분하다.

주입과 실측도 이어졌다. `INJECT HARD_BRAKE` 를 27.6 s 에 쏘자 실측 `HARD_BRAKE`
가 27.8~28.4 s 에 11건 났다 — 펄스 지속 0.8 s 와 맞는다.

## 아직 정하지 못한 것

| # | 항목 | 정할 사람 |
|---|---|---|
| 1 | **카메라 파일 위치.** 현재 AI 어댑터는 LiDAR 만 읽지만 `ai/README.md` 의 입력 센서에는 Camera 가 있다. `target_measurements/camera-4.bin` 을 제안한다 | AI 파트 |
| 2 | **학습 GPU 서버 접근 경로.** [20-확인필요항목](../../../docs/spec/20-확인필요항목.md) #10 미확정. 전송은 `sink` 추상 뒤에 두고 `LocalSink` 로 먼저 관통시킨다 | AI A / 시뮬 C |

시나리오 노드는 `gt.csv` 와 센서 원본과 라벨을 낸다. 현재 모델 입력은
`ai/configs/pipelines/active_model.yaml`의 `[25,7]`이며, 변환은 AI 단계에서 수행한다.

## 관련

- [`eagleeye_scenario/README.md`](../README.md) — 시나리오 운용, gRPC 실측 규약
- [`docs/데이터수집-사용법.md`](../../../docs/데이터수집-사용법.md) — `collect_suspect.py` 산출물. 이 문서의 스키마 원본
- [`docs/spec/17-테스트계획.md`](../../../docs/spec/17-테스트계획.md) §7.3 — 배치 실행기와 manifest
- [`docs/spec/10-NPC시나리오.md`](../../../docs/spec/10-NPC시나리오.md) §3.10-(4) — 라벨은 실측에서 재계산한다
