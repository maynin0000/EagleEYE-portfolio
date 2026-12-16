# 시나리오 스크립트

| 스크립트 | 하는 일 |
|---|---|
| [`follow_drunk.py`](#follow_drunkpy-실행-옵션) | Ego 2대 추종 — 이상주행 차량 + 순찰차. 시드 고정 음주 거동 모델 |
| [`collect_suspect.py`](#collect_suspectpy--patrol-관점-suspect-데이터-수집-s15p21a205-47) | PATROL 관점 SUSPECT 데이터 수집. 차선변경 + 좌회전, GT 5 Hz |
| [`disturb_lab.py`](#disturb_labpy--이상주행-주입-실험실) | Ego 1대를 차선 유지 주행시키고 웹 UI 에서 외란·고장을 쏴 본다 |
| [`camera_to_video.py`](#camera_to_videopy--카메라-덤프를-영상으로) | 캡처한 카메라 UDP 덤프 → MJPEG/AVI · JPEG 프레임 · MP4 |
| [`mgeo_path.py`](#mgeo_pathpy--mgeo-링크-기하로-주행-기준선-만들기) | MGeo 링크 좌표 → 주행 기준선 생성·미리보기 (모듈 겸 CLI) |
| [`rosbridge_capture.py`](#radar-는-rosrosbridge-로-받는다----rosbridge-port) | MORAI 의 ROS(rosbridge) 출력 수집 — **RADAR 는 이 경로로만 온다** (모듈 겸 CLI) |
| [`simlib.py`](#simlibpy--공유-계층) | 시나리오가 공유하는 gRPC 계층 |
| [`probe_control.py`](#probe_controlpy--지령이-안-먹을-때) | `ControlVehicle` 이 먹히는 조건 찾기 |
| [`probe_udp_traj.py`](#probe_udp_trajpy--udp-궤적-추종을-grpc-와-병행할-수-있는지) | UDP 궤적 추종을 gRPC 와 병행할 수 있는지 |
| [`probe_sensor_egress.py`](#probe_sensor_egresspy--센서-원본이-어떤-경로로-나오는지) | 카메라·LiDAR·RADAR 원본이 어떤 경로로 나오는지 |

---

# `follow_drunk.py` 실행 옵션

Ego 2대 추종 시나리오. **`.py` 하나만 실행하면** 연결 확인 → 시뮬 시작 → 차량 2대 스폰 →
센서 부착 → 주행 → 정리까지 끝난다. Ctrl+C 로 끊어도 스폰한 차량과 시뮬레이션은 되돌린다.

- **Ego-0** (순찰차) — Ego-1 을 목표 간격으로 추종한다. 카메라를 붙인다.
- **Ego-1** (이상주행 차량) — 시드 고정 음주 거동 모델로 사행·급감속을 재현한다.

```powershell
cd C:\Users\SSAFY\workspace\S15P21A205\tools\morai-grpc-tester
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --target 127.0.0.1:7789
```

옵션은 총 41개다. `--help` 로도 볼 수 있다.

```powershell
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --help
```

---

## 1. 접속 대상

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--target` | `127.0.0.1:7789` | 시뮬레이터 gRPC 주소. 다른 노트북이면 `192.168.0.10:7789` |
| `--map` | `R_KR_PR_Sangam_NoBuildings` | 맵 이름. 목록에 없으면 경고만 하고 그대로 시도한다 |
| `--model` | (비움) | 차량 모델. 비우면 `GetAvailableObject` 목록의 첫 번째를 쓴다 |
| `--client-key` | `eagleeye` | 이 스크립트가 만든 액터를 구분하는 키 |

> **`--client-key` 를 팀원과 다르게 잡아라.** 정리 단계의 `DestroyAllActors` 는 이 키로
> 만든 액터만 지운다. 같은 시뮬레이터를 둘이 쓸 때 키가 겹치면 상대 차량까지 지운다.

## 2. 차량 ID 와 스폰 위치

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--ego0` | `0` | 순찰차 ID |
| `--ego1` | `1` | 이상주행 차량 ID |
| `--ego0-pos` | `582.78,-69.90,2.04` | 순찰차 스폰 위치 `X,Y,Z` (m). 비우면 맵 기본 시작점 |
| `--ego0-rot` | `-0.277,-0.168,148.430` | 순찰차 스폰 자세 `ROLL,PITCH,YAW` (deg) |

`--ego0-pos` / `--ego0-rot` 는 괄호와 공백을 그대로 받는다. 시뮬레이터 화면의 값을
복사해 붙여도 된다.

```powershell
--ego0-pos "(582.78, -69.90, 2.04)"     # 이렇게 써도 된다
--ego0-pos ""                            # 맵 기본 시작점
```

**Ego-1 의 위치는 지정하지 않는다.** `GetAllActorsState` 로 읽은 Ego-0 의 **실측** 위치·
heading 을 기준으로 앞 `--spawn-gap` m 에 놓는다. 시뮬레이터가 스폰 차량을 링크에
스냅해 위치가 조금 보정돼도 두 차가 같은 방향으로 정렬된다.

`--spawn-gap` 을 생략하면 **`--gap` 값을 그대로 쓴다.** `--gap 25` 하나만 줘도 25 m
떨어져 스폰되고 25 m 를 유지한다. 시작 시점의 간격 오차가 0 이라 순찰차가 초반에
급가속하거나 급제동하지 않는다. 두 값을 다르게 두고 수렴 과정을 보고 싶을 때만
`--spawn-gap` 을 따로 준다.

```powershell
--gap 25                  # 25 m 에 스폰, 25 m 유지
--gap 25 --spawn-gap 60   # 60 m 에 스폰, 25 m 까지 좁히는 과정을 본다
```

> **`--ego1` 은 첫 실행에서 걸리기 쉬운 값이다.** 스폰한 차의 ID 가 `"1"` 이 아니면
> `Ego-1(id=1) 가 60초 안에 나타나지 않았다` 로 멈춘다. 테스터 UI 에서
> `Actor/GetAllActorsState` 를 눌러 실제 `actor_info.id.value` 를 확인해 넘길 것.

## 3. 주행

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--duration` | `120` s | 주행 시간 |
| `--rate` | `20` Hz | 제어 루프 주기. 초당 RPC 왕복 횟수를 정하는 값이다 |
| `--speed` | `40` km/h | Ego-1 목표 속도 |
| `--max-speed` | `80` km/h | Ego-0 속도 상한. 추종 중 폭주를 막는다 |
| `--gap` | `40` m | 유지할 목표 간격. `--spawn-gap` 을 생략하면 스폰 간격도 이 값 |
| `--spawn-gap` | `--gap` 과 동일 | Ego-1 을 Ego-0 앞 몇 m 에 스폰할지 |
| `--kp-gap` | `0.06` | **Ego-0** 간격 오차 → 속도 게인. 키우면 붙었다 떨어졌다 하는 진동이 커진다 |
| `--kp-lat` | `1.2` | **Ego-0** 횡편차 → 조향 게인 |
| `--kp-head` | `0.8` | **Ego-1** heading 오차 → 조향 게인 |
| `--kp-cte` | `0.10` | **Ego-1** 횡편차 오차 → 조향 게인 |
| `--long-cmd` | `throttle` | 종방향 지령 종류. **이 빌드에서 실제로 먹는 것은 `throttle` 뿐이다** |
| `--kp-speed` | `0.25` | 속도 오차(m/s) → throttle 비례 게인 |
| `--ki-speed` | `0.08` | 속도 오차 적분 게인 |
| `--control-mode` | `none` | `SetVehicleControlMode` 값. `none` 이면 호출하지 않는다 |

한 틱마다 `GetAllActorsState` 1회 + `ControlVehicle` 2회가 나가므로 `--rate 20` 이면
초당 60회 왕복이다. 유선 LAN 이 아니면 낮춰 잡는 편이 안전하다.

### Ego-0 추종 로직

목표 속도는 `Ego-1 속도 + kp_gap × (현재 간격 − 목표 간격)` 이다. 여기에 두 가지
보호를 건다.

- **선행차가 아직 못 나갔으면**(Ego-1 < 1 km/h, 간격 충분) 제동 대신 **타력주행**으로
  기다린다. 안 그러면 목표 0 → `brake` 가 계속 나가 브레이크등이 켜진 채로 두 대가
  같이 서 있게 된다.
- **조향은 5 km/h 미만에서 비례 감쇠**한다. 정지 상태에서 핸들만 최대로 꺾이는
  제자리 타각을 막는다.

종방향 모델로 확인한 결과, Ego-1 출발이 20초 늦어도 제동 지령은 한 번도 나가지 않고
간격은 40.1~40.3 m 로 수렴한다.

### 속도 지령은 왜 `throttle` 인가

`probe_control.py` 로 실측한 결과, **이 시뮬레이터 빌드는 `LONG_CMD_TYPE_SPEED` 와
`LONG_CMD_TYPE_ACCELERATION` 을 무시한다.** `THROTTLE` 만 먹는다.

```
움직임    53.1 km/h   mode=none  THROTTLE key=eagleeye     ← 유일하게 먹힌다
정지       0.0 km/h   mode=none  SPEED    key=eagleeye
정지       0.0 km/h   mode=none  ACCEL    key=eagleeye
```

그래서 스크립트가 **목표 속도 → throttle/brake 폐루프**(`SpeedLoop`, PI + 안티와인드업)를
직접 돌린다. 오차는 m/s 로 다루고, 지령이 포화된 동안에는 적분을 멈춘다. 목표가
0 이면 곧바로 `brake 1.0` 을 넣어 확실히 세운다.

종방향 차량 모델(a_max 3 m/s², 제동 6 m/s², 공기저항)로 검증한 기본 게인:

| kp / ki | 정착(±2%) | 오버슈트 | 정상상태오차 |
|---|---|---|---|
| **0.25 / 0.08** (기본) | 7.2 s | 0.00 km/h | 0.00 km/h |
| 0.40 / 0.15 | 6.7 s | 0.00 km/h | 0.00 km/h |
| 0.15 / 0.05 | 6.2 s | +0.67 km/h | 0.00 km/h |

변동 목표(40 ± 12 km/h)를 따라갈 때 추종오차는 평균 1.5 · 최대 2.5 km/h, 정지 요구
후 1.7 초에 멈춘다. 응답을 더 빠르게 하려면 `--kp-speed` 를 올리되, 간격 제어
(`--kp-gap`)와 겹쳐 진동하지 않는지 볼 것.

다른 빌드에서 `SPEED` 가 먹는다면 `--long-cmd speed` 로 시뮬레이터에 맡길 수 있다.

### 속도 단위 — `velocity` 는 km/h 다

MORAI 의 `ActorState.velocity` / `global_velocity` 는 **이미 km/h** 다. m/s 로 보고
3.6 을 곱하면 실제보다 3.6배 크게 읽히고, 속도 폐루프가 **목표의 1/3.6 에서 수렴**한다
— 40 km/h 를 지시했는데 화면에서는 11 km/h 로 달리는 증상이 이것이다.

주행 기록(`states.csv`)의 총이동거리 ÷ 총시간으로 검증했다. 실제 시뮬레이터 실행
14건 전부 비율 **3.59~3.61** 로 일치했다.

```
실제 10.31 km/h · 스크립트가 읽은 값 37.07 km/h · 비율 3.60
```

같은 방법으로 언제든 다시 확인할 수 있다. 기록에 위치와 속도가 함께 남으므로,
비율이 1.0 에서 벗어나면 단위 규약이 바뀐 것이다.

### `--control-mode` 를 건드리지 않는 이유

**`VEHICLE_CONTROL_AUTO_MODE` 는 MORAI 내장 자율주행이다.** 그 모드를 켜면 차가 스스로
차로를 따라가고 **우리가 보낸 `ControlVehicle` 은 무시된다.** 순찰차가 이상주행 차량을
전혀 추종하지 않는 증상이 정확히 이것이다. 그래서 기본값은 모드를 아예 건드리지 않는
`none` 이고, 두 대 모두 `ControlVehicle` 로만 움직인다.

다른 값을 시험해 볼 수 있게 옵션으로는 열어 두었다.

| 값 | 뜻 |
|---|---|
| `none` (기본) | 호출하지 않음. 외부 지령이 그대로 먹는다 |
| `VEHICLE_CONTROL_AUTO_MODE` | MORAI 내장 자율주행 — **외부 지령 무시** |
| `VEHICLE_CONTROL_AUTO_MODE_LATERAL` | 횡방향만 외부, 속도는 시뮬레이터 |
| `VEHICLE_CONTROL_AUTO_MODE_LONGITUDINAL` | 종방향만 외부, 조향은 시뮬레이터 |
| `VEHICLE_CONTROL_CRUISE_MODE` · `KEYBOARD` · `SYNCHRONOUS_MODE` | 각각 크루즈 / 키보드 / Tick 동기 |

## 4. 이상주행 거동

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--severity` | `2` | `0`~`3`. **`0` 은 정상 주행**이라 오탐 검증에 그대로 쓴다 |
| `--seed` | `20260930` | 거동 난수 시드. **같은 시드 = 같은 궤적** |
| `--suspect-drive` | `ctrl` | Ego-1 을 누가 모는가 (아래) |
| `--suspect-heading` | (스폰 heading) | Ego-1 기준선 방향(deg) |
| `--suspect-npc` | 꺼짐 | Ego-1 을 Ego 가 아닌 **NPC** 로 스폰 |
| `--route-links` | `40` | Ego-1 에 깔아 줄 주행 경로 링크 수 (`cruise`·`auto` 일 때만) |
| `--drive-timeout` | `15` s | Ego-1 이 출발하는지 지켜보는 시간 (`auto` 일 때만) |

### `--severity` 별 실측값

180초 주행 기준. 사행 주기는 8~9초이며 포화 구간이 없다.

| severity | 최대 횡편차 | rms | 급감속 | 용도 |
|---|---|---|---|---|
| `0` | 0.14 m | 0.05 m | 없음 | 정상 주행. SC-01 오탐 검증, SC-04 정체 구간 |
| `1` | 0.41 m | 0.15 m | 0.03 회/s | 경미. SC-02 일시적 차선 접촉 |
| `2` | 0.68 m | 0.25 m | 0.06 회/s | 중간. SC-03 기본값 |
| `3` | 1.20 m | 0.41 m | 0.09 회/s | 심각. 확실히 탐지돼야 하는 등급 |

정상과 이상이 **같은 생성기에서 파라미터만 다르게** 나온다. 거동 모델은
`반응 지연 + 과보정 + 저주파 드리프트` 이며 사인파가 아니다.

### `--suspect-drive` — Ego-1 을 누가 모는가

| 값 | 동작 |
|---|---|
| `ctrl` (기본) | **스크립트가 직접 조종.** `ControlVehicle` 로 목표 속도 + 조향각을 준다 |
| `auto` | 크루즈로 굴려 보고 `--drive-timeout` 안에 안 움직이면 `ctrl` 로 폴백 |
| `cruise` | 시뮬레이터에 맡긴다. 폴백하지 않으므로 왜 안 되는지 볼 때 쓴다 |

**`ctrl` — 기준선 추종 (기본)**

지도 기하(MGeo)는 압축 파일 덩어리라 링크 좌표를 쓸 수 없다. 그래서 스폰 지점과
그때의 heading 으로 **직선 기준선**을 깔고, 그 위에서 거동 모델이 만든 횡편차를 추종한다.

```
steer = kp_head · (heading 오차) + kp_cte · (목표 횡편차 − 실제 횡편차)
```

거동 모델의 출력이 곧 차로 중심 대비 편차이므로 의미가 그대로 유지된다. 대신
**곡선 구간에서는 기준선이 도로를 벗어난다.** 직선 구간에서 시작하거나
`--suspect-heading` 으로 방향을 잡아 줄 것.

**`cruise` / `auto` — 시뮬레이터 주행**

크루즈는 따라갈 경로가 있어야 움직이고, 스폰한 Ego 는 기어·물리·AI 가 켜져 있다는
보장이 없다. 그래서 이 순서를 밟는다.

1. `GetAllActorsState` 로 Ego-1 의 현재 링크 확인
2. `Map/GetNeighborLink(TO)` 를 `--route-links` 번 따라가며 경로를 만들어 `SetVehicleRoute`
3. `SetPause(false)` · `SetPhysics(true)` · `SetAI(true)` · `SetVehicleGear(D)`
4. `SetVehicleEgoCruise(CONSTANT)`
5. **`--drive-timeout` 동안 실제로 속도가 붙는지 확인**

횡방향은 `SetVehiclePathOffset(FIX)` 로 10 Hz 마다 지령한다. 곡선에서도 도로를 벗어나지
않는 것이 장점이지만, 시뮬레이터가 실제로 몰아 주어야만 성립한다.

그래도 안 움직이면 **`--suspect-npc`** 를 쓴다. `SpawnVehicle` 의 `multi_ego` 를 `false` 로
바꿔 시뮬레이터가 모는 NPC 로 띄운다. 대신 외부 `ControlVehicle` 이 안 먹으므로
`--suspect-drive ctrl` 과 같이 쓰면 안 된다.

## 5. 환경 · 동작 방식 (플래그)

| 옵션 | 설명 |
|---|---|
| `--night` | 야간 조건으로 설정 (`Environment/SetTime`) |
| `--no-camera` | Ego-0 카메라 부착 생략 |
| `--grpc-network` | 두 차량 네트워크에 gRPC 를 등록한다. **보통 필요 없다** — 실측상 등록 없이도 `ControlVehicle` 이 먹었고, 이 호출은 차량에 걸린 ROS 프로토콜 등록을 통째로 덮어쓴다 |
| `--no-verify` | 주행 전 `ControlVehicle` 반응 확인을 건너뛴다 |
| `--verify-timeout` | 반응을 지켜보는 시간(초). 기본 `8` |
| `--no-start` | `Simulation/Start` 를 건너뛰고 **이미 실행 중인 시뮬에 붙는다** |
| `--keep` | 끝나도 차량·시뮬을 지우지 않는다 |
| `--no-log` | 주행 기록을 남기지 않는다 |

`--no-start` 는 맵을 미리 로드해 뒀을 때 가장 빠르다. 이 경우 정리 단계에서 차량만
지우고 시뮬레이션은 끄지 않는다. `--keep` 은 결과를 화면에서 계속 보고 싶을 때 쓴다.

## 6. 기록

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--out` | `runs/<시각>` | 기록 디렉터리 |

두 파일이 생긴다.

| 파일 | 내용 |
|---|---|
| `states.csv` | 매 틱의 두 차량 위치·속도, 간격, **지령한** 횡편차(`offset_cmd_m`)와 **실측** 횡편차(`cte_m`) |
| `events.jsonl` | `HARD_BRAKE` · `HARD_ACCEL` · `SWERVE` — **실측** 가속도·요레이트에서 재계산 |

```jsonl
{"t": 12.4, "event": "SWERVE", "yaw_rate": 0.412}
{"t": 15.1, "event": "HARD_BRAKE", "accel_x": -3.7}
```

라벨을 명령값이 아니라 실측에서 재계산하는 것은 §3.10-(4) 때문이다. `states.csv` 의
`offset_cmd_m`(의도)과 실제 궤적의 차이가 그대로 **추종 오차의 정량 지표**가 되므로
게이트 G-E 자료로 쓸 수 있다. `runs/` 는 리포지토리 `.gitignore` 에 들어 있다.

## 7. 타임아웃

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--timeout` | `30` s | 일반 RPC 타임아웃 |
| `--connect-timeout` | `180` s | 시뮬레이터가 gRPC 에 응답하기 시작할 때까지 |
| `--start-timeout` | `600` s | 맵 로딩과 Ego-0 등장까지 |

시뮬레이터 부팅과 맵 로딩은 느리다. 스크립트는 그 구간에서 `DEADLINE_EXCEEDED` 를
실패로 보지 않고 **차량이 실제로 뜨는지**로 판정하며, 남은 대기 시간을 화면에 표시한다.

```
[2] 시뮬레이션 시작 — Ego-0(순찰차) 생성  [R_KR_PR_Sangam_NoBuildings]
    스폰 위치 (582.78, -69.90, 2.04)  자세 roll -0.277° pitch -0.168° yaw 148.430°
    맵 로딩은 오래 걸린다. 최대 600초까지 기다린다.
    ! Start 응답이 늦다. 로딩이 진행 중일 수 있으니 차량 등장 여부로 판정한다
    Ego-0 등장 대기… 47s / 600s
```

---

## 자주 쓰는 조합

```powershell
# 기본 — 상암 맵, severity 2, 2분
.\.venv\Scripts\python.exe scenarios\follow_drunk.py

# 시연 — 야간, 심각 등급, 3분
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --severity 3 --night --duration 180

# 오탐 검증 — 정상 주행 (SC-01 / SC-04)
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --severity 0

# 짧게 눈으로만 확인, 차량 남겨 두기
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --duration 30 --keep --no-log

# 시뮬을 미리 켜 뒀을 때 (로딩 대기 없음)
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --no-start

# 바짝 붙어 추종 — 간격 20 m, 25 Hz
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --gap 20 --rate 25

# 다른 노트북의 시뮬레이터
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --target 192.168.0.10:7789

# 다른 지점에서 시작
.\.venv\Scripts\python.exe scenarios\follow_drunk.py --ego0-pos "310.5,-88.2,1.8" --ego0-rot "0,0,270"
```

**데이터셋 배치 생성** — 시드만 바꾸면 거동은 다르지만 통계적 성질은 같은 궤적이 나온다.

```powershell
foreach ($sev in 0,1,2,3) {
  foreach ($seed in 1001,1002,1003) {
    .\.venv\Scripts\python.exe scenarios\follow_drunk.py `
      --severity $sev --seed $seed --duration 90 --night `
      --out "runs\sev$sev-seed$seed"
  }
}
```

---

## 실행 순서와 보내는 메시지

| 단계 | RPC |
|---|---|
| 1 | `GetSimulatorVersion` → `GetAvailableMaps` → `GetAvailableObject` |
| 2 | `Simulation/Start` — 맵 로드 + Ego-0 생성 (`--no-start` 면 생략) |
| 3 | `GetAllActorsState` 로 Ego-0 실측 위치 확보 → `SpawnVehicle(multi_ego:true)` |
| 4 | `SetVehicleGear(D)` ×2 (`--control-mode` 가 `none` 이 아니면 `SetVehicleControlMode` 도) |
| 5 | `AddSensor(CAMERA)` → `GetSensorInfos` (`--no-camera` 면 생략) |
| 6 | `Environment/SetTime` (`--night` 일 때) |
| 7 | `ctrl` 이면 기준선 설정만. `cruise`·`auto` 면 `GetNeighborLink` ×N → `SetVehicleRoute` → `SetPause`·`SetPhysics`·`SetAI` → `SetVehicleEgoCruise` → 출발 확인 |
| 8 | **주행 루프** — `GetAllActorsState` → **Ego-1 `ControlVehicle`** · 확률적 `SetVehicleDisturbance` → **Ego-0 `ControlVehicle`** |
| 9 | `DestroyAllActors(client_key)` → `Simulation/Stop` (`--keep` 면 생략) |

## 막혔을 때

| 증상 | 원인과 조치 |
|---|---|
| `채널을 열 수 없다` / 응답 없음 | 시뮬레이터 미실행, 주소 오타, 방화벽. PC-A 에서 인바운드 TCP 7789 허용 |
| `Ego-0(id=0) 가 … 나타나지 않았다` | 맵 로딩이 더 걸린다 → `--start-timeout` 을 늘린다. 화면에서 로딩 상태 확인 |
| `Ego-1(id=1) 가 … 나타나지 않았다` | 실제 ID 가 다르다 → `GetAllActorsState` 로 확인 후 `--ego1 <id>` |
| 스폰 위치 경고가 뜬다 | `rotation.z` 의 heading 규약이 다를 수 있다. 화면에서 Ego-1 이 앞에 생겼는지 확인 |
| **순찰차가 이상주행 차량을 안 따라간다** | `--control-mode` 로 `AUTO_MODE` 를 걸면 내장 자율주행이 외부 지령을 무시한다. 기본값 `none` 으로 둘 것 |
| **두 대 모두 출발하지 않는다** (키보드로는 움직임) | 종방향 지령 종류가 안 맞는 것이다. 기본 `--long-cmd throttle` 로 둘 것. 그래도 안 되면 `probe_control.py` |
| **PATROL 의 브레이크등이 계속 켜져 있다** | Ego-0 의 목표 속도는 **Ego-1 의 속도**에서 나온다. Ego-1 이 0 이면 목표도 0 → 제동. 즉 증상의 원인은 Ego-1 쪽이다. 지금은 이 경우 제동 대신 타력주행으로 기다린다 |
| **지시한 속도의 약 1/3.6 로 달린다** (40 → 11 km/h) | 속도 단위 환산이 중복된 것이다. `velocity` 는 km/h 이므로 3.6 을 곱하면 안 된다. 위 「속도 단위」 절 참고 |
| **PATROL 이 제자리에서 핸들만 꺾여 있다** | 정지 상태에서 조향 지령이 포화된 것이다. 지금은 5 km/h 미만에서 조향을 비례 감쇠한다 |
| **SUSPECT 만 안 움직인다** (브레이크등도 안 켜짐) | 지령은 닿지만 물리가 안 물린 것이다. 스폰 직후 `SetPause(false)`·`SetPhysics(true)`·`SetAI(false)`·기어 D 를 걸어 준다. 그래도 안 되면 `--keep` 으로 차를 남긴 뒤 `probe_control.py --ego 1` |
| **Ego-1 이 스폰만 되고 안 움직인다** | 기본 `ctrl` 은 직접 몰기 때문에 이 증상이 안 난다. `cruise`·`auto` 를 쓰는 중이라면 `ctrl` 로 되돌리거나 `--suspect-npc` |
| 이상주행 차량이 도로를 벗어난다 | `ctrl` 의 기준선이 직선이라 곡선에서 벌어진다. `--suspect-heading` 으로 방향을 맞추거나 `--suspect-drive auto` |
| 간격이 심하게 출렁인다 | `--kp-gap` 을 낮춘다 (0.06 → 0.03) |
| `상태 조회가 5초 넘게 연속 실패했다` | 네트워크나 시뮬레이터 부하. `--rate` 를 낮춰 본다 |

## `probe_control.py` — 지령이 안 먹을 때

키보드로는 움직이는데 `ControlVehicle` 은 무시되는 경우, **어떤 설정이 빠졌는지**
직접 찾아 주는 진단 스크립트다. 실행 중인 시뮬레이터에 붙어서 차량 한 대에
조합을 하나씩 적용하고 **실제로 속도가 붙는지** 잰다. 차량을 만들지 않고,
시행마다 원래 위치로 되돌린다.

```powershell
.\.venv\Scripts\python.exe scenarios\probe_control.py --target 127.0.0.1:7789 --ego 0
```

스크립트가 스폰한 SUSPECT(Ego-1)를 검사하려면 그 차가 살아 있어야 한다. 본 스크립트를
`--keep` 으로 돌려 차를 남긴 뒤 다른 터미널에서 `--ego 1` 로 붙일 것.

| 단계 | 무엇을 가르는가 |
|---|---|
| 1단계 지령·키 | `THROTTLE`/`SPEED`/`ACCEL` × `client_key` 있음/없음 6조합. **여기서 답이 나온 사례가 실제로 있다** |
| 2단계 제어 모드 | 1단계가 모두 실패할 때만. `UNSPECIFIED`·`AUTO_MODE`·`CRUISE`·`SYNCHRONOUS` 등 7가지 |
| 3단계 네트워크 | 2단계도 실패할 때만. 차량에 `PUBSUB_TYPE_GRPC` 를 등록한 뒤 재시도 |
| 4단계 `SetVelocity` | 참고용. `ControlVehicle` 이 아닌 경로로도 움직이는지 |

**4단계를 결론으로 쓰지 말 것.** 실측에서 `SetVelocity` 는 안 먹었지만 같은
`client_key` 의 `THROTTLE` 은 잘 먹었다. 즉 `SetVelocity` 가 이 빌드에서 물리엔진에
안 물릴 뿐, 액터 지정 문제가 아니다. 판단 근거는 1단계 결과다.

시작할 때 차량의 **네트워크 프로토콜 등록 목록**도 찍는다. gRPC 가 없어도
`ControlVehicle` 은 먹으므로, 이건 참고 정보로만 볼 것.

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--ego` | `0` | 시험할 차량 ID |
| `--seconds` | `3` s | 한 조합을 밀어 넣는 시간 |
| `--threshold` | `1` km/h | 움직였다고 볼 속도 |
| `--stage` | `all` | `cmd`·`mode`·`network`·`alt` 중 하나만 실행 |
| `--no-reset` | 꺼짐 | 시행마다 위치를 되돌리지 않는다 |

찾아낸 조합은 `follow_drunk.py` 에 그대로 넘기면 된다 — 지령 종류는 `--long-cmd`,
제어 모드는 `--control-mode`, 네트워크 등록은 `--grpc-network`. 마지막 줄에 넘길
값을 찍어 준다.

## `probe_udp_traj.py` — UDP 궤적 추종을 gRPC 와 병행할 수 있는지

`ControlVehicle` 로 직접 조종하면 차선도 신호도 지키지 않는다. UDP
`TrajectoryTrackingCmd` 는 **경로를 주고 시뮬 내부 추종기가 몰게** 하는 방식이라
그 절반(차선 유지)을 해결한다. 이 스크립트는 그게 이 빌드에서 실제로 되는지,
그리고 지금 쓰는 gRPC 메시지들과 같이 쓸 수 있는지를 잰다. 실행 중인 시뮬레이터에
붙어서 차량 한 대에 궤적을 밀어 넣고, 시행마다 원래 위치로 되돌린다.

```powershell
.\.venv\Scripts\python.exe scenarios\probe_udp_traj.py --target 127.0.0.1:7789 --ego 0
```

**먼저 시뮬레이터 GUI 의 Network Settings 에서 Ego Network 를 UDP 로 켜 둘 것.**
스크립트가 `GetVehicleNetworkSetting` 으로 `comm_type` 과 포트를 읽어 후보를 잡는다.
`--set-network` 로 gRPC 에서 직접 UDP 로 돌릴 수도 있지만, `SetVehicleNetwork` 는
**기존 프로토콜 등록(ROS 등)을 통째로 갈아치운다.** ROS 브리지를 함께 쓰는 중이면
GUI 로 잡는 쪽이 안전하다.

| 단계 | 무엇을 가르는가 |
|---|---|
| 1단계 포트·좌표계 | host/destination 중 어느 쪽이 SIM 수신 포트인지, 궤적 좌표가 gRPC `location` 과 같은 값인지. (포트 × `asis`/`flipy`/`swapxy`) 전수 |
| 2단계 제어 모드 | 1단계가 실패했을 때만. Automode 계열이 필요한지 |
| 3단계 추종 품질 | 직선 · 차로변경형 · 사행형의 횡오차, 그리고 **0.05 m 간격 궤적으로 멈추는지** |
| 4단계 gRPC 병행 | (a) 주행 중 gRPC 조회 (b) `SetVehiclePathOffset` 변조가 먹는지 (c) `ControlVehicle` 을 동시에 밀면 가로채는지 |

**3단계의 정지구간이 핵심이다.** 문서상 구간 간격 0.1 m 미만은 정지 구간으로
처리된다. 이게 사실이면 `vehicle_state.tl_color` 가 적색일 때 정지선까지로 궤적을
잘라 보내는 것만으로 신호 준수를 만들 수 있다.

**4단계-(c) 가 '가로챈다' 로 나오면** 그 차량에 대한 `ControlVehicle` 호출을 빼야
한다. 두 지령이 같은 제어 입력에 쓰므로 마지막에 쓴 쪽이 이기고, 매 틱 둘을 같이
보내면 조향이 떨린다. 역할을 나누는 것이 맞다 — UDP 는 주행만, gRPC 는 스폰·기어·
물리·상태 폴링·이상주행 변조(`SetVehiclePathOffset`/`SetVehicleLimiter`/
`SetVehicleDisturbance`)·신호등 색 읽기.

판정은 **한 번이라도 궤적을 따라간 뒤에만** 낸다. 안 움직이는 차는 정지구간에서도
'멈춰' 있고 제동에도 '반응' 한 것처럼 보이기 때문이다. 후보 포트는 직접 바인드해
듣는 쪽이 있는지 먼저 확인한다 — 윈도우는 루프백에서 ICMP port unreachable 을
돌려주지 않아 송신만으로는 알 수 없다.

패킷은 문서 규격 그대로 만든다. `#` + `"TrajectoryTrackingCmd"`(21 byte) + `$` +
`data_length`(int32) + `aux_data`(12 byte) 까지가 공통 헤더 39 byte, 이후
`timestamp_sec`/`nanosec`/`sequence`/`trajectory_count` + 점당 16 byte(x, y, z,
도달시간), 꼬리 `0x0D 0x0A`. `data_length` 는 총 길이가 아니라 payload 길이
`10 + 16 × 점수` 다 — 30점에서 490, 전체 531 byte 로 문서의 최대치와 맞는다.

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--ego` | `0` | 시험할 차량 ID |
| `--udp-host` | `127.0.0.1` | 궤적을 보낼 대상 IP |
| `--udp-port` | `0` | 0 이면 네트워크 설정의 후보를 전수 시험 |
| `--set-network` | 꺼짐 | 차량을 UDP 로 설정 (**기존 등록을 덮어쓴다**) |
| `--frame` | `auto` | `asis`·`flipy`·`swapxy` 중 하나로 고정 |
| `--ts-mode` | `auto` | `Simulator/GetTimestamp` 기준 / `elapsed` / `zero` |
| `--speed` | `30` km/h | 궤적 도달시간을 정하는 목표 속도 |
| `--points` | `30` | 한 패킷의 궤적 점 수 (문서 최대치) |
| `--spacing` | `5` m | 궤적 점 간격. 차량 길이보다 짧으면 경고 |
| `--seconds` | `6` s | 한 조합을 밀어 넣는 시간 |
| `--lateral` / `--ramp` | `3` m / `30` m | 차로변경형 시험의 횡이동과 그 거리 |
| `--wave` / `--wave-len` | `1` m / `40` m | 사행형 시험의 진폭과 주기 |
| `--stop-at` / `--stop-tol` | `25` m / `8` m | 정지 지시 지점과 허용 오차 |
| `--threshold` / `--lat-tol` | `3` m / `1.5` m | 주행·추종으로 인정할 기준 |
| `--stage` | `all` | `info`(설정만 확인)·`frame`·`mode`·`track`·`grpc` 중 하나만 실행 |
| `--control-mode` | `none` | 1·3·4단계에서 걸어 둘 제어 모드 (`none` 이면 안 건드림) |
| `--offset` | `1` m | 4단계-(b) 에서 주입할 `SetVehiclePathOffset` 값 |
| `--udp-recv-port` | `7505` | `--set-network` 로 등록할 SIM→User 포트 |
| `--rate` | `20` Hz | 궤적 송신 주기 |
| `--client-key` | `eagleeye` | `actor_info.client_key` |
| `--no-reset` | 꺼짐 | 시행마다 위치를 되돌리지 않는다 |
| `--timeout` | `15` s | gRPC 타임아웃 |

여기서 조합이 확정되면, 궤적 점은 `Map/GetMGeo` 의 링크 waypoint 에서 뽑는다.
`Map/GetNeighborLink` 는 링크 id 목록만 주므로 좌표는 `GetMGeo` 밖에 없고,
페이로드가 크니 시작 시 한 번 받아 캐시할 것.

## `collect_suspect.py` — PATROL 관점 SUSPECT 데이터 수집 (S15P21A205-47)

순찰차(PATROL)와 대상 차량(SUSPECT)을 **MGeo 차로 중심선**을 따라 굴리면서,
SUSPECT 의 실제 차량 상태(GT)와 PATROL 센서가 볼 장면을 같은 시각에 함께 남긴다.
AI 팀이 **센서 측정값과 GT 의 오차**를 정량화하는 데 쓴다.

```powershell
cd C:\Users\SSAFY\workspace\S15P21A205\tools\morai-grpc-tester

# 시뮬레이터를 켜기 전에 경로부터 눈으로 확인 (붙지 않는다)
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --dry-run

# 본 실행 — 이것만으로 UDP 4센서 + rosbridge 레이더까지 받는다
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --target 127.0.0.1:7789
```

> 기본값이 `--capture udp --rosbridge-port 9090 --rosbridge-topic /radar
> --rosbridge-wait 60` 이다. **센서 부착이 끝나면 MORAI 에서 레이더의
> Disconnect → Connect 를 한 번 눌러야 한다** — 그 시점에 안내가 뜨고 최대 60초
> 기다린다(아래 rosbridge 절). 레이더가 필요 없으면 `--rosbridge-port 0` 으로 끈다.

### 주행 시나리오

맵 `R_KR_PG_KIAPI` · 차량 `2021_Hyundai_GV70_Sensor` · 총 **468.2 m** · 직진 42 km/h.

| # | 지점 | 하는 일 | 경로상 위치 |
|---|---|---|---|
| ① | (666.38, −1021.31) yaw 131.932° | PATROL 스폰. 2차선 도로 **우측 차선**. SUSPECT 는 기준선 상 10 m 앞 | s=0 |
| ② | (566.39, −910.75) | SUSPECT 좌측 차선으로 변경(+3.38 m). PATROL 은 35 m 뒤에서 따라 변경 | s=148.5→188.7 |
| ③ | (422.47, −756.86) | 도로를 따라 좌회전 | s=364.7~440.2 |
| ④ | (413.97, −814.47) | 두 대 정차 후 종료 | s=468.2 |

지정된 네 좌표는 모두 MGeo 차로 중심선 위다(최단거리 0.87~1.31 m). 좌표계 규약도
실측으로 확인했다 — **MGeo 로컬 좌표 = 시뮬레이터 좌표**이고, 스폰 지정 yaw 131.932° 와
해당 링크 heading 131.351° 가 0.58° 차로 일치한다.

> **좌회전 구간의 최소 반경이 10 m 다.** 횡가속 3.0 m/s² 기준 통과 속도가 18 km/h 라,
> 직진 속도를 올려도 전체 소요가 크게 줄지 않는다. `--dry-run` 의 추정치와 실측:
>
> | `--speed` | 추정 | 실측(주행) |
> |---|---|---|
> | **42 km/h** (기본) | 47.5 s | **45.4 s** |
> | 50 km/h | 43.0 s | 41.0 s |
> | 55 km/h | 41.0 s | 39.0 s |
> | 60 km/h | 39.4 s | 37.4 s |
>
> 추정치는 실측보다 2초 정도 보수적이다(프로파일이 코너 감속을 실제보다 이르게 잡는다).
> 요건은 30초 이상이므로 기본값이 상한을 넘긴다 — 40초 초과는 사용자가 허용한 것이다.
> 40초 안에 맞춰야 하면 `--speed 55` 를 쓴다.

### 기준선을 어떻게 만들었는가

`mgeo_path.py` 가 `link_set.json` 의 링크 좌표를 이어 붙인다. 자세한 근거는 아래
[`mgeo_path.py`](#mgeo_pathpy--mgeo-링크-기하로-주행-기준선-만들기) 절에 있고, 요점만:

- **차선변경은 링크 점프가 아니라 횡오프셋 램프**다. 우측 차선의 Frenet 좌표에서
  좌측 차선까지의 실측 횡거리를 smoothstep 으로 채운다. 끝에서 기울기가 0 이라
  램프 종료 지점의 접선이 목표 차선과 맞는다.
- 차량마다 램프 시작 위치가 다르다(`--patrol-lc-shift`). 그래서 좌·우 차선 중심선을
  따로 들고 있다가 실행 시점에 차량별 경로로 합친다.
- **좌회전 이후 구간은 MGeo 에 순방향 링크가 없다.** 정차점 ④ 가 놓인
  `A219AR140014` 는 진행 방향이 반대인 진입 링크이고, 링크 그래프상 스폰 링크에서
  거기로 가는 경로는 존재하지 않는다. 역방향으로 순회해 기준선을 만든다.
- 지정된 정차점은 그 **대향 차선 중심선** 위다(0.87 m). 실제 주행한 궤적과
  일치하므로 기본값은 그대로 따라간다. 진출 차선으로 달리려면 `--final-offset -3.17`.

### 옵션

`--help` 로 전체를 볼 수 있다. 그룹별로 자주 쓰는 것만:

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--target` | `127.0.0.1:7789` | 시뮬레이터 gRPC 주소 |
| `--map` | `R_KR_PG_KIAPI` | 맵 이름 |
| `--model` | `2021_Hyundai_GV70_Sensor` | PATROL 차량 모델 (`ego_vehicle` 목록) |
| `--suspect-model` | `2021_Hyundai_G80` | SUSPECT 차량 모델. **`surround_vehicle` 목록에서 골라야 한다** |
| `--client-key` | `eagleeye-47` | 정리 단계의 `DestroyAllActors` 범위. **팀원과 겹치지 않게 둘 것** |
| `--patrol` / `--suspect` | `0` / `1` | 차량 ID |
| `--route` | `routes/kiapi_lc_left.json` | 기준선 파일. 없으면 `--mgeo-dir` 에서 만들어 저장한다 |
| `--gap` | `10` m | SUSPECT 선행 간격. 스폰 간격이자 유지 목표다 |
| `--lc-length` | `40` m | 차선변경 램프 길이. 42 km/h 에서 약 3.4초 |
| `--patrol-lc-shift` | `35` m | PATROL 이 늦게 변경할 거리. 실측으로 SUSPECT 가 변경을 시작한 뒤 3.9초다 |
| `--final-offset` | `0` m | 좌회전 이후 횡오프셋. `-3.17` 이면 진출 차선 |
| `--speed` | `42` km/h | 직진 목표 속도. 링크 제한은 60 이다 |
| `--a-lat` | `3.0` m/s² | 허용 횡가속. 곡률 감속을 정한다 |
| `--a-lat-pat` | `--a-lat × 1.4` | PATROL 상한 프로파일만의 횡가속. 코너 탈출에서 벌어지는 간격을 줄인다 |
| `--rate` / `--sample-hz` | `20` / `5` Hz | 제어 주기 / 데이터 추출 주기 |
| `--capture` | `udp` | 센서 원본 수집 방식 (`udp` · `save` · `both` · `none`) |
| `--save-hz` | `1.0` | `SaveSensorData` 호출 주기. 수집 주기와 분리돼 있다 |
| `--max-cte` | `5.0` m | 경로 횡편차가 이 값을 넘으면 주행을 중단한다 |
| `--kp-gap` / `--kd-gap` | `0.30` / `0.8` | 간격 오차 · 접근 속도 게인 (아래 주행 제어 참고) |
| `--preview` | `--gap` | PATROL 앞먹임 예견거리. 이 거리 앞의 기준 속도를 목표로 삼는다 |
| `--stop-gap-tol` | `2.5` m | 순찰차가 목표 간격 +이 값 안에 멈추면 시나리오를 끝낸다 |
| `--stop-approach` | `8.0` s | 선행차 정차 후 순찰차가 붙는 데 허용할 시간. 넘기면 그대로 종료 |
| `--night` | 꺼짐 | 야간(22시) 조건 |
| `--dry-run` | 꺼짐 | 시뮬레이터에 붙지 않고 경로·속도 프로파일만 확인 |
| `--no-start` / `--keep` | 꺼짐 | 실행 중인 시뮬에 붙기 / 끝나도 정리하지 않기 |

### 주행 제어

`follow_drunk.py` 의 직선 기준선 대신 **폴리라인 pure-pursuit** 를 쓴다.

```
delta = atan2(2 · L · sin(alpha), Ld)        L=축거, Ld=look-ahead, alpha=목표점 방향 오차
Ld    = clamp(4.0 + 0.55 · v, 5, 18) m
```

`VehicleCtrlCmd.steer` 는 **조향각(rad)** 이고 양수가 좌측이다. 축거와 최대조향각은
`GetVehicleSpec` 으로 읽는다(GV70 실측 — 축거 2.845 m, 최대조향 35.58°). 게인이
하나뿐이라 튜닝할 것이 사실상 없고, 정지 근처에서는 제자리 타각을 막으려고 감쇠한다.

종방향은 경로 곡률에서 미리 만든 속도 프로파일을 따른다.

1. 곡률 한계 `v ≤ sqrt(a_lat / κ)`
2. 역방향 통과 — 뒤 지점 속도를 감속도로 만족시킬 수 있게 앞을 낮춘다
3. 정방향 통과 — 가속도 한계로 올릴 수 있는 만큼만 올린다

PATROL 의 종방향은 **목표 간격만큼 앞의 기준 속도를 앞먹임**으로 쓴다.

```
target_pat = v_track(s_pat + preview) + kp_gap · (gap - gap0) · 3.6 - kd_gap · (v_pat - v_sus)
target_pat = min(target_pat, 곡률·정차 한계)          상한은 --max-speed · --a-lat-pat
```

`preview` 는 목표 간격(기본 10 m)이고 `v_track` 은 상한을 항상 `--speed` 로 둔
프로파일이다. **왜 자기 위치가 아니라 앞을 보는가** — 두 대가 각자 자기 위치의
v(s) 를 그대로 타면 유지되는 것은 거리가 아니라 **시간 간격** 이다. 궤적이 서로
시간 이동 관계이므로 호길이 차이는 ∫v dt 로 줄어든다. 42 → 20 km/h 로 절반 이하로
감속하는 좌회전 진입에서 10 m 는 5 m 쪽으로 수축한다(실측 6.5 m). 뒤차의 제동이
늦은 것이 아니라 v(s) 추종 자체가 등시간 추종이다. **거리 10 m 를 지키려면 뒤차가
선행차의 속도를 내야 하고, 그것이 곧 목표 간격만큼 앞의 v(s) 다.**

`s_sus` 를 직접 참조하면 안 된다. 간격이 벌어진 상태에서는 더 앞쪽(코너 안쪽의 더
느린) 속도를 보고 더 감속하고, 그래서 더 벌어지는 **양의 되먹임**이 된다. 이동량이
고정이라 그 되먹임이 없다.

곡률 한계는 여전히 자기 위치로 잡는다(선행차가 이미 완만한 구간에 있어도 뒤차가
굽은 구간에 있으면 벌어지는 게 맞다). 다만 그 한계에 `--a-lat-pat`(기본 4.2 m/s²)
을 써서 **추격차가 대상차보다 코너를 세게 돌게** 둔다. `--max-speed` 를 따로 두는
것과 같은 이유다 — 이것 없이는 코너 탈출에서 선행차가 34 km/h 인데 뒤차의 자기
위치 한계가 22 km/h 라 간격이 18 m 까지 벌어졌다.

`gap` 은 **경로 호길이 차이**(`sus_s − pat_s`)다. 자차 heading 에 투영한 거리
(`rel_x`)를 쓰면 곡선에서 실제 추종거리와 어긋난다 — 정차점이 곡선상이라 실측에서
4 m 차이가 났고 그만큼 순찰차가 더 파고들었다. `rel_x` / `rel_y` 는 센서 좌표계
값이므로 `gt.csv` 에는 그대로 남긴다(오차 비교의 기준값이다).

여기까지 네 번 고쳤고, 실측으로 각각 확인했다.

| 앞먹임 | 좌회전 간격 | 증상 |
|---|---|---|
| 선행차 **실측** 속도 `v_sus` | — | 출발 순간 선행차가 0 km/h 라 순찰차 목표도 0 이 되고, 선행차가 가속을 시작한 뒤에야 반응해 **간격이 20 m 이상** 벌어졌다 |
| 선행차 **지령** 속도 `tgt_sus` | — | 출발은 해결됐지만, 벌어진 만큼 더 앞쪽(더 느린) 속도를 참조해 더 감속하는 양의 되먹임이 생겨 **17 m** 로 벌어졌다 |
| **자기 위치** `v_track(s_pat)` | **6.5**~14.0 m | 직진은 완벽하지만(9.0~10.5) 등시간 추종이라 코너 진입 감속에서 거리가 수축한다 |
| `[s, s+10]` 의 **최솟값** | 9.5~19.5 m | 수축은 막았지만 코너 안이 42 → 20 → 32 → 22 → 42 로 출렁이는 구간이라 그 하한선을 계속 타면서 **누적으로 느려진다**. 총 소요도 49 → 56 s |
| **`s_pat + 10 m` 지점** (현재) | **9.5~14.0 m** | 감속 구간에서 선행차와 같은 속도를 낸다. `--a-lat-pat` · `--kp-gap 0.30` 과 함께 씀 |

`--kp-gap` 도 같이 올렸다(0.12 → 0.30). 간격 오차의 수렴 시상수가 `1/kp` 라
0.12 는 8.3초 — 45초 시나리오에서 좌회전에서 벌어진 간격이 정차까지 남았다.
0.30 은 3.3초다.

미분항(`--kd-gap`)은 벌어진 간격을 좁힐 때 과하게 붙었다 떨어지는 진동을 막는다.

앞먹임만 믿으면 선행차가 못 나갈 때 들이받으므로 세 겹으로 막는다.

| 조건 | 목표 | 왜 |
|---|---|---|
| `gap < gap0 × 0.35` | 0 | 최후 방어 |
| 선행차 정차 + `gap < gap0` | 0 | 정차점에서 목표 간격에 세운다. `0.8×` 에서 제동을 시작하면 관성으로 5 m 까지 파고들었다(실측) |
| 선행차 1 km/h 미만 + `gap < gap0 × 0.6` | 0 | 지령을 받고도 못 나가는 선행차를 들이받지 않게. 스폰 간격이 목표보다 살짝 짧게 잡힐 수 있어(실측 9.99 m) `0.8×` 를 쓰면 **출발 자체가 막힌다** |

**선행차가 멈췄다고 순찰차 목표를 0 으로 누르지는 않는다.** 그러면 그 자리에 서
버려서, 선행차가 감속하는 마지막 구간에 벌어진 간격이 그대로 기록에 남는다
(실측 18~19 m). 간격항이 남아 있으므로 목표 간격까지 천천히 붙은 뒤 선다. 종료
판정도 **순찰차가 목표 간격에 정착한 뒤**부터 `--stop-hold` 를 센다. 접근에는
`--stop-approach`(기본 8초) 상한을 둔다 — 코너에서 크게 벌어진 채로 끝나면
4 km/h 대로 기어들어와 실측에서 32초가 더 걸렸다.

종방향 지령은 `LONG_CMD_TYPE_THROTTLE` 뿐이므로 속도 폐루프(`SpeedLoop`)를 직접 돌린다.

### 산출물

```
runs/<시각>-collect/
├─ meta.json         맵·차량·옵션 전체·차량제원·센서 부착 결과·단위 규약·실행 결과
├─ sensors.json      사용한 센서 구성 JSON 원본
├─ camera_info.json  K · D · 해상도 · FOV · 차량 기준 extrinsic
├─ route.json        두 차량의 실제 추종 경로와 목표 속도 프로파일 (재현용)
├─ mgeo/             이 경로가 쓴 링크·노드 발췌 + global_info.json
├─ gt.csv            5 Hz. 아래 표 참고
├─ events.jsonl      스테이지 전이 (LANE_CHANGE · LEFT_TURN · STOPPED …)
└─ sensor_capture/   수집 경로가 달라도 한 곳에 모은다. 확장자로 구분한다
   ├─ camera-4.bin   UDP 원본 패킷 덤프 (--capture udp/both)
   ├─ lidar3d-1.bin  같음. 한 패킷도 못 받은 센서는 **파일을 만들지 않는다**
   ├─ radar.jsonl    rosbridge 프레임 (--rosbridge-port)
   └─ CAMERA_4/      SaveSensorData 결과 *.png (--capture save/both. MORAI 가 만든다)
```

`gt.csv` 는 43열이고 세 묶음이다.

| 묶음 | 열 | 내용 |
|---|---|---|
| 시각 | `t` `t_sim_us` `tick` `stage` | `t` 는 주행 시작 기준 경과초, `t_sim_us` 는 `Simulator/GetTimestamp` 원본이다. **이 값은 ns 가 아니라 epoch 마이크로초다** — 실측으로 UDP 캡처 헤더의 host epoch ns 와 같은 시계임을 확인했다(첫 샘플 0.035 s 차이 = 루프 시작 시차). `t_sim_us × 1000` 으로 센서 패킷과 직접 정렬한다 |
| PATROL | `pat_*` | 위치·자세·속도·가속도·요레이트 + `throttle`/`brake`/`steer` + 경로 호길이 `pat_s`, 횡편차 `pat_cte` |
| SUSPECT | `sus_*` | 같은 항목 + 바운딩박스 `sus_bbox_len`/`sus_bbox_width`/`sus_bbox_height` (단, `throttle`/`brake`/`steer` 는 없다) |
| 상대량 | `rel_x` `rel_y` `rel_range` `rel_speed_kph` `rel_heading_deg` | **PATROL 기준** 종/횡 거리와 상대속도. 센서 측정값과 직접 비교할 기준값이다 |

`sus_bbox_*` 는 `bounding_box` 유래이고 폭에 사이드미러가 포함된다. 정확한 제원은
`meta.json` 의 `vehicle_spec`(= `GetVehicleSpec`)을 쓸 것.

단위는 `meta.json` 의 `units` 에 박아 둔다. 특히 **속도는 km/h** 다 —
`ActorState.velocity` 가 이미 km/h 이므로 3.6 을 곱하면 안 된다.

### 카메라 · LiDAR · RADAR 원본은 어떻게 받는가

**gRPC 로는 못 받는다.** 디스크립터를 확인한 결과 `Sensor/GetSensorData` 의 응답
메시지에는 `ground_truth` 필드밖에 없고, `Sensor/AddSensor` 는 타입과 부착 위치만
받는다(해상도·화각·포트·토픽을 넣을 수 없다). 그래서 세 갈래로 열어 두었다.

| `--capture` | 방식 | 실측 결과 |
|---|---|---|
| `udp` (기본) | `sensor_revise.json` 의 `destinationPort` 를 직접 바인드해 **원본 패킷을 그대로** `<uint32 길이><uint64 수신시각_ns><payload>` 로 덤프 | **카메라·LiDAR·GPS·IMU 수신 확인.** 48.8초 주행에서 카메라 2,907(33.2 MB · 181~65000 B) · LiDAR 35,851(43.7 MB · 1206 B 고정) · GPS 997(69~77 B) · IMU 997(115 B) 패킷. **RADAR 는 0** — 포트 문제(아래) |
| `save` | 샘플마다 `SaveSensorData(file_dir)` | **카메라 PNG 만 생성**된다 (`<file_dir>/CAMERA_4/<이름>_Intensity.png`, 약 440 KB). LiDAR·RADAR·GPS·IMU 는 아무것도 남지 않는다 |
| `both` | 둘 다 | 모두 `sensor_capture/` 한 곳에 담는다 — `.bin` 이 UDP, MORAI 가 만드는 `CAMERA_4/` 가 SaveSensorData 다 |
| `none` | `gt.csv` 만 | `gt.csv`·MGeo·카메라 파라미터는 이 경우에도 항상 확보된다 |

**RADAR 만은 UDP 가 아니라 ROS 로 받는다.** `--capture` 와 **독립인**
`--rosbridge-port` 가 그 경로다(아래 절). 센서를 ROS 모드로 두면 그 센서는 UDP 로
아무것도 보내지 않으므로, **레이더만 ROS · 나머지 넷은 `--capture udp`** 가
정상 운용 조합이다.

수집 자체는 패킷을 해석하지 않는다. MORAI 의 센서별 UDP 규격은 빌드에 따라
바뀌므로 **원본을 잃지 않는 것**만 책임진다. 다만 받은 것이 무엇인지는 실측으로
확인해 두었다 — 아래.

#### 캡처 파일의 겉껍데기

`sensor_capture/<타입>-<센서id>.bin` 은 받은 UDP 패킷을 순서대로 이어 붙인
것이고, 패킷 하나마다 12바이트 머리가 붙는다.

```
반복: <uint32 LE payload_len><uint64 LE host_epoch_ns><payload ...payload_len바이트>
```

`host_epoch_ns` 는 수집 호스트의 `time.time_ns()` 다. **`gt.csv` 의 `t_sim_us`
(epoch µs) 와 같은 시계임을 실측으로 확인했다** — 첫 샘플 기준 0.035초 차이(루프
시작 시차)뿐이다. 그래서 `t_sim_us × 1000` 으로 패킷과 직접 정렬할 수 있다.

#### 안쪽 payload (실측)

| 파일 | payload 형식 | 확인 방법 |
|---|---|---|
| `camera-4.bin` | `MOR`(3B) + **`<uint32 sec><uint64 nsec>`**(12B, epoch) + `<uint32 len>`(4B) + **JPEG** `len` 바이트 + 패딩 + `EI`(2B). 패킷은 65000B 고정 | 길이 필드로 잘라낸 493/503 조각이 `FFD8`…`FFD9` 로 온전했다. 나머지 10개는 5쌍의 **분할 프레임** — `len == 64979`(=65000−19−2, 최대치)면 다음 `MOR` 패킷에 뒷부분이 이어진다. 프레임 간격 실측 99.0 ms(설정 0.1 s) |
| `lidar3d-1.bin` | **Velodyne 호환** 1206B 고정 — 100B 데이터블록 12개 + `<uint32 timestamp>` + 2B factory. 블록 = `FFEE` + `<uint16 방위각·0.01°>` + 32채널 × (`<uint16 거리·2mm>` + `<uint8 반사도>`) | 12블록 모두 `FFEE` 확인. 방위각이 블록당 0.2° 씩 증가(패킷당 2.4°) → 회전당 약 150패킷, 실측 735 pkt/s ÷ 5 Hz = 147 |
| `gps-2.bin` | **NMEA ASCII.** `$GPRMC,...` 와 `$GPGGA,...` 가 한 쌍으로 온다(69~77B) | 그대로 읽힌다. 좌표 변환 기준은 `mgeo/global_info.json` 의 `global_coordinate_system`(UTM 52N) 과 `local_origin_in_global` |
| `imu-3.bin` | `#IMUData$`(9B) + `<uint32 len=88>` + 헤더 + 88B 페이로드 + `EI`. 115B 고정 | 머리·꼬리만 확인했고 88B 내부 필드 배치는 해석하지 않았다 |
| `radar-5.bin` | — | **만들어지지 않는다.** 레이더는 UDP 로 아무것도 보내지 않으므로 파일도 생기지 않는다(한 패킷도 못 받은 센서는 파일을 만들지 않는다). 레이더는 `radar.jsonl` 을 볼 것 |

> **`camera-4.bin` 에는 카메라가 아닌 패킷이 섞여 있다.** 실측 2,907개 중 카메라
> (`MOR`)는 503개뿐이고 나머지 2,404개는 181B 짜리 `#CollisionData$` 다 — 포트
> 9092 로 두 스트림이 함께 들어온다. **머리 3바이트로 걸러서 읽을 것.** 파일 이름은
> 바인드한 포트의 주인(센서 구성상의 카메라)을 따랐을 뿐이다.

> **`SaveSensorData` 는 응답을 돌려주지 않는다.** 120초를 기다려도 무응답이었지만
> **파일은 즉시 생긴다.** 데드라인을 0.3초로 끊어도 PNG 가 온전히 나왔다. 그래서
> 스크립트는 `DEADLINE_EXCEEDED` 를 실패로 보지 않고, 이 호출을 **별도 스레드**로
> 빼서 5 Hz 수집 루프가 밀리지 않게 한다(`--save-deadline`, 기본 0.4초).
> 동기로 부르면 루프가 그대로 멈춘다.

> **`SetSensorCaptureMode` · `GetSensorCaptureMode` 는 `UNIMPLEMENTED` 다.**
> 그런데 없어도 `SaveSensorData` 는 동작한다. 그래서 한 번만 시도하고 넘어간다.

> **`--capture save` 는 주행 품질을 망친다.** MORAI 의 gRPC 는 요청을 **직렬화**한다.
> `SaveSensorData` 가 한 번에 0.4초를 붙잡으면 제어 루프가 20 Hz → 9 Hz 로 떨어지고,
> pure-pursuit 추종이 무너져 **횡편차가 55 m 까지 벌어졌다**(차가 도로를 벗어났고
> 순찰차 속도가 96 km/h 까지 올라갔다). 그래서
>   · 저장 주기를 수집 주기와 분리했다 — `--save-hz`(기본 **1.0 Hz**, 수집은 5 Hz)
>   · `--capture save`/`both` 를 켜면 경고를 띄운다
>   · 목표 주기를 못 지킨 틱 수를 `meta.json` 의 `result.slow_ticks` 에 남긴다
>   · 횡편차가 `--max-cte`(기본 5 m) 를 넘으면 **주행을 중단**한다. 도로를 벗어난
>     주행으로 데이터를 만들지 않기 위한 것이다
>
> 카메라 영상은 `udp` 로도 받을 수 있으므로, **주행 중에는 `udp` 만 쓰는 것이 맞다.**
> `save` 는 정지 상태에서 스틸을 뽑거나 `probe_sensor_egress.py` 로 확인할 때 쓴다.

#### RADAR 는 ROS(rosbridge) 로 받는다 — `--rosbridge-port`

레이더 UDP 는 **포트를 고쳐도 오지 않는다.** `destinationPort` 를 9096 으로 바로잡고
(라이브 설정 파일에서 `host 9090 / dest 9096` 으로 갱신된 것을 디스크에서 확인)
**전방 15 m 에 차량을 세워 둔 상태로** 20초를 들어도 0건이었다(같은 순간 카메라는
1,141 패킷). 이 빌드의 레이더 UDP 경로는 죽어 있다.

**그런데 ROS 모드로 두면 정상 동작한다.** MORAI 센서 설정에서 Sensor Network 를
`ROS` 로 두면 시뮬레이터가 **바깥으로** `ws://<RosBridgeIP>:<RosBridgePort>` 에
접속해 rosbridge 프로토콜(웹소켓 위의 JSON)로 발행한다. 즉 **MORAI 가 클라이언트고
우리가 서버다.** 그래서 ROS 설치도 메시지 패키지도 필요 없다 —
[`rosbridge_capture.py`](rosbridge_capture.py) 가 표준 라이브러리만으로 받는다.

```bash
# 단독 수집 (먼저 띄워 두고 MORAI 접속을 기다린다)
python rosbridge_capture.py --out ./ros --port 9090 --topic /radar

# 시나리오와 함께 — 아래 넷이 **기본값**이라 인자 없이도 같다
#   --capture udp --rosbridge-port 9090 --rosbridge-topic /radar --rosbridge-wait 60
python collect_suspect.py

# 레이더를 안 받을 때
python collect_suspect.py --rosbridge-port 0

# 오는 토픽을 전부 받을 때 (/radarPointCloud 등)
python collect_suspect.py --rosbridge-topic -
```

실측 규격 (2026-09-09, `Simulator_v.R1.260701.H3`)

| 항목 | 값 |
|---|---|
| 토픽 · 타입 | `/radar` · `morai_msgs/RadarDetections` |
| 실측 주기 | **15.95 / 16.70 Hz** (두 번 측정. 센서 설정은 20 Hz) |
| 유실 | 101.3초 1,616 프레임 · 68.3초 1,142 프레임 모두 `seq` **결손 0** |
| 메시지 | `header{seq, stamp{secs,nsecs}, frame_id}` + `detections[]` |
| detection | `detection_id` · `position{x,y,z}` · `azimuth` · `rangerate` · `amplitude` |
| `detections` 길이 | **180 고정.** 유효한 것만 앞에서부터 채워진다 |

```json
{"detection_id": 0, "position": {"x": 5.96, "y": -0.00, "z": 0.0},
 "azimuth": -0.00, "rangerate": 0.0, "amplitude": 10.0}
```

> **`amplitude` 로 유효성을 걸러야 한다.** 세 값만 나온다 — 실측 1,142 프레임
> (배열 원소 205,560개) 기준:
>
> | `amplitude` | 개수 | 내용 |
> |---|---|---|
> | `+0.0` | 202,741 | 빈 슬롯. `position`·`azimuth` 전부 0 |
> | `-40.0` | 1,527 | **무효 표식.** 역시 전부 0 이다 |
> | `+10.0` | 1,292 | **실제 탐지.** `x` 4.96~12.84 m · `y` -0.92~6.23 m · `azimuth` -8~41도 |
>
> `-40.0` 은 파이썬에서 참이므로 `if d["amplitude"]:` 로 거르면 **무효까지 유효로
> 세게 된다**(실제로 그렇게 오판해서 "전 프레임에 탐지가 있다" 고 잘못 읽었다).
> **`amplitude > 0` 으로 걸러야 한다.** `detection_id` 는 0 부터 순서대로 붙고
> 실측 최대 5 였다 — 프레임당 유효 1~6개, 중앙값 2.

> **`position.x` 는 센서 기준이다.** 레이더 장착 위치가 차량 기준 `x=3.6 m` 이므로
> 차량 기준으로 쓸 때는 더해야 한다. `rangerate` 는 실측에서 **항상 0** 이었다 —
> 상대속도는 이 필드로 받을 수 없다.

#### GT 대조로 검증했다

`--gap 10` 시나리오(SUSPECT 를 앞 10 m 로 추종)에서 얻은 1,142 프레임을 `gt.csv` 와
시각 정렬해(`t_ns` <-> `t_sim_us x 1000`, 첫 프레임 시차 **+0.042초**) 최근접 유효
detection 을 `rel_x` · `rel_y` 와 비교했다. 쌍 571개 —

| | 중앙 | 범위 |
|---|---|---|
| 종방향 오차 (`x + 3.6` - `rel_x`) | **-1.16 m** | -1.36 ~ +2.13 m |
| 횡방향 오차 (`y` - `rel_y`) | **+0.12 m** | -1.06 ~ +1.82 m |

종방향이 음수인 것은 맞는 방향이다 — `rel_x` 는 **차량 원점 간** 거리이고 레이더가
맞히는 것은 선행차의 **뒷면**이다. 횡방향 중앙 0.12 m 는 사실상 일치다.
**유효 detection 이 있는 프레임은 590 / 1,142(52%)** 였다 — 차선변경·좌회전 구간에서
선행차가 화각을 벗어난다.

> **`/radarPointCloud` 도 함께 광고된다.** 같은 레이더가 내놓는 두 번째 토픽이다.
> 필요하면 `--rosbridge-topic /radarPointCloud` 를 추가하거나 `--rosbridge-topic` 을
> 아예 빼서 전부 받으면 된다(아직 내용은 확인하지 않았다).

기록은 `sensor_capture/<토픽>.jsonl` 이고 한 줄이 한 프레임이다.

```
{"t_ns": <host epoch ns>, "topic": "/radar", "msg": {...}}
```

`t_ns` 는 UDP 캡처의 `host_epoch_ns` 와 **같은 시계**이므로 `gt.csv` 의
`t_sim_us × 1000` 으로 그대로 정렬된다.

> **순서가 중요하다 — 수집기를 먼저 띄우고, 그 다음 Connect 를 누른다.**
> MORAI 는 **소켓이 한 번 죽으면 스스로 되살리지 않는다.** 실측 —
>
> | 시각 | 관측 |
> |---|---|
> | 13:29:11 · 13:31:01 · 13:32:19 · 13:33:48 | 아직 한 번도 못 붙은 동안은 약 90초 간격으로 재시도했다 |
> | ~13:37 | 수집기를 띄워 두자 접속 성공. 이후 `/radar` 정상 수신 |
> | 13:40 | 수집기를 끄자 소켓 사망 |
> | 13:40 → 13:50 | **재접속 시도 0회.** 죽은 소켓에 `SendAsync` 만 계속 던진다 — `This operation isn't available in: closed` 가 **분당 약 1,930줄** |
> | 13:47:19 → 13:49:49 | 그 사이 수집기를 다시 띄워 두었지만 **수신 0건** |
>
> 그래서 **자동 재접속에 의존하면 안 된다.** `collect_suspect.py` 는 이 수집기를
> **가장 먼저** 띄우고(센서 부착·검증·스폰 단계가 대기 시간을 벌어 준다), 그동안
> Sensor Properties 에서 **Disconnect → Connect** 를 한 번 눌러 주면 된다.
> 수집기 수명이 주행보다 길어야 하는 것도 같은 이유다.
>
> 시도 시각은 시뮬레이터 로그
> (`%LOCALAPPDATA%Low\Morai\Simulator\Player.log`)의 `WebSocket.connect`
> 와 `available in: connecting` 으로 확인할 수 있다. 리스너를 20초 늦게 띄웠다가
> "MORAI 가 9090 으로 접속조차 안 한다" 고 잘못 판정한 적이 있다.

> **차량 단위 브리지와 센서 단위 브리지는 별개다.** 같은 9090 에 붙지만 서로 다른
> 접속이고 동작도 다르다.
>
> | | 토픽 | 재접속 |
> |---|---|---|
> | 차량 단위 | `/ego_1/tf`(`tf2_msgs/TFMessage`) · `/ego_1/SyncModeInfo` · `/ego_1/IntscnTL_topic` · `/ego_1/ReplayInfo_topic` | **스스로 한다** (한 시나리오에서 접속 10건) |
> | 센서 단위 | `/radar` | **안 한다.** 수동 Connect 필요 |
>
> 실측에서 레이더가 `commType 3`(ROS) 인 채로 시나리오를 돌렸는데 `/ego_1/*` 만
> 올라오고 `/radar` 는 광고조차 되지 않았다. **`Simulation/Start` 가 차량과 센서를
> 다시 만들기 때문에, 센서를 붙인 뒤에 누른 Connect 만 유효하다.** 그래서
> `collect_suspect.py` 는 센서 부착이 끝난 시점에 안내를 띄우고,
> `--rosbridge-wait 60` 을 주면 그 토픽이 광고될 때까지 주행을 미룬다.
>
> 수신이 0건일 때 원인은 요약의 두 항목으로 가른다 — `skipped` 가 비어 있지
> 않으면 `--rosbridge-topic` 필터가 원인이고, `advertised` 에 `/ego_1/*` 만 있으면
> 센서 브리지를 아직 안 붙인 것이다.

**어느 것이 이 빌드에서 되는지는 `probe_sensor_egress.py` 로 먼저 확인할 것.**
UDP 포트를 우리가 점유하면 같은 포트를 쓰는 ROS 브리지는 못 받는다.

### 실행 결과 (실측)

기본값(`--speed 42 --capture udp`)으로 R_KR_PG_KIAPI 에서 돌린 결과다.

| 항목 | 값 |
|---|---|
| 스폰 정확도 | 종방향 **+10.7 m** · 횡방향 −0.07 m (지정 10 m) |
| 기준선 대비 초기 횡편차 | +0.94 m (시뮬레이터가 스폰을 링크에 스냅한 만큼) |
| 총 주행거리 · 소요 | 468 m · **주행 45.5 s** (+ 접근·정차 유지 = 48.8 s) |
| 스테이지 시각 | SUSPECT 차선변경 14.0 s → PATROL 17.9 s(**3.9 s 뒤**) → 좌회전 32.5 s → 정차 45.5 s |
| 직진 실제 속도 | SUSPECT **41.9~42.1 km/h** · PATROL 41.8~42.0 km/h |
| 추종 품질 | 직진 구간 횡편차 **±0.10 m** · 전 구간 최대 0.92 m(좌회전) |
| 샘플 | 243개 · 평균 간격 **201.3 ms** (목표 200) |
| UDP 원본 | 카메라 2,907 · LiDAR 35,851 · GPS 997 · IMU 997 패킷 (약 77 MB) · **RADAR 0** — 레이더는 UDP 로 오지 않는다(위 rosbridge 절) |
| rosbridge | `/radar` 860 프레임 · **15.88 Hz** · 18.5 MB (다른 실행에서 1,616 프레임 / 15.95 Hz) |

간격은 목표 10 m 기준으로 이렇게 유지된다 (경로 호길이 기준).

| 구간 | 간격 |
|---|---|
| 직진(우측 차선) | **9.0~10.5 m** (평균 9.5) |
| 차선변경 | **9.5~10.0 m** (평균 9.6) |
| 직진(좌측 차선) | **9.5~10.2 m** (평균 9.9) |
| 좌회전 | **9.5~14.0 m** (평균 11.3) |
| 최종 감속 | 10.0~14.0 m (평균 12.8) |
| 정차 후 | **9.0~9.5 m** |

**전 구간 최소 9.0 m 다.** 최대 간격오차 4.0 m. 좌회전·최종 감속에서만 벌어지고
좁아지지는 않는다 — 벌어지는 쪽은 뒤차의 곡률 한계가 만드는 것이라(선행차가 이미
완만한 구간에 있고 뒤차는 아직 굽은 구간에 있다) 물리적으로 남는다. 좁아지는 쪽은
`--preview` 로 없앴다.

**출발 직후부터 10 m 가 유지된다.** 오차 특성 데이터로는 9~14 m 로 거리 범위가
어느 정도 있는 편이 오히려 쓸모 있다.

시나리오 길이는 **주행 45.5초**(총 48.8초)다. 좌회전 구간이 최소 반경 10 m 라
18 km/h 로 통과해야 하고 그 구간이 소요의 상당 부분을 차지하므로, 직진 속도를
더 낮추면 그만큼 늘어난다.

### 자주 쓰는 조합

```powershell
# 경로만 확인 (시뮬레이터 불필요)
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --dry-run

# 기본 - 주간, 42 km/h, UDP 4센서 + rosbridge 레이더
.\.venv\Scripts\python.exe scenarios\collect_suspect.py

# 야간 세트 (같은 경로·같은 속도로 한 번 더)
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --night

# GT 만 빠르게 (센서 원본 없이)
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --capture none --rosbridge-port 0

# 진출 차선으로 달리기 (지정 정차점은 대향 차선 중심선 위다)
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --final-offset -3.17

# 간격을 넓혀 카메라 화각에 SUSPECT 전체가 들어오게
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --gap 20

# 시뮬을 미리 켜 뒀을 때 (맵 로딩 대기 없음). id 와 키를 맞출 것
.\.venv\Scripts\python.exe scenarios\collect_suspect.py --no-start --patrol Ego
```

주간/야간 두 세트를 만들려면 `--night` 만 바꿔 두 번 돌린다. 경로와 속도
프로파일이 결정론적이라 두 주행의 궤적이 거의 같고, 그래서 조명 조건만 다른
비교쌍이 된다.

### 실측으로 확인된 주의점

| 항목 | 내용 |
|---|---|
| **Ego ID 는 `client_key` 스코프다** | `GetAllActorsState` 가 돌려주는 id 는 **조회에 쓴 `client_key` 에 따라 다르다.** 시뮬을 시작한 키로 조회하면 `ego_setting.ego_id` 로 준 값(`0`)이 나오고, 다른 키나 키 없이 조회하면 내부 이름 `Ego` 가 나온다. 스크립트는 항상 자기 키로 조회하므로 기본값 `--patrol 0` 이 맞다. 남의 세션에 `--no-start` 로 붙을 때는 `--patrol Ego` 와 `--client-key` 를 맞춰야 한다. 못 찾으면 **존재하는 id 목록을 함께 출력**한다 |
| **Ego 모델과 스폰 모델이 다르다** | `GetAvailableObject` 의 `ego_vehicle`(17종)과 `surround_vehicle`(14종)은 **목록이 다르다.** `2021_Hyundai_GV70` · `2021_Hyundai_GV70_Sensor` 는 ego 전용이라 SUSPECT 모델로 주면 `SpawnVehicle` 이 `NOT_FOUND_OPTION_NAME` 으로 거부한다. 그래서 `--suspect-model` 기본값은 `2021_Hyundai_G80` 이다. 스크립트가 실행 전에 양쪽 목록으로 검사해 경고한다 |
| **센서 중복 부착** | `sensor_revise.json` 이 이미 GUI 로 로드돼 있으면 센서 5개가 붙어 있다(sensor_id 1~5 = `m_SensorUniqueID`). 이 경우 `AddSensor` 를 **건너뛴다.** 구성 파일에 있는데 안 붙은 센서가 있으면 경고만 띄운다 |
| **RADAR UDP 포트** | `sensor_revise.json` 의 RADAR 만 `hostPort` 와 `destinationPort` 가 둘 다 `9090` 이다. `hostPort` 는 **시뮬레이터가 자기 송신 소켓으로 잡는** 포트라(`netstat` 으로 `Simulator.exe` 가 `127.0.0.1:9090` 과 LiDAR 의 `12368` 을 점유한 것을 확인했다) 두 값이 같으면 자기 자신에게 보내는 셈이고 수신은 0 이 된다. 다른 센서는 두 값이 다르다(카메라 10092→9092 · LiDAR 12368→2368 · GPS 10094→9094 · IMU 10195→9195). **MORAI 센서 설정에서 RADAR 의 `destinationPort` 를 9096 등으로 바꿔야 한다** — 스크립트에서 고칠 수 있는 문제가 아니라, 실행 시 경고만 띄운다. **다만 고쳐도 UDP 로는 오지 않는다**(위 ROS 절) |
| **`sensor_revise.json` 은 두 벌이다** | 스크립트가 읽는 것은 `scenarios/sensors/sensor_revise.json` 이지만 **MORAI 의 `LoadSensorFile` 이 읽는 것은 `<런처>\MoraiLauncher_Win_Data\SaveFile\Sensor\26.R1.H3\sensor_revise.json`** 이다. 실측에서 두 파일이 RADAR 의 `destinationPort` 한 줄만 달라서(repo 9096 · MORAI 9090) **엉뚱한 포트에서 25초를 듣고 "레이더가 죽었다" 고 오판했다.** 같은 디렉터리의 `sensor_revise_v2.json` 이 그 한 줄만 고친 판본이다. 포트를 바꿀 때는 **MORAI 쪽 파일**을 고치고, 라이브 상태는 `SensorInfo_<모델명>.json`(MORAI 가 갱신한다) 으로 확인할 것 |
| **`hostPort` 는 바인드할 수 없다** | 시뮬레이터가 배타 점유(`SO_EXCLUSIVEADDRUSE`)하므로 `SO_REUSEADDR` 로도 `WinError 10013` 이다. 그래서 `hostPort == destinationPort` 인 센서는 **전 포트 스윕으로도 관측되지 않는다** — 스윕 결과가 0 이어도 그 센서가 조용하다는 증거가 되지 못한다 |
| **GROUNDTRUTH 센서를 쓰지 않는 이유** | 이 센서는 PATROL 시점에서 **관측 가능한 객체 목록**(`ObjectStatus`: `id`·`type`·`name`·`heading`·`position`·`velocity`·`acceleration`·`size`)을 줘서, 화각·거리 안에 무엇이 보였는지를 알려주는 용도였다. 그런데 실측(26.R1 계열)에서 `SetSensorSetting` 이 `GT_SHAPE_CONE`·`GT_SHAPE_CYLINDER` × `filter` 유무 **4가지 모두** `Unknown error` 로 거부됐고, 화각·거리를 넣지 못하면 `GetSensorData` 는 **빈 목록만** 준다. 얻을 것이 없어 **부착 자체를 하지 않는다.** **SUSPECT 의 GT 정본은 `GetAllActorsState` 로 받는 `gt.csv` 다.** 대가로 "그 프레임에서 볼 수 있었는가"(가시성) 판정을 잃었다 — 레이더의 미탐이 성능 문제인지 화각 이탈인지는 화각을 직접 기하 계산해 근사해야 한다 |
| **`bounding_box.extent` 축 순서** | `(폭/2, 길이/2, 높이/2)` 다. 실측 — G80 의 `extent.y*2 = 4.995` 가 `GetVehicleSpec.length 4.995` 와 일치했고, `extent.x*2 = 2.138` 은 `width 1.91` 보다 컸다(사이드미러 포함). `gt.csv` 의 `sus_bbox_*` 는 이 값 그대로이고, **정확한 제원은 `meta.json` 의 `vehicle_spec`** 에 `GetVehicleSpec` 값으로 따로 남긴다 |
| **`SetAI` 가 거부된다** | 두 차량 모두 `Unknown error` 를 돌려준다. `soft` 호출이라 경고만 남기고 진행하며, 실측에서 **내장 AI 가 개입하지 않았다**(SUSPECT 가 기준선을 cte ±0.1 m 로 따라갔다). 무시해도 되는 경고다 |
| **스폰이 막히는 두 경우** | ① 같은 id 가 남아 있으면 `Unknown error` ② 스폰 지점에 다른 액터가 있으면 `NOT_CREATE_OBJECT`. `Simulation/Start` 는 클라이언트가 스폰한 액터를 **지우지 않으므로** 앞 실행을 `--keep` 으로 끝내면 다음 실행이 막힌다. 그래서 시작 전에 `DestroyAllActors(client_key)` 를 부르고(`--no-reset` 으로 생략), 스폰 지점 반경 `--spawn-clear`(기본 5 m) 안의 액터도 치운다. 다른 `client_key` 로 만든 액터는 지울 수 없으니 테스터 UI 로 지울 것 |
| **PATROL 프로파일 상한은 `--max-speed` 다** | PATROL 의 속도 프로파일 상한을 `--speed` 로 두면 선행차와 같은 속도에서 잠겨 **벌어진 간격을 좁히지 못한다** — 실측에서 23 m 에서 굳었다. PATROL 의 실제 목표는 간격 유지에서 나오므로, 프로파일은 '코너·정차가 허용하는 상한' 역할만 하도록 `--max-speed`(기본 80) 를 쓴다 |
| **속도 프로파일에 출발 램프를 넣지 말 것** | `speed_profile(launch=True)` 는 s=0 의 목표를 0 으로 놓는다. 이걸 제어 목표로 쓰면 **차가 출발하지 못한다** — 실측에서 순찰차가 그대로 서 있다가 내리막을 굴러 s 가 움직인 뒤에야 출발해 선행차와 100 m 가 벌어졌다. 제어는 `launch=False`(곡률 한계 + 역방향 감속만), `launch=True` 는 소요 시간 추정에만 쓴다. 그래서 `--a-acc` 는 추정에만 영향을 준다 |
| **MGeo 원본** | `morai/MGeoData/` 로 리포지토리에 커밋되어 있다. 그래도 해석이 끝난 `routes/kiapi_lc_left.json` 을 커밋해 두고 스크립트는 그 파일만으로 돈다 — `link_set.json` 이 맵당 최대 33 MB 라 매 실행마다 파싱할 이유가 없다. 원본을 읽는 것은 `mgeo_path.py --dump` 와 `mgeo/` 발췌 저장뿐이다 |
| **`GetSimulatorVersion` / `GetDataPath`** | 실측에서 빈 문자열을 돌려줬다. 실패로 보지 않는다 |

### 막혔을 때

| 증상 | 원인과 조치 |
|---|---|
| `PATROL(id=0) 가 … 나타나지 않았다` | 출력된 "현재 존재하는 차량 id" 를 보고 `--patrol <id>` 로 넘긴다. 남의 세션에 붙었으면 보통 `Ego` 다 (위 `client_key` 스코프 항목 참고) |
| `SpawnVehicle 거부됨: NOT_FOUND_OPTION_NAME` | SUSPECT 모델이 `surround_vehicle` 목록에 없다. 경고 줄에 찍히는 후보 중 하나를 `--suspect-model` 로 준다 |
| `차선변경 램프가 우측 차선 끝을 넘는다` | `--patrol-lc-shift` 또는 `--lc-length` 를 줄인다. 우측 차선은 차선변경 지정점 이후 120.7 m 뿐이다 |
| `스폰 지점이 기준선에서 2 m 넘게 떨어져 있다` | 경로 파일의 맵과 `--map` 이 다르거나, 시뮬레이터가 스폰을 다른 링크로 스냅한 것이다 |
| 정차점에 도달하지 못한 채 끝났다 | `--max-duration`(기본 120초) 에 걸린 것이다. `--dry-run` 의 예상 소요와 비교해 볼 것 |
| 횡편차(`cte`)가 계속 크다 | `--ld-gain` 을 낮춰 look-ahead 를 줄인다. 좌회전 구간에서 특히 커진다 |
| `경로 횡편차가 5.0 m 를 넘었다` 로 중단 | 제어 루프가 밀린 것이다. `--capture save`/`both` 를 쓰고 있으면 `udp` 로 돌린다. `meta.json` 의 `result.slow_ticks` 로 확인 |
| `제어 루프가 목표 20 Hz 를 못 지키고 있다` | gRPC 가 붐빈다. `--capture save` 를 끄거나 `--rate` 를 낮춘다 |
| 센서 원본이 안 모인다 | `probe_sensor_egress.py --stage save` / `--stage udp` 로 어느 경로가 되는지 먼저 가른다. `DEADLINE_EXCEEDED` 는 `SaveSensorData` 의 정상 동작이다 |
| `radar-5.bin` 이 없다 | **정상이다.** 레이더를 ROS 모드로 두면 시뮬레이터는 레이더의 UDP 소켓을 아예 열지 않는다(실측 — `netstat` 에서 `Simulator.exe` 가 GPS 10094·IMU 10195·LiDAR 12368 은 점유하는데 레이더의 9090 은 없다). 한 패킷도 못 받은 센서는 파일을 만들지 않으므로 `.bin` 이 생기지 않는다 — 레이더는 `sensor_capture/radar.jsonl` 을 볼 것. 요약에 `UDP radar-5: 0 패킷` 과 그 이유를 함께 띄운다 |
| rosbridge 수신이 0 건이다 | 대개 **수집기를 띄운 뒤에 Connect 를 누르지 않아서**다. MORAI 는 죽은 소켓을 스스로 되살리지 않는다(실측 10분간 0회). Sensor Properties 에서 **Disconnect → Connect** 를 한 번 누를 것. 그 다음 ① Sensor Network 가 `ROS` 인지 ② ROS Bridge Port 가 `--rosbridge-port` 와 같은지 확인한다 |

---

## `camera_to_video.py` — 카메라 덤프를 영상으로

```powershell
.\.venv\Scripts\python.exe scenarios\camera_to_video.py runs60908-163205-collect
```

`sensor_capture/camera-*.bin` 에서 JPEG 프레임을 꺼내 **MJPEG/AVI** 로 다시
담는다. 프레임이 이미 JPEG 이므로 재인코딩이 없는 무손실 변환이고, **외부 의존성이
없다** — 이 PC 에는 ffmpeg · OpenCV · Pillow · imageio 가 모두 없어서 표준
라이브러리만으로 RIFF/AVI 를 직접 쓴다.

| 옵션 | 하는 일 |
|---|---|
| (기본) | `video/<이름>.avi` + `video/frames.csv` |
| `--frames` | `video/frames/%06d.jpg` 로 프레임도 풀어 놓는다 |
| `--mp4` | H.264 MP4. ffmpeg 가 있으면 만들고, 없으면 **그대로 붙여 쓸 명령**을 출력한다 (`--frames` 포함) |
| `--fps` | AVI 프레임레이트 고정. 기본은 실측 평균 간격에서 구한다 |
| `--no-avi` | AVI 를 만들지 않는다 (프레임/MP4 만) |

## 실측 결과

`runs/20260908-163205-collect` (48.8초 주행) 기준.

| 항목 | 값 |
|---|---|
| 입력 | `camera-4.bin` 33.2 MB · 패킷 2,907개 |
| 걸러낸 것 | 카메라(`MOR`) 503 · 기타(`#CollisionData$`) 2,404 |
| 복원 프레임 | **498개** (분할 프레임 5쌍 이어붙임 · 버린 것 0) · 640×480 |
| 프레임 간격 | 평균 100.0 ms (최소 38 · 최대 164) → 10.00 fps |
| AVI | 27.9 MB. **Windows 가 640×480 · 00:00:49 로 인식**하는 것을 확인했다 |

> **왜 MP4 가 기본이 아닌가.** MJPEG 은 AVI 에서 가장 널리 재생되고 규격이 단순해
> 표준 라이브러리만으로 정확히 쓸 수 있다. MP4 에 MJPEG 을 담으면 플레이어 지원이
> 고르지 않고, H.264 로 바꾸는 것은 **재인코딩**이라 인코더(= ffmpeg)가 반드시
> 필요하다. 화질 손실도 생긴다 — 오차 분석용 원본으로는 AVI 쪽이 맞다.

> **영상의 재생 시각을 데이터 정렬에 쓰면 안 된다.** AVI·MP4 는 고정
> 프레임레이트인데 실제 프레임 간격은 38~164 ms 로 흔들린다. 정렬의 정본은 같이
> 나오는 `frames.csv` 의 `epoch_us` 이고, 이 값은 `gt.csv` 의 `t_sim_us` 와 같은
> 시계다(실측 확인).

`frames.csv` 는 `frame,epoch_us,t_rel_s,dt_ms,bytes` 5열이다.

---

# `mgeo_path.py` — MGeo 링크 기하로 주행 기준선 만들기

```powershell
.\.venv\Scripts\python.exe scenarios\mgeo_path.py --preview     # ASCII 로 확인
.\.venv\Scripts\python.exe scenarios\mgeo_path.py --dump        # routes/*.json 갱신
```

`follow_drunk.py` 는 스폰 지점의 heading 으로 직선 기준선을 깔았고, 곡선에서 도로를
벗어나는 것이 그 방식의 한계였다. 이 모듈은 `link_set.json` 의 링크 좌표를 이어
붙여 실제 차로 중심선을 만든다. 제공하는 것은 `Polyline`(호길이 인덱싱 · heading ·
곡률 · 투영), `hermite`(끊긴 구간 접선 보간), `smoothstep`, `speed_profile`,
`preview` 이고, 시나리오별 경로는 명시적으로 적어 둔다.

`--preview` 출력 예 (`#` 주행 경로 · `·` 우측 차선 · `:` 좌측 차선):

```
  우측 차선   269.2 m   차선변경 지정점 s=148.5 m
  좌측 차선   323.7 m   좌회전 지정점  s=214.5 m
  차로 간격 3.38 m · 좌회전 이후 보간 구간 17.09 m
  주행 경로   468.2 m  (차선변경 148.5→188.7 m · 좌회전 359.2 m · 정차 468.2 m)
  최대 곡률 0.0996 /m (반경 10.0 m) → 횡가속 3.0 m/s² 기준 통과 속도 20 km/h
    정속 45 km/h → 예상  45.6 s (코너 최저 18 km/h)
    정속 60 km/h → 예상  39.4 s (코너 최저 18 km/h)
```

### `kiapi_lc_left` 경로를 이렇게 이어 붙인 이유

| 구간 | 링크 | 근거 |
|---|---|---|
| 우측(2)차선 | `A219AR140196` → `140062` → `140204` → `140086` → `140214` | 스폰점에서 시작. `140214` 는 차선변경 램프가 얹힐 여유(+30.1 m) 확보용 |
| 좌측(1)차선 | `A219AR140085` → `140212` → `140088` → `140226` | `140086.left_lane_change_dst_link_idx` 가 `140085` 다. 두 차선 간격은 전 구간 3.37~3.46 m |
| 좌회전 이후 | Hermite 17.09 m → `A219AR140014` **역방향** | 아래 참고 |

1. **정차점 ④ 는 `A219AR140014` 중심선에서 0.87 m** 인데, 이 링크는 교차로로
   올라오는 **진입 링크**다. 링크 그래프상 스폰 링크에서 여기로 오는 경로는 없다
   (Dijkstra 로 확인). 그래서 역방향으로 순회한다. 시뮬레이터 라우터가 아니라
   우리가 기준선을 만들기 때문에 가능하다.
2. `A219AR140226`(좌회전) 끝 (393.39, −752.06) 과 `A219AR140014` 역방향 시작
   (386.66, −767.77) 사이 **17.09 m 가 MGeo 에 없다.** 출구 216.19° · 진입 255.49° 로
   접선이 이어지는 좌곡선이므로 Hermite 로 잇는다. 직선으로 이으면 그 지점에서
   조향이 튄다.
3. `A219AR140017` 은 `140226` 의 유일한 후속 링크지만(출구 255.34° — `140014` 진입과
   0.15° 차) `A219AR140014` 와 **3.17 m 떨어진 평행 차선**이고 18.5 m 뒤 dead-end 다.
   즉 진출 차선의 앞부분만 모델링되어 있다. 넣으면 `140014` 로 옮겨 탈 때 3.17 m
   횡점프가 생기므로 쓰지 않는다.
4. 결과적으로 마지막 구간의 기준선은 대향 차선 중심선이다. 지정된 정차점이 그
   선에서 0.87 m 라 실제 주행 궤적과 일치하지만, 올바른 차선으로 달리려면
   `--final-offset -3.17` 을 준다. 그 도로에 대향 차량은 없다.

`routes/*.json` 은 좌·우 차선 폴리라인을 그대로 담는다(0.5 m 간격). 차선변경 램프는
차량마다 시작 위치가 달라 실행 시점에 합치기 때문에, 파일에는 굳혀 넣지 않는다.

---

## `probe_sensor_egress.py` — 센서 원본이 어떤 경로로 나오는지

```powershell
.\.venv\Scripts\python.exe scenarios\probe_sensor_egress.py --target 127.0.0.1:7789 --ego Ego
```

실행 중인 시뮬레이터에 **붙기만** 한다. `Simulation/Start` · `Stop` 은 부르지 않는다.

| 단계 | 무엇을 가르는가 |
|---|---|
| 1 정보 | 붙어 있는 센서 목록·id, `GetDataPath`, 차량 네트워크 프로토콜 등록. `--add-sensors` 면 구성 파일 위치로 부착도 시도 |
| 2 구성파일 | `LoadSensorFile` 에 후보 이름들을 넣어 보고 센서 목록이 바뀌는지. **센서 구성을 갈아치우므로 `--stage file` 로만 실행된다** (`all` 에서 제외) |
| 3 파일저장 | `SetSensorCaptureMode(on)` + `SaveSensorData(file_dir)` 전후로 디렉터리를 비교해 **파일이 실제로 생기는지**. 끝나면 캡처 모드를 되돌린다. 실측에서 이 단계가 `SetSensorCaptureMode`=`UNIMPLEMENTED` · `SaveSensorData`=`DEADLINE_EXCEEDED` 인데도 **PNG 3개가 생긴 것**을 잡아냈다 — RPC 응답만 보면 "안 된다" 로 오판한다 |
| 4 UDP | `sensor_revise.json` 의 `destinationPort`·`hostPort` 를 바인드해 패킷 수·초당 개수·머리 24바이트를 찍는다. 실측 — `destinationPort` 로만 오고 `hostPort` 는 조용하다 |
| 5 GT | `GetSensorData` 가 GROUNDTRUTH 센서에서 객체 목록을 주는지. 첫 항목을 그대로 출력 |

마지막에 `collect_suspect.py` 에 넘길 `--capture` 값을 찍어 준다.

원격 시뮬레이터(`--target` 이 루프백이 아님)에서는 3단계 파일이 그쪽 디스크에
생기므로 여기서 확인할 수 없다. 그 경우 판정을 보류하고 경로만 알려 준다.

4단계는 우리가 포트를 점유한다. 같은 포트를 쓰는 ROS 브리지가 있으면 그동안 못
받으므로, 브리지를 함께 돌리는 중이면 `--stage` 로 다른 단계만 실행할 것.

---

## `disturb_lab.py` — 이상주행 주입 실험실

Ego **1대**를 KIAPI 차로를 따라 계속 주행시켜 놓고, 브라우저에서
`SetVehicleDisturbance` · `SetVehicleFaultInjection` 을 쏴서 반응을 본다.
"교란 메시지가 실제로 무엇을 어떻게 흔드는가" 를 손으로 확인하는 것이 목적이다.

```powershell
cd C:\Users\SSAFY\workspace\S15P21A205\tools\morai-grpc-tester
.\.venv\Scripts\python.exe scenarios\disturb_lab.py --target 127.0.0.1:7789
```

브라우저가 `http://127.0.0.1:8810/` 로 열린다. 센서는 붙이지 않는다.

### 왜 ControlVehicle 과 교란 메시지를 같이 보내도 되는가

`SetVehicleDisturbance` · `SetVehicleFaultInjection` 은 **우리가 보내는
`ControlVehicle` 페이로드를 고쳐 쓰지 않는다.** 시뮬레이터 내부 상태를 세팅할 뿐이고,
교란을 실제로 더하는 주체는 시뮬레이터다. 그래서 주행 스레드는 교란이 걸려 있든
말든 정상 주행만 20 Hz 로 계속 지령하고, 화면에서 보이는 이탈은 전부 시뮬레이터가
만든 것이다 — 이 구조가 곧 실험의 기준선이다.

| 메시지 | 성격 | 보내는 방식 |
|---|---|---|
| `ControlVehicle` | 매 틱 지령 | **주기** (`--rate`, 기본 20 Hz) |
| `SetVehicleDisturbance` | 입력단 펄스 | **이벤트 1회** — `duration` 초 뒤 스스로 끝난다 |
| `SetVehicleFaultInjection` | 부품 고장 | **상태 토글** — 한 번 걸면 유지된다 |

`SetVehiclePathOffset` 은 여기에 없다. 시뮬레이터가 경로를 따라 몰 때 그 경로를
옆으로 미는 값이라, `ControlVehicle` 로 직접 조향하는 이 실험실에서는 효과가 없다.

### 스폰 지점이 차로와 반대 방향이다 (중요)

지정된 스폰 자세 `yaw 132.767°` 는 그 지점 MGeo 링크(`A219AR140104`) 의 진행방향
`-47.79°` 와 **179.4° 어긋난다.** 즉 차는 일방통행 다차로를 역방향으로 바라보고 선다.

yaw 규약이 틀린 것이 아니다 — 이미 검증된 다른 스폰(S15P21A205-47, `yaw 131.932°`)은
같은 방법으로 그 지점 링크 heading `140.62°` 와 8.7° 안에 들어온다. 이번 좌표만
반대인 것이다.

차가 바라보는 쪽이 곧 주행 방향이므로, 기준선도 **링크를 역순으로** 이어 만든다.
`mgeo_path.py` 가 기존 시나리오의 마지막 구간에서 쓴 것과 같은 방법이다 — 시뮬레이터
라우터가 아니라 우리가 기준선을 만들기 때문에 가능하다. KIAPI 는 시험장이라 대향
차량이 없다.

이렇게 만든 체인은 이런 모양이다.

```
링크 21개 · 총 3691.3 m · 링크 간 이격 최대 0.000 m · 완전한 폐루프
시작 heading 132.06°  (스폰 yaw 132.767° 대비 -0.71°)
스폰 지점의 기준선 상 위치 s = 4.00 m · 횡편차 +0.03 m
최대 곡률 0.0259 1/m (반경 39 m) → 그 코너의 속도 한계 35.4 km/h
```

**폐루프라 끝이 없다.** 한 바퀴를 돌면 `s` 가 되감기고 랩 수가 올라간다. 링크 목록을
손으로 적어 넣지 않고 `build_lane_loop()` 가 매 실행마다 MGeo 에서 찾는다 — 스폰
좌표를 바꾸면 그 지점의 차로를 다시 따라간다.

### 제어

- **횡방향** — 차로 중심선에 대한 pure-pursuit. 전방주시거리는
  `--lookahead + --lookahead-k × 속도(m/s)` 로 속도에 따라 늘어난다.
- **종방향** — `THROTTLE` 폐루프(`simlib.SpeedLoop`). 이 빌드는 `SPEED` 와
  `ACCELERATION` 을 무시한다. 목표 속도는 앞쪽 `--curve-preview` m 의 곡률로
  `v ≤ sqrt(--a-lat / κ)` 까지 깎인다. 이게 없으면 반경 39 m 코너에서 튕겨 나간다.

자전거 모델로 검증한 추종 성능 (`--dry-run`):

| 목표 속도 | 주행 | 횡편차 최대 / rms | 실제 평균 속도 |
|---|---|---|---|
| 40 km/h | 240 s | 0.17 / 0.02 m | 39.9 km/h |
| 50 km/h | 600 s · 2바퀴 8122 m | 0.20 / 0.03 m | 48.7 km/h |
| 60 km/h | 240 s | 0.20 / 0.04 m | 52.0 km/h |

평균이 목표보다 낮은 것은 코너에서 곡률 제한이 걸리기 때문이다. 폐루프 이음매
(`s` 가 3691 → 0 으로 되감기는 지점)에서도 횡편차가 튀지 않는 것을 2바퀴 주행으로
확인했다.

### 화면

왼쪽은 텔레메트리(속도·목표·횡편차·조향·throttle/brake·랩)와 3691 m 루프 위의 차량
위치다. 횡편차가 1.5 m 를 넘으면 차량 표시가 빨개진다. 오른쪽은 두 메시지의 입력
폼이고, 필드마다 무슨 값인지·열거값 하나하나가 무슨 뜻인지 화면에 적혀 있다.
`fault_subclass` 목록은 고른 `fault_class` 에 속한 것만 나온다(번호대가
`1xx=TIMING · 2xx=DATA · 3xx=HARDWARE` 로 갈린다). `control` · `tire` · `sensor` 는
`repeated` 라 `+ 항목 추가` 로 여러 개를 한 번에 걸 수 있다. 보낸 메시지 전문과
시뮬레이터 응답은 그대로 로그에 남는다.

프리셋 버튼: 급제동 · 급조향 · 급가속 · 사이드브레이크 · 조향 먹통 · 조향 값 고착 ·
조향 지연 · 제동 소실 · 앞좌 타이어 펑크.

> **고장 해제는 확인되지 않았다.** MORAI 에 전용 Clear RPC 가 없어서, `해제 시도`
> 버튼은 같은 `type` 에 항목을 비워 보낸다. 이게 실제로 되돌리는지는 시뮬레이터에
> 붙여서 확인할 것. 안 되면 `스폰 위치로`(= `SetTransform`) 를 누르는 편이 확실하다.

### 옵션

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--target` | `127.0.0.1:7789` | 시뮬레이터 gRPC 주소 |
| `--client-key` | `disturblab` | 정리 단계가 이 키로 만든 액터만 지운다. 팀원과 다르게 잡을 것 |
| `--dry-run` | — | 시뮬레이터에 붙지 않고 자전거 모델로 돈다. 경로와 UI 확인용 |
| `--map` | `R_KR_PG_KIAPI` | 맵 이름 |
| `--ego` | `0` | Ego id |
| `--pos` / `--rot` | `927.59,-1029.25,0.5` / `0.278,-0.277,132.767` | 스폰 위치·자세 |
| `--speed` | `40` km/h | 목표 속도. UI 에서도 바꾼다 |
| `--rate` | `20` Hz | 제어 주기 |
| `--a-lat` | `2.5` m/s² | 코너 허용 횡가속도. 키우면 코너를 빨리 돈다 |
| `--lookahead` / `--lookahead-k` | `6` m / `0.7` | 전방주시거리 하한과 속도 비례분 |
| `--port` | `8810` | UI 포트 (테스터 `app.py` 의 8800 과 겹치지 않게) |
| `--no-start` | — | 이미 실행 중인 시뮬에 붙는다 |
| `--keep` | — | 끝나도 차량·시뮬을 지우지 않는다 |

`--dry-run` 의 자전거 모델은 **MORAI 가 교란을 어떻게 처리하는지를 흉내 낸 것이
아니다.** 버튼을 눌렀을 때 화면이 어떻게 움직이는지 보려고 그럴듯하게 반응만
시킨다. 실제 거동은 시뮬레이터에 붙여서 확인할 것.

---

## `simlib.py` — 공유 계층

`collect_suspect.py` · `probe_sensor_egress.py` 가 함께 쓰는 gRPC 계층이다. 실측으로
알아낸 것들(`THROTTLE` 만 먹힘 · `velocity` 는 km/h · `AUTO_MODE` 는 외부 지령 무시 ·
스폰 직후 물리/일시정지 처리 · `steer` 는 rad)을 한곳에 모아 새 시나리오가 같은 함정을
다시 밟지 않게 하는 것이 목적이다. `Sim` · `SpeedLoop` · `wait_ready` · `wait_for` ·
`activate` · `verify_one` · `diagnose` · `vehicle_spec` · `pure_pursuit` 를 제공한다.

`follow_drunk.py` 는 이 모듈보다 먼저 작성되어 같은 코드를 자체적으로 갖고 있다.
동작이 검증된 스크립트를 건드리지 않으려고 그대로 두었다 — 정리하려면 별도 작업으로
`follow_drunk.py` 를 `simlib` 로 옮기면 된다.

---

## 관련 문서

- [테스터 README](../README.md) — 브라우저 UI, 디스크립터 소스, 메시지 설명
- [3.10 이상주행 차량 시나리오](../../../docs/spec/10-NPC시나리오.md) — 거동 모델 설계 원칙, 정답 라벨
- [3.4 토픽 인터페이스 ICD](../../../docs/spec/06-토픽인터페이스ICD.md) — 단위 규약 (km/h vs m/s, rad vs deg)
- [Jira S15P21A205-47](https://ssafy.atlassian.net/browse/S15P21A205-47) — `collect_suspect.py` 의 요구사항
