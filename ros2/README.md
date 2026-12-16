# ros2 — 차량 SW (ROS 2 Humble)

> **현재 상태 (2026-09-25)**
> 계획했던 패키지가 **전부 만들어져 있다**(`eagleeye_dataset` 제외) — 아래 구조에 `[있음]` 으로 적었다.
> 기능은 **순찰 · 추적 · 관제 연동이 실주행으로 확인**됐고, AI 판별은 점수까지 붙었다([§AI](#ai-판별-연동)).
> `eagleeye_msgs` 는 **이 리포 경로(한글 포함)에서 빌드되지 않는다** — [eagleeye_msgs/README.md](eagleeye_msgs/README.md).
> 한 번에 띄우기는 [`eagleeye_bringup`](eagleeye_bringup/README.md) 의 `eagleeye.launch.py` 하나다.
> 통합 실행은 **KIAPI 순환 코스(21링크 3691 m)로 검증한다** — K-City 는 아래 경고 참고.
> 또한 아래에서 인용하는 `docs/spec/` 명세는 **개정 중이라 근거로 쓰지 않는다.**
> 확정된 사실은 [`reference/morai_standard/README.md`](reference/morai_standard/README.md) 의 실측값을 따른다.

> ⚠️ **HD맵(MGeo)이 두 벌이고 K-City 가 서로 다르다.**
> 경로 생성은 `ros2/data/MgeoData`(무시 대상 · 188 MB)를 1순위로, 리포에 추적되는
> `morai/MGeoData` 를 2순위로 읽는다([`eagleeye_common/route.py`](eagleeye_common/eagleeye_common/route.py)).
> KIAPI 는 두 벌이 **바이트까지 같지만**(274링크 · md5 `8e5ef75e`),
> **K-City 는 257링크 대 280링크로 다르다.** 어느 쪽이 시뮬과 맞는지 확인하지 않았으므로
> **K-City 로 옮기기 전에 반드시 맞춰 볼 것** — 안 맞으면 코스가 조용히 틀어진다.
> 새로 clone 하면 `ros2/data/MgeoData` 가 없어 2순위로 도는데, KIAPI 는 같으니 문제없다.


순찰차의 인지 · 판단 · 제어 · 관제 연동과 이상주행 시나리오를 담당하는 ROS 2 워크스페이스. 워크스페이스는 하나지만 **§2.2의 PC-B(로직·오케스트레이션)와 PC-C(인지·AI) 두 대에서 나눠 실행하는 것이 목표다.**

## 환경

**노드 · 토픽 · 연결을 한 장으로 — [노드구성-한눈에.md](노드구성-한눈에.md)**

**[TROUBLESHOOTING.md](TROUBLESHOOTING.md) 에 실행 절차와 문제 해결이 정리돼 있다.**
연결 상태는 한 줄로 진단된다 — 리포 루트에서 `bash ros2/scripts/check_sim_link.sh`


| 항목 | 값 |
|---|---|
| ROS | ROS 2 Humble (Ubuntu 22.04) — PC-B · PC-C |
| Python | 3.10 |
| 시뮬레이터 | MORAI SIM **26.R1.H3** (팀 전원 동일 버전 고정, PC-A) |
| `ROS_DOMAIN_ID` | **0** (`~/.ros_env` 의 팀 표준값. SIM 과 ROS 2 노드가 같은 도메인이어야 토픽이 보인다) |
| `RMW_IMPLEMENTATION` | **`rmw_cyclonedds_cpp`** — 3대 모두 동일해야 한다 |
| 시계 동기 | chrony, PC-A·B·C 오차 **< 1 ms** (게이트 G-D) |

멀티캐스트가 막힌 스위치에서는 디스커버리가 실패한다. CycloneDDS 유니캐스트 피어 고정·수신 버퍼 설정은 [§2.4-(8)](../docs/spec/03-ROS버전결정.md).

## 패키지 구조

`[있음]` 은 실재하는 패키지, `[계획]` 은 아직 만들지 않은 것이다. 실재하는 패키지는
별도 `src/` 없이 `ros2/` 바로 아래에 있다.

```
eagleeye_ws/src/
├── eagleeye_msgs/         # [있음] 커스텀 메시지 — 양 팀 공용, 변경 시 양 팀 리뷰 필수
├── eagleeye_common/       # [있음] 공용 모듈 — 순찰 경로 · 방향지시 구간 · pose 변환 · DDS 번호 (노드 없음)
├── eagleeye_perception/   # [있음] 센서 브리지 · 인지 노드     (지금은 PC-B)
├── eagleeye_decision/     # [있음] 판단 노드 — PATROL · ABORT · RETURN (위험도 · OBSERVE 이후는 계획)
├── eagleeye_control/      # [있음] 제어 노드 — 판단 노드의 지령(mode)을 따른다
├── eagleeye_morai_io/     # [있음] 전송 경계 — 제어 명령 송신 · 제어권 · 참값 정규화
├── eagleeye_video_bridge/ # [있음] ROS 카메라 입력 검증 · GStreamer H.264/WHIP 송출
├── eagleeye_anomaly/      # [있음] AI 이상 점수 노드 — **AI팀 소유**(우리는 안 고친다)
├── eagleeye_comm/         # [있음] 관제 연동 — Socket.IO · REST · 명령 멱등
├── eagleeye_scenario/     # [있음] 이상주행 시나리오 · 참값 기록 — **팀원 소유**(읽기·실행만)
├── eagleeye_dataset/      # [계획] 참값 생성 · 규칙 탐지 · 데이터셋 기록 (A 프로파일)
└── eagleeye_bringup/      # [있음] 프로파일 launch · 통합 launch · 실행 스크립트
```

- **별도 VM이나 워크스페이스는 필요하지 않다.** PC-B와 PC-C가 같은 워크스페이스를 빌드하고 각자 담당 노드만 띄운다. PC를 나눈 이유는 노드 구조가 아니라 **GPU VRAM 8GB 제약**이므로, GPU를 쓰지 않는 노드는 전부 PC-B에 모은다. 지금 있는 노드(브리지·인지·판단·제어)는 GPU를 쓰지 않아 **전부 PC-B**에서 돈다 — PC-C는 `eagleeye_anomaly` 가 생길 때 갈라진다.
- 상위 노드(제어 · 판단)는 `morai_msgs` / `morai_ros2_msgs`를 직접 import하지 않는다. 제어 명령 · 참값 · gRPC 는 **`eagleeye_morai_io`** 가 SI 단위(m/s, rad)로 정규화해 내부 토픽으로 올린다 ([§2.4-(7)](../docs/spec/03-ROS버전결정.md)).
  - 예외는 센서 쪽이다. 브리지가 GPS · 레이더를 MORAI 센서 타입(`GPSMessage` · `RadarDetections`) 그대로 재발행하고 인지의 `morai_sensors.py` 하나가 그 타입을 안다 — 나머지(IMU · LiDAR · 카메라)는 표준 `sensor_msgs` 다. 카메라·LiDAR는 대역폭 때문에 PC-C가 PC-A에서 직접 구독한다 ([§2.2.1-(b)](../docs/spec/02-아키텍처.md)).
  - 순찰 경로 · pose 변환 · DDS 번호는 [`eagleeye_common`](eagleeye_common/README.md) 이 한 벌로 갖고, 제어 · 판단 · 경계 · 인지가 그것만 의존한다.
- **관측 대상 차량은 gRPC 로 몬다.** 관측 대상 차량(Ego #2)은 **gRPC `Actor/ControlVehicle`** (2026-09-09 확정). 명세에 적혀 있던 UDP `TrajectoryTrackingCmd` 는 쓰지 않는다.
  - 순찰차(Ego #1)도 gRPC 로 몬다. 제어 노드는 `/control/cmd` 만 내고 [`eagleeye_morai_io`](eagleeye_morai_io/README.md) 가 `ControlVehicle` 로 보내며, ROS 2 `/ctrl_cmd` 는 관측·기록용으로 함께 발행한다. `ctrl_cmd_0` → `/ctrl_cmd` 리맵이 필요한 것은 참고 코드 [`reference/morai_standard`](reference/morai_standard/README.md) 쪽이고, 우리 `morai_io_node` 는 `/ctrl_cmd` 로 바로 발행한다(`topic.ctrl_cmd`).
  - 정상·이상 주행 모두 `tools/morai-grpc-tester/scenarios/follow_drunk.py` 의 `--severity` 하나로 만든다(0 이 정상). 관측 대상 차량을 서로 다른 전송으로 만들면 판별기가 주행 행동이 아니라 생성기 흔적을 학습한다.

## 실행 — 조건 분기가 아니라 launch 조합

아래는 **명세의 3대 배치 형태다.** 지금 한 PC 에서는 [`eagleeye_bringup/scripts/bringup.sh`](eagleeye_bringup/README.md) 가 DDS 환경 · 사전 점검을 맞춘 뒤 같은 launch 를 부른다(`dataset` 프로파일은 아직 없다).
`common`은 항상 뜬다. 여기에 `patrol`(순찰 시연) 또는 `dataset`(데이터셋 생성)을 얹는다. 코드에 `if scenario == "A"` 분기를 두지 않는다.

```bash
# B · 순찰 시연
PC-C $ ros2 launch eagleeye_bringup perception.launch.py profile:=patrol
PC-B $ ros2 launch eagleeye_bringup common.launch.py
PC-B $ ros2 launch eagleeye_bringup patrol.launch.py

# A · 데이터셋 생성 (runner가 자동 수행 — §7.3)
PC-C $ ros2 launch eagleeye_bringup perception.launch.py profile:=dataset
PC-B $ ros2 launch eagleeye_bringup common.launch.py
PC-B $ ros2 launch eagleeye_bringup dataset.launch.py
```

프로파일별 활성 노드는 [§3.3-(2)](../docs/spec/05-ROS패키지구조.md). 배치 실행기 `runner`는 ROS 그래프 밖의 Python 프로세스이므로 이 워크스페이스에 두지 않는다 ([§7.3](../docs/spec/17-테스트계획.md)).

### 한 PC 에서는 이 한 줄이다

```bash
ros2 launch eagleeye_bringup eagleeye.launch.py \
    map_name:=R_KR_PG_KIAPI backend_url:=https://j15a205.p.ssafy.io comm:=true
```

| 자주 쓰는 인자 | 뜻 |
|---|---|
| `comm:=false` | 관제 연동을 끈다. **시험 뒤 되돌릴 것** — 안 켜면 관제 명령(순찰 시작·종료)이 안 먹는다 |
| `anomaly:=true` + `anomaly_checkpoint:=<.pt 절대경로>` | AI 이상 점수 노드를 같이 띄운다 |
| `ai_alpha:=<0~1>` | 비우면 `decision.yaml` 기본값(0.8). 아래 참고 |
| `video:=false` | 영상 송출을 끈다 |

`EAGLEEYE_INTERNAL_TOKEN` 은 환경변수로만 준다. `backend/.env` 의 키 이름이
**`INTERNAL_TOKEN`** 이라 그대로는 안 잡힌다 — 띄울 때 옮겨 담아야 한다.

## AI 판별 연동

AI 노드([`eagleeye_anomaly`](eagleeye_anomaly/) · AI팀 소유)는 **점수만** 내고, 의심 확정 판단은
판단 노드가 한다 — `final = α·룰 + (1−α)·100·AI점수` → OBSERVE 25 · REPORT 65.

| 것 | 값 | 왜 |
|---|---|---|
| AI 가 보는 토픽 | **`/perception/tracks_ai`** | 계약이 5 Hz 인데 제어용 `/perception/tracks` 는 20 Hz 다. 인지가 **센서 프레임마다 한 번** 내는 쪽을 런치에서 remap 한다(`anomaly_tracks_topic`) |
| 그 토픽의 시각 | **센서 헤더 시각** | 도착 시각으로 내면 지터가 99~351 ms 라 AI 가 창을 버린다 |
| `ai.alpha` | **0.8** | 정상 주행 차량의 AI 점수가 중앙 0.617 로 나와(모델 미보정) 더 낮추면 지나가는 차가 전부 관찰 대상이 된다. [decision.yaml](eagleeye_decision/config/decision.yaml) 주석에 α별 표 |
| 근거 코드 | 룰이 낸다 | AI 는 `UNKNOWN` 만 내고 그건 세지 않는다. 확정은 룰 코드 2종으로 열린다 |

> **α 0.8 에서는 AI 점수만으로 추적이 안 걸린다.** `0.8·룰 + 0.2·100·점수` 이므로 AI 가 1.0 을
> 내도 20점이고, OBSERVE(25)를 넘으려면 **룰이 최소 5점**은 내야 한다. 즉 **대상이 실제로
> 이상주행을 해야 한다**(차선 밟기 12 · 차선 넘기 22 …). 시연도 그 그림이 맞다.
>
> 주행 자체를 시험할 때처럼 **트리거만 강제로 열고 싶으면** 가짜 발행기와 낮은 α 를 같이 쓴다 —
> `ai_alpha:=0.2` + `eagleeye_decision/scripts/fake_anomaly.py`. **운영 기본값으로 쓰지 말 것**
> (그 값이면 지나가는 정상 차량도 전부 관찰 대상이 된다).

## 주행을 눈으로 · 숫자로 확인하기

스택이 떠 있는 상태에서 **주행 종류를 하나씩** 돌려 본다. 노드를 띄우거나 죽이지 않는다 —
지금 돌고 있는 그 스택을 그대로 잰다. DDS 는 auto 로 띄운다(고정 인덱스는 스택이 쓴다).

| 도구 | 하는 일 |
|---|---|
| [`scripts/drive_scenarios.py`](scripts/drive_scenarios.py) | **재는** 쪽. 순찰 · 급제동 · 추종 · 차선변경 · 추월 · 회피 · 추적 · 통합을 돌리고 통과/실패를 숫자로 낸다 |
| [`scripts/demo_cuts.py`](scripts/demo_cuts.py) | **찍는** 쪽. 컷마다 카운트다운을 세고 한 사건만 만든다. 보행자가 배우로 들어간다 |

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///tmp/dds_auto.xml
python3 ros2/scripts/drive_scenarios.py --list      # 시나리오 목록
python3 ros2/scripts/drive_scenarios.py --all       # 전부 돌리고 표로
python3 ros2/scripts/demo_cuts.py 보행자            # 시연 한 컷
```

측정은 **로그 문자열이 아니라 토픽으로** 한다(`/decision/state` · `/decision/target` ·
`/control/cmd` · `/control/lane_change_request` · `/perception/pose`). 앞차 위치만 gRPC 로
묻는다 — 토픽에 없고, 그게 있어야 「실제로 앞질렀는가 · 스쳤는가」를 잰다.

> **추적은 가짜 AI 없이는 안 열린다.** α 0.8 에 AI 점수 0 이면 REPORT(65)를 열려고 룰이
> 81 을 10 s 버텨야 한다 — 가벼운 사행으로는 안 된다. `--fake-ai 0.9` 로 켠다.

## 명세에서 일부러 벗어난 것

실주행에서 명세대로 하면 오히려 목적을 못 이루는 곳이 있어 바꿨다. **ICD 97 에 옮겨 적을 것.**

| # | 명세 | 우리 | 왜 |
|---|---|---|---|
| SAFE-02 | 갭 25 m · THW 1.5 s | **모드별** — 순찰 5 m · 0.4 s / 추적 2 m · 0.2 s (2026-09-25) | 목표 차간이 순찰 8 m · 추적 4 m 라 명세대로면 내내 위반이다 |
| SAFE-05 | 대상 소실 5 s → ABORT | **순찰 복귀**(정지 안 함) | 서면 다시 못 따라간다. 한 주행에 11회 되풀이됐다 |
| SAFE-06 | 관찰 뒤 차로 변경 1회 초과 → 추종 포기 | **추적·인계에서는 제한 없음** | 차로를 두 번 바꾸며 달아나는 차를 그 자리에서 놓는다 |
| 차간 | 25 m · THW 2.0 s | 순찰 8 m · 0.6 s / 추적 4 m · 0.3 s (2026-09-25) | 명세대로면 대상을 놓친다 |
| AI α | 명시 없음 | **0.8** (실측으로 결정) | 위 [§AI](#ai-판별-연동) |

## 담당

시뮬 A(MORAI 환경·센서·이상주행 시나리오, 3대 네트워크·시계 동기) / 시뮬 B(판단·제어 노드) / 시뮬 C(comm_node) / AI팀(`eagleeye_anomaly`, 1~2주차 `eagleeye_scenario`·`eagleeye_dataset`)

## 관련 명세

**아래 문서는 개정 중이다. 판단 근거로 인용하지 말 것.**


- [토픽 인터페이스 ICD](../docs/spec/06-토픽인터페이스ICD.md) — 토픽·메시지·QoS. ~~UDP `TrajectoryTrackingCmd`~~ 항목은 폐기(위 참고)
- [시스템 아키텍처](../docs/spec/02-아키텍처.md) — 3대 물리 배치, 전송 계층·머신 간 링크(§2.2.1)
- [ROS 패키지 구조](../docs/spec/05-ROS패키지구조.md) · [ROS 버전 결정 근거](../docs/spec/03-ROS버전결정.md) — 실행 프로파일, 게이트 G-A~G-E, 멀티머신 설정
- 노드별 명세: [인지](../docs/spec/07-인지노드.md) · [판단](../docs/spec/08-판단노드.md) · [제어·관제연동](../docs/spec/09-제어-관제연동.md) · [이상주행 시나리오](../docs/spec/10-NPC시나리오.md)
- [안전 규칙 · 성능 예산](../docs/spec/11-안전규칙-성능예산.md) — SAFE-01~07은 다른 모든 로직보다 우선 평가
