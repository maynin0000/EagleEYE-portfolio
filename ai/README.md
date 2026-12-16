# ai — 모델 학습 · 연구

데이터셋 준비, 모델 학습·실험, 가중치 산출을 담당한다. **ROS 런타임 코드는 여기 두지 않는다** — 추론 노드는 [`ros2/`](../ros2/)의 `eagleeye_perception` / `eagleeye_anomaly`이고(둘 다 **PC-C**에서 실행), 여기서 학습한 모델을 가져다 쓴다.

## 협업 기준

AI 파트의 모듈 경계, ERD 연동 책임, 디렉터리 소유 규칙은 [AI 협업 구조 및 ERD 연동 결정](docs/AI_협업_구조_및_ERD_연동_결정.md)을 따른다. 이상주행 모델의 최신 확정 기준은 이 문서의 **이상주행 모델 확정 기준**을 따르며, 실행 설정인 [`configs/pipelines/active_model.yaml`](configs/pipelines/active_model.yaml)도 같은 값으로 유지해야 한다.

```text
contracts → ingest/detection/lane/fusion_mapping → features → anomaly
                                                    └────────→ evaluation
pipelines는 위 모듈을 조립하고, 각 모듈은 다른 모듈의 내부 구현을 직접 import하지 않는다.
```

- 공유 데이터 형식은 [`contracts/`](contracts/)에서 버전으로 관리한다.
- 학습 데이터 원본·중간 산출물·가중치는 Git에 올리지 않고, 재현용 manifest와 모델 메타데이터만 각각 [`data_catalog/`](data_catalog/), [`model_catalog/`](model_catalog/)에 올린다.
- MORAI 수집·진단 CLI는 저장소 공용 [`tools/`](../tools/)에 유지하고, ROS 2 배포 코드는 [`ros2/`](../ros2/)에 둔다.

## 협업 디렉터리 안내

현재 패키지는 검출·센서 매핑·피처·평가 기능을 모듈별로 구현하고 있다. [AI 협업 구조 및 ERD 연동 결정](docs/AI_협업_구조_및_ERD_연동_결정.md)의 기본값과 각 모듈 README를 구현 기준으로 사용한다.

| 경로 | 역할 |
|---|---|
| [src/eagleeye_ai](src/eagleeye_ai/README.md) | 검출·차선·매핑·Feature·모델·평가 모듈 |
| [configs](configs/README.md) | 모듈별 설정과 파이프라인 기본안 |
| [contracts](contracts/README.md) | 버전별 계약 작업 공간 |
| [tests](tests/README.md) | 기존 회귀 테스트와 새 모듈 테스트 구조 |
| [scripts](scripts/README.md) | 얇은 CLI 진입점 |
| [data_catalog](data_catalog/README.md) | 데이터 manifest·분할 기록 |
| [model_catalog](model_catalog/README.md) | 모델 버전·평가·가중치 참조 |
| [docs](docs/README.md) | 설계안과 실행 가이드 |

로컬 전용 데이터는 `datasets/raw`, `datasets/interim`, `datasets/processed`, 실험 결과는 `runs`, 가중치는 `weights`에 둔다. 이 경로의 README까지 Git 제외 대상이며 공유 규칙은 위 카탈로그에 기록한다.

## 이상주행 모델 확정 기준

TCN 모델 코드와 실행 가능한 학습·추론 CLI는 [TCN 복원 모델 구현과 학습 가이드](docs/TCN_복원모델_구현과_학습_가이드.md)를 참고한다.
학습 하이퍼파라미터는 `configs/anomaly/tcn_reconstruction.json`을, 실시간 입력·윈도우 계약은 `configs/pipelines/active_model.yaml`을 사용한다. ROS 연결은 `ros2/eagleeye_anomaly`에서 수행하며 실제 운행에는 학습·검증된 체크포인트가 필요하다.

이상주행 모델은 운전자의 음주 여부를 직접 판정하지 않는다. 주변 차량이 정상 주행 패턴에서 지속적으로 벗어나는지를 판단하여 관제와 판단 노드에 이상주행 의심 결과를 제공한다.

| 항목 | 확정값 |
|---|---|
| Python | 3.10 |
| 피처 생성 주기 | 5 Hz, 0.2초 간격 |
| 관측 구간 | 최근 5초 |
| 시퀀스 크기 | 25 timestep × 7 features |
| Sliding 간격 | 학습 데이터 생성 1초, 실시간 추론 0.2초 |
| 모델 | 정상 주행 복원 기반 TCN |
| 학습 데이터 | 정상 주행 중심, 이상 데이터는 평가와 임계값 검증에 사용 |
| GT 사용 범위 | 라벨 생성과 평가 전용, 운영 입력에서 제외 |

차량별 입력 피처의 순서와 단위는 다음과 같이 고정한다.

| 순서 | 피처 | 의미 | 단위 |
|---:|---|---|---|
| 1 | `d` | 차선 중심 기준 횡방향 위치 편차 | m |
| 2 | `v_long` | 차선 진행방향 종속도 | m/s |
| 3 | `v_lat` | 차선 좌우방향 횡속도 | m/s |
| 4 | `a_long` | 차선 진행방향 종가속도 | m/s² |
| 5 | `a_lat` | 차선 좌우방향 횡가속도 | m/s² |
| 6 | `heading_error` | 차량 방향과 차선 진행방향의 차이 | rad |
| 7 | `lane_curvature` | 차량의 차선 투영 위치에서 조회한 차선 곡률 | m⁻¹ |

횡방향 값은 차선 진행방향 기준 왼쪽을 양수, 오른쪽을 음수로 사용한다. `lane_curvature`는 도로 조건을 알려주는 입력이며 복원 오차 기반 이상점수에는 직접 포함하지 않는다.

### 모델 구조

TCN Encoder는 `[25, 7]` 시계열에서 정상 주행 패턴을 추출한다. 궤적 복원 Decoder는 `d`, `v_long`, `v_lat`, `a_long`, `a_lat`, `heading_error` 6개 피처의 정상 형태를 복원한다. 정상 행동 분류 Head는 직진, 좌회전, 우회전, 왼쪽 차로 변경, 오른쪽 차로 변경을 보조적으로 분류한다.

학습 손실은 Huber 기반 복원 손실과 정상 행동 분류 Cross Entropy 손실을 함께 사용한다. 분류 손실의 초기 가중치는 `0.2`이며 Validation 결과에 따라 조정한다. 행동 분류 결과는 이상 여부를 직접 판정하지 않고 현재 주행 상황을 설명하는 보조 정보로만 사용한다.

### 이상점수와 상태

이상점수는 6개 복원 피처의 입력값과 복원값 차이를 정규화하고 피처별 가중치를 적용하여 계산한다. 정상 Validation 점수 분포를 기준으로 임계값을 결정하며, 한 번의 높은 점수만으로 의심 상태를 확정하지 않는다.

차량별 상태는 `OBSERVING`, `SUSPECTED`, `STOPPED`, `LOST`, `CLEARED`로 관리한다. 의심 진입과 해제 임계값을 분리하고, 지속 조건과 최근 유효 평가 비율을 함께 적용한다. 정지 구간은 정상 주행 증거로 누적하지 않으며 출발 후 유효한 5초 시퀀스가 확보되면 평가를 재개한다.

### 최종 출력

최종 결과에는 `timestamp`, `track_id`, `position_map`, `anomaly_score`, `anomaly_state`, `major_error_features`, `behavior_class`, `model_version`을 포함한다. `lane_id`, 관측 신뢰도, 누락 사유와 같은 값은 내부 처리와 검증에 유지하되 외부 계약에 필요한 값만 ROS 2 노드에서 발행한다.

## 전처리와 피처 계산 연결

운영 모델은 원시 센서 파일이나 GT 파일을 직접 읽지 않는다. 공통 전처리 모듈이 Camera, 3D LiDAR, GPS, IMU, MGeo를 결합하여 차량별 관측값을 전달하고 피처 모듈이 이를 7개 피처로 변환한다.

전처리 출력에는 최소한 `timestamp_ns`, `tracking_id`, `position_x`, `position_y`, `heading_rad`, `lane_id`, `valid`, `confidence`, `reason`이 포함되어야 한다. 입력 센서는 Camera, 3D LiDAR, GPS, IMU이며 MGeo를 지도 기준으로 사용한다.

피처 계산과 모델 입력에서는 다음 원칙을 지킨다.

- 같은 차량은 프레임 사이에서 동일한 `tracking_id`를 유지한다.
- 차량별 `timestamp_ns`는 항상 증가해야 한다.
- 유효하지 않은 값을 임의의 0으로 바꾸지 않는다.
- 측정값, 보간값, 예측값과 누락 상태를 구분한다.
- 저장 데이터 Replay와 실시간 입력이 같은 피처 계산 코드를 사용한다.
- 피처 계산 코드는 센서 및 MGeo 파일을 직접 읽지 않고 전처리된 값을 매개변수로 받는다.

## 학습 데이터가 오는 경로

학습 데이터는 손으로 라벨링하지 않는다. A(데이터셋) 프로파일이 자동 생성한다.

```
eagleeye_scenario  →  Ego #2 이상주행 궤적 (UDP TrajectoryTrackingCmd)
eagleeye_dataset   →  gt_adapter: 실측 상태에서 정답 라벨(JSONL) 재계산
runner (§7.3)      →  run 반복 실행 · manifest 봉인 · 학습 GPU 서버로 rsync
```

- **정답 라벨은 궤적 생성기 출력이 아니라 대상 차량의 실측 상태에서 재계산된다.** TrajectoryTracking은 추종 오차가 있는 제어이므로, 명령 궤적을 참값으로 쓰면 라벨이 조용히 틀린다 ([§3.10-(4)](../docs/spec/10-NPC시나리오.md)).
- 생성기가 만든 "의도한 이벤트 시각"은 보조 파일로 함께 온다. 실측과의 차이가 곧 추종 오차이며, 게이트 G-E 판정 자료다.
- **manifest가 없는 산출물은 학습에 쓰지 않는다** (SIM-20). seed·severity·파라미터·sim 빌드·git sha가 들어 있어야 "이 모델이 어떤 데이터로 나왔는가"를 되짚을 수 있다.
- `eagleeye_scenario`·`eagleeye_dataset`은 **1~2주차 AI팀 소유**이고 3주차에 시뮬 B로 이관한다.

### 학습 데이터 구성

- 피처는 센서 처리 주기와 분리하여 차량별 5 Hz로 생성한다.
- 최근 5초의 25개 프레임을 묶고 1초 간격으로 다음 시퀀스를 생성한다.
- 짧은 누락은 보간할 수 있지만 `valid_mask`에는 실제 측정이 아님을 기록한다.
- 누락 비율이 높은 시퀀스는 학습과 추론 입력에서 제외한다.
- Train 데이터의 피처별 평균과 표준편차로 표준화하고 같은 scaler를 Validation, Test, 실시간 추론에 사용한다.
- 원본 주행 run을 먼저 Train 70%, Validation 15%, Test 15%로 분리한 뒤 sliding 시퀀스를 만든다.
- 같은 주행에서 생성된 시퀀스를 서로 다른 분할에 넣지 않는다.

정상 학습 데이터에는 직진, 좌회전, 우회전, 왼쪽 차로 변경, 오른쪽 차로 변경을 포함한다. 이상 평가 데이터에는 차선 내외 지그재그, 직선과 코너의 차선 침범, 반복 가감속을 포함하고 유형별 약, 중, 강 조건을 확보한다.

## 담당 모델

| 모델 | 용도 | 요구사항 |
|---|---|---|
| YOLO11 + BoT-SORT | 차량 검출 · 다중 객체 추적 | AI-01 |
| 차선 정보 처리 | MGeo 차선 연결, 투영, 진행방향과 곡률 조회 | AI-02 |
| TCN 정상 주행 복원 모델 | `[25, 7]` 입력의 복원 오차 기반 이상주행 의심 판단 | AI-03 |

## 지켜야 할 것

- 외부 입출력은 [AI 계약](../docs/spec/12-AI계약.md)을 지킨다. 현재 이상주행 모델의 내부 기준은 이 문서에 정의된 TCN 정상 주행 복원 구조다.
- `model_version` 문자열은 필수이며 DB에 저장된다. 시연 후 "어떤 모델로 낸 결과인가"를 되짚을 수 있어야 한다.
- **학습/검증 데이터에 MORAI 야간 캡처를 반드시 포함**한다. 실데이터 학습 모델을 그대로 쓰면 도메인 갭으로 성능이 떨어진다 (N-6, AI-07).
- 룰 베이스 baseline 대비 성능 비교표를 산출한다 (AI-04). 이 비교표 자체가 산출물이다.
- Camera, 3D LiDAR, GPS, IMU와 MGeo를 사용해 전처리와 7개 피처를 생성한다.
- GT와 시나리오 명령값은 실제 운영 피처와 모델 입력에 포함하지 않는다.
- 모델 평가에는 정상 오탐률, 이상 유형별 Precision, Recall, F1, 탐지 지연, 강도와 도로 조건별 성능을 포함한다.

## 담당

AI A(차량 검출·추적) / AI B(차선 인식·횡편차) / AI C(이상주행 판정 모델)

## MORAI AI 실험 도구

MORAI 26.R1.H3 센서 입력을 확인하고 차량 검출·추적용 데이터를 만드는 독립 실행형 연구 도구다. ROS 2 배포 노드가 아니며, 검증이 끝난 추론 로직만 `ros2/`의 인지·이상주행 패키지로 이관한다.

| 경로 | 내용 |
|---|---|
| [`configs/`](configs/) | YOLO BoT-SORT 차량 ReID 추적 설정 |
| [`tools/`](../tools/) | UDP 점검, YOLO 추적, 센서 원시 데이터 수집, 카메라–LiDAR 오프라인 결합 |
| [`tests/`](tests/) | 패킷 복원·원시 파일·수집 조건·LiDAR 결합 단위 테스트 |
| [`docs/`](docs/) | MORAI 실행 가이드와 이상주행/TCN 데이터셋 설계 문서 |

대표 실행 명령은 저장소 루트에서 실행한다.

```powershell
# 전체 단위 테스트
.\.venv\Scripts\python.exe -m unittest discover -s ai\tests -v

# MORAI Camera UDP 도달 확인
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py probe --port 9092 --timeout 10

# YOLO 차량 검출·BoT-SORT 추적
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0

# 주간 카메라 데이터 이어서 수집
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 0 --port 9092 --device 0 --min-cars 1 --resume
```

PowerShell에서는 파일명의 밑줄 `_`을 이스케이프하지 않으므로 `morai_camera_tool.py`처럼 입력한다. `morai\_camera\_tool.py`로 입력하면 서로 다른 하위 디렉터리로 해석된다.

이전 카메라 데이터는 새 데이터와의 이름 충돌을 피하기 위해 `ai\datasets\camera_legacy`로 옮겼다. 해당 데이터를 그대로 이어서 촬영하려면 다음처럼 보존 경로를 명시한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 0 --port 9092 --device 0 --min-cars 1 --resume --output-root .\ai\datasets\camera_legacy
```

수집 데이터는 `ai/datasets/`, 실행 결과는 `ai/runs/`, 모델 가중치는 `ai/weights/`에 둔다. 세 경로는 Git 추적 대상이 아니다. 세부 설정과 전체 실행 순서는 [`MORAI 센서·YOLO 실행 가이드`](docs/MORAI_26R1H3_센서_YOLO_실행_가이드.md)를 따른다. 모델의 입력과 학습 절차는 [`TCN 복원모델 구현과 학습 가이드`](docs/TCN_복원모델_구현과_학습_가이드.md)를 따른다.

## 관련 명세

- [이상주행 탐지 점수 산정 로직](../docs/ai/README.md) — 이전 다중 라벨 및 Noisy-OR 설계 이력. 현재 TCN 복원 모델의 구현 기준으로 사용하지 않는다.
- [AI 계약](../docs/spec/12-AI계약.md) — **동결 대상.** 입출력, `evidence_codes`, 모델 교체 규칙
- [인지 노드](../docs/spec/07-인지노드.md) — 모델이 실제로 붙는 자리
- [시뮬레이션 환경](../docs/spec/04-시뮬레이션환경.md) — 야간 조건에서의 센서 역할 배분(N-1~N-7)
- [테스트 계획](../docs/spec/17-테스트계획.md) — 탐지율·오탐률·탐지 지연 목표치, **데이터셋 배치 실행 `runner`(§7.3)**
- [이상주행 시나리오](../docs/spec/10-NPC시나리오.md) — 거동 모델 설계 원칙, 정답 라벨 생성 규칙
- [ROS 패키지 구조](../docs/spec/05-ROS패키지구조.md) — `eagleeye_dataset`, 실행 프로파일
