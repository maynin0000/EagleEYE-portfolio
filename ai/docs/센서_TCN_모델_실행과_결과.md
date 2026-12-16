# 센서 데이터로 만드는 TCN 모델

Story: S15P21A205-120. 작업 브랜치: `feat/S15P21A205-120-tcn-inference-model`.

[GT 임시 모델](GT_TCN_임시모델_실행과_결과.md)은 시뮬레이터가 적어준 정답 위치로 학습했다.
이 문서는 같은 모델 구조를 **센서로 추정한 값**으로 학습한 기록이다.
운영에 올릴 모델은 이쪽이다.

## 1. 무엇이 달라졌나

GT 모델은 `target_gt/gt.csv`의 `sus_x, sus_y, sus_yaw`를 그대로 입력에 넣었다.
이번에는 그 값을 쓰지 않고 순찰차가 실제로 볼 수 있는 것만 쓴다.

```text
camera-4.bin    JPEG 패킷        → YOLO11 + BoT-SORT      → 2D bbox + track id
lidar3d-1.bin   VLP16 UDP 패킷   → bbox 안 투영 → 군집    → 차량 중심(자차 기준 x, y)
ego/gps-2.bin   NMEA 문장        → UTM → 지도 좌표        ┐ 자차 자신의 항법
ego/imu-3.bin   IMU 패킷         → 자차 방향              ┘
        ↓ 자차 위치 ⊕ 상대 위치 + 칼만 필터(CV/CA) + fusion ID 재연결
   차량별 지도 좌표 관측값 (sensor_observations.jsonl, schema 1.1.0)
        ↓ MGeo 차로 할당 + 5 Hz 격자 리샘플 + 기존 피처 계산기
   25 timestep × 7 feature
        ↓ (학습 코드는 GT 모델과 동일)
   TCN encoder → latent 16 → 25 × 6 복원
```

**GT는 검증에만 쓴다.** 변환기 `sensor_tcn_dataset.py`는 `gt.csv`를 열지 않는다.
manifest에도 `"lane_source": "assigned from sensor position against MGeo, never GT"`를 남긴다.
GT를 읽는 것은 진단 도구 `report_sensor_pilot.py` 하나뿐이다.

속도를 직접 재는 센서는 없다. LiDAR는 거리만 주고 도플러가 없다.
`v_long`, `v_lat`는 기존 `PositionMotionCalculator`가 위치 이력 약 0.5초에서 미분하고,
`a_long`, `a_lat`는 속도 이력 약 1초에서 다시 미분한다.

## 2. 센서 값은 GT와 얼마나 다른가

직선 주행 run 1개를 같은 시각의 GT와 비교한 결과다. 시각은 두 계열이 같은 epoch이고 21.33초 겹쳤다.

| 항목 | MAE | p95 | max |
|---|---:|---:|---:|
| 위치 | 0.233 m | 0.517 | 0.826 |
| heading | 0.0124 rad | 0.033 | 0.050 |
| 속도 | 0.529 m/s | 1.485 | 2.133 |
| `d` | 0.107 m | 0.184 | 0.235 |

`d` 오차는 **편향 +0.107 / 잡음 0.048**로 69%가 편향이다.
원인은 자차 기준 `relative_y`의 일관된 **+0.106 m 횡편향**(std 0.022)이고, 이것이 그대로 `d`로 전달된다.
선언된 센서 장착값은 카메라·LiDAR·IMU 모두 `y=0, yaw=0`이므로 장착 오차가 아니다.
LiDAR 군집에서 차량 중심을 추정하는 `vehicle_center.py`의 `offset_scales`를 이 데이터로 재보정해야 한다.

직선 주행 GT `d`의 진폭이 peak-to-peak 0.093 m뿐이라 **편향이 신호보다 크다.**
직선 구간에서 모델이 보는 `d`는 실제 횡방향 움직임보다 센서 잡음에 가깝다.

차선 변경 구간의 `d`는 lane_id가 넘어가는 순간 한 샘플 만에 약 3.4 m 점프한다(+2.0 → −1.4).
이것은 센서 문제가 아니라 차선 중심 기준 피처에 내재한 불연속이며, 센서 `d`가 GT `d`를 그대로 따라간다.
그림은 `report_sensor_pilot.py`가 `timeseries.png`로 낸다.

## 3. 카메라 공백은 채우지 않는다

카메라 10 Hz, LiDAR 약 5 Hz(간격 중앙값 201 ms, 지터 195~264 ms)다.
LiDAR 프레임마다 100 ms 이내의 가장 가까운 카메라 프레임을 붙인다(시각차 중앙값 22 ms).

60 run 6,141 프레임에서 **YOLO 검출이 0개인 프레임이 419개(6.8%)** 였다.
검출이 없으면 관측 행 자체가 생기지 않고, 5 Hz에서 관측 하나가 빠지면 앞뒤 간격이 약 400 ms가 된다.
브래킷 상한 320 ms를 넘으므로 **그 격자점은 보간하지 않고 버린다.**
버려진 격자점은 0.2초 연속성을 깨고 로더가 25개 창 버퍼를 리셋한다. 끊긴 구간을 이어 붙이지 않는다.

정상 구간의 격자점은 실측 두 점 사이를 선형 보간한 값이다(브래킷 폭 중앙값 202 ms).
각 행에 `interpolated`와 원본 시각 `source_timestamp_ns`를 남긴다.

**이 보간은 다음 샘플을 미리 본다.** 오프라인 변환이라 가능한 것이고 실시간 추론 계약이 아니다.
실시간에서는 격자를 뒤로 미루거나 외삽하는 별도 정책이 필요하며, 그때 피처 분포가 달라질 수 있다.

## 4. 품질 게이트

설정 파일: `ai/configs/anomaly/sensor_dataset_v1.json`. 첫 실험 기준이며 최적값이 입증된 것은 아니다.

| 기준 | 값 | 이유 |
|---|---:|---|
| 시작/종료 제외 | 각 2초 | 생성·종료 동작 영향을 줄임 |
| 보간 브래킷 폭 | 320 ms 초과 시 제외 | 관측이 빠진 구간을 지어내지 않음 |
| 격자점~최근접 관측 | 140 ms 초과 시 제외 | 한쪽 끝에서라도 실측이 가까워야 함 |
| 차선 중심선까지 거리 | 2.5 m 초과 제외 | 잘못된 차로 기준 계산을 거름 |
| 차량/차선 방향 차이 | 60° 초과 제외 | 반대 방향 차로 연결 후보를 거름 |
| 최소 속력 | 1.4 m/s | 이번 모델을 움직이는 정상 주행으로 한정 |
| 미분 계산 준비 구간 | 1.2초 | 충분한 위치·속도 이력 확보 |
| 관측 신뢰도 | **사용하지 않음** | 아래 참고 |

GT 변환기의 `max_alignment_ms=50`을 그대로 쓸 수 없다.
GT는 30 Hz라 양쪽 브래킷까지 거리의 `max`가 작지만, 센서는 이미 5 Hz라 이 값이 구조적으로 100~200 ms다.
그대로 적용하면 깨끗한 run에서도 격자의 약 40%가 상수적으로 버려진다(실측 49/100).
그래서 브래킷 **폭**으로 판정한다.

association의 `position_confidence` 게이트는 기본값을 껐다.
파일럿 164개 표본에서 이 점수는 GT 대비 위치 오차를 예측하지 못했다(상관계수 r=+0.13).
오히려 최고 신뢰도 구간 `[0.65, 1.0)`의 평균 오차가 0.311 m로 가장 컸다.
트랙만 분절시키므로 쓰지 않는다. 다시 켜기 전에 재측정해야 한다.

## 5. 다시 실행하는 방법

`.venv`는 저장소 루트에 있다. 다른 컴퓨터는 Python 3.12로 만든 뒤 아래 순서로 설치한다.
CUDA torch 를 먼저 맞추지 않으면 PyPI 의 CPU 빌드로 교체된다.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
.\.venv\Scripts\python.exe -m pip install -e ".\ai[anomaly,detection,test]"
```

`yolo11n.pt`는 저장소 루트에 둔다. 없으면 ultralytics 가 처음 실행에서 받는다.

```powershell
# 1) 센서 원본 -> 차량별 지도 좌표 관측값. 배치마다 --batch 를 반복한다.
.\.venv\Scripts\python.exe ai/scripts/run_sensor_preprocessing.py `
  --batch "<수집폴더>\<배치1>" --batch "<수집폴더>\<배치2>" `
  --output ai/runs/sensor-observations-v1 --device 0

# 2) 관측값 -> 차로 할당 -> 5 Hz -> 25x7 피처와 manifest
.\.venv\Scripts\python.exe ai/scripts/prepare_sensor_tcn_dataset.py `
  --observations-root ai/runs/sensor-observations-v1 `
  --output ai/datasets/tcn-sensor-v1 --config ai/configs/anomaly/sensor_dataset_v1.json

# 3) 학습
.\.venv\Scripts\python.exe ai/scripts/tcn_model.py train `
  --manifest ai/datasets/tcn-sensor-v1/manifest.json --config ai/configs/anomaly/tcn_sensor_v1.json `
  --output ai/runs/tcn-sensor-v1 --version tcn-sensor-0.1.0 --device cpu

# 4) 정상 holdout 오경보 평가
.\.venv\Scripts\python.exe ai/scripts/evaluate_gt_tcn.py `
  --manifest ai/datasets/tcn-sensor-v1/manifest.json --checkpoint ai/runs/tcn-sensor-v1/model.pt `
  --output ai/runs/tcn-sensor-v1/evaluation.json --device cpu

# (선택) 한 run 의 센서 결과를 GT와 비교하고 d 시계열 그림을 낸다
.\.venv\Scripts\python.exe ai/scripts/report_sensor_pilot.py `
  --run "<수집폴더>\<배치>\<run>" `
  --observations ai/runs/sensor-observations-v1/<batch_id>__<run>/sensor_observations.jsonl `
  --output-dir ai/runs/sensor-observations-v1/<batch_id>__<run>/report
```

1단계는 run 하나가 실패해도 기록만 남기고 계속하며, 이미 변환된 run 은 건너뛴다. 중단 후 재개할 수 있다.
run 당 약 17초이고 비용은 거의 전부 YOLO다(run 당 카메라 약 222 프레임).

**run 폴더명은 전역 고유가 아니다.** 병렬 수집된 배치가 같은 초에 시작한 서로 다른 run 을 만들 수 있고,
1,598 run 중 5건이 충돌했다. 그래서 데이터셋 id 를 `batch_id__run` 으로 묶는다.

## 6. 2026-09-22 중간 실행 결과 (220 run)

전체 1,598 run 중 배치당 20개씩 220 run 으로 먼저 검증했다. 전처리 220/220 성공, 실패 0건, 61.6분.

변환 후 **114 run 사용(52%)**, 671창(train 381 / validation 196 / test 94), 피처 8,348행.

| 손실 사유 | 격자점 |
|---|---:|
| 앞뒤 2초씩 trim | 4,005 |
| 미분 추정기 warmup | 2,672 |
| 정렬(브래킷 폭 초과) | 1,479 |
| `heading_invalid` (관측 단계) | 1,586 |

`heading_invalid`가 정렬 손실보다 크다. 카메라 공백이 아니라 **칼만 필터가 속도를 초기화하기 전 구간**이고,
트랙이 끊겼다 다시 잡힐 때마다 반복된다. 차선 변경 run 의 수율이 낮은 주된 이유다.

### 복원 성능

| | baseline | 모델 | 감소 |
|---|---:|---:|---:|
| 센서 `tcn-sensor-0.1.0` | 0.678521 | 0.322115 | **52.5%** |
| GT `tcn-gt-0.1.0` | 0.839418 | 0.313244 | 62.7% |

모델 MSE 자체는 GT와 거의 같다(0.322 vs 0.313).
차이는 baseline 쪽이다. 센서 피처는 잡음이 섞여 "train 평균만 출력"하는 기준 모델이 상대적으로 유리해지고
그만큼 개선 여지가 줄어든다. 감소율만 비교해 센서 모델이 나쁘다고 읽으면 안 된다.

임계값(validation 99백분위)은 2.119691이다. GT 모델은 3.268279였다.

### 정상 holdout

test 94창 / 16 run 에서 오경보 0건이다. 창 단위 0.0%, run 단위 0.0%,
3/5 지속 규칙은 자격 6 run 중 0건이다. 종류별(STRAIGHT 56창, LANE_RELATIVE 18, LANE_CHANGE 17, TURN 3)도 모두 0이다.
점수 분위는 p50 0.105, p95 0.630, p99 1.506이다.

피처별 평균 표준화 복원 오차는 `a_long` 0.403, `d` 0.377, `a_lat` 0.215,
`v_lat` 0.102, `heading_error` 0.094, `v_long` 0.031이다.
가속도가 가장 크다. 위치 오차 0.23 m 를 0.2초 간격으로 두 번 미분한 값이기 때문이다.

추론은 CPU 1 thread 에서 batch 1 중앙값 0.99 ms, p95 1.07 ms 였다.

### 이 결과로 말할 수 없는 것

- **오경보 0%는 아직 성능 근거가 아니다.** 이상 데이터가 없어 임계값이 느슨해도 0이 나온다.
- best epoch 가 99/100 이라 early stop 이 걸리지 않았다. 아직 수렴하지 않았고 epoch 를 늘리면 더 내려간다.
- 분할이 57/29/14 로 70/15/15 를 못 맞췄다. 도로 연결요소로 묶은 결과이며 test 가 94창뿐이라 신뢰구간이 넓다.
- 220 run 은 전체 1,598 run 의 표본이다. 전체 학습 결과로 대체해야 한다.

## 7. 다음에 필요한 일

1. 전체 1,598 run 전처리와 재학습. 220 run 결과는 중간 검증용이다.
2. 이상 주행 평가셋 연결. 지그재그·급제동·급가속·사이드브레이크 각 50개가 수집 중이며,
   이것이 들어와야 임계값, 이상 재현율, 탐지 지연을 말할 수 있다.
3. `relative_y`의 +0.106 m 횡편향 제거. `vehicle_center.py`의 중심점 추정을 이 데이터로 재보정한다.
4. 차선 변경 구간의 fusion track 분절 완화. 카메라 track id 는 유지되는데 검출 공백 뒤 재획득에서
   `NO_CANDIDATE_NEW_TRACK` 으로 새 id 를 만든다. `track_reassociation.json` 검토 대상이다.
5. behavior head 활성화 검토. 배치 `kind` 가 모델의 5개 클래스와 대응하지만,
   차선 변경 run 의 앞뒤는 직진 구간이므로 run 전체를 한 라벨로 칠하면 안 된다.
6. 실시간 5 Hz 격자 정책 확정. 현재 변환은 미래 샘플을 사용하므로 그대로 실시간에 쓸 수 없다.
