# TCN 복원 모델 구현과 학습 가이드

Story: S15P21A205-120. 작업/MR 기준: `chore/S15P21A205-104-ai-integration`.

## 1. 무엇을 만들었나

정상 주행을 보고 정상적인 움직임을 압축해서 기억하는 작은 모델이다.
시험 때는 입력 움직임과 모델이 다시 그린 움직임이 얼마나 다른지 계산한다.
차이가 크면 이상 후보다. 음주 여부를 판정하는 모델은 아니다.

```text
Camera/LiDAR/GPS/IMU + MGeo
  → 기존 센서 전처리 → 기존 FeatureSampleCalculator
  → 차량별 5 Hz 피처 JSONL
  → 연속된 25개 시점 × 7개 피처
  → train에서 구한 평균/표준편차로 정규화
  → causal TCN Encoder (32채널, dilation 1/2/4/8)
  → 마지막 시점의 표현 → 16개 숫자 요약 벡터
  ├→ 작은 Decoder → 25개 시점 × 6개 복원 피처
  └→ 정상 행동 5종 Head (라벨이 있을 때만 학습)
  → 표준화된 6개 피처의 복원 오차
```

입력 순서는 `d, v_long, v_lat, a_long, a_lat, heading_error, lane_curvature`다.
각각 횡편차, 종속도, 횡속도, 종가속도, 횡가속도, 차선과 차량의 방향 차이, 차선 곡률이다.
단위는 `m, m/s, m/s, m/s^2, m/s^2, rad, 1/m`다.
곡률은 도로가 휘었는지 알려주는 조건이며 복원 대상/오차에서 제외한다.
최종 센서 모델의 입력/정답은 센서로 계산한 정상 피처다.
센서 전처리를 점검하는 동안에는 별도의 **GT → GT 임시 모델**을 사용한다.
[GT 임시 모델 실행과 결과](GT_TCN_임시모델_실행과_결과.md)에 변환 방법, 품질 검사, 실제 학습 결과를 기록했다.
GT 모델을 센서 피처에 바로 적용한 결과는 센서 모델의 성능으로 해석하지 않는다.

총 학습 파라미터는 기본 설정에서 **28,795개**, 요약 벡터는 16개다.
175개 입력 숫자를 16개로 압축해 150개를 복원한다. 입력을 Decoder로 직접 복사하는 연결은 없다.
작게 만든다고 이상을 반드시 복원하지 못하는 것은 아니다. 반드시 실제 이상 데이터로 확인해야 한다.

Encoder 수용영역은 `1 + 2 × (3-1) × (1+2+4+8) = 61`이다.
현재 입력은 25개이므로 창 안의 전체 이력을 볼 수 있고 창 앞쪽은 0 padding이다.
Encoder는 미래 정보를 보지 않는다. **Decoder는 이미 관측한 창 전체를 요약한 벡터로 과거 25개 시점을 복원한다.**
따라서 Decoder의 과거 시점 복원값까지 시점별 causal하다는 뜻은 아니다.
현재 시각까지 모인 창만 평가하므로 창 종료 시점 이후의 미래 데이터는 필요 없다.

## 2. 참고 논문과 우리 설계의 차이

Bai, Kolter, Koltun (2018), *An Empirical Evaluation of Generic Convolutional and Recurrent Networks for Sequence Modeling*:
https://arxiv.org/abs/1803.01271

참고한 원리는 dilated causal convolution, 두 convolution의 residual block, channel dropout이다.
논문 저자의 참고 구현: https://github.com/locuslab/TCN

이번 코드는 논문의 원리를 바탕으로 직접 작성했다. 논문의 시퀀스 모델을 그대로 재현한 것이 아니다.
우리는 작은 고정 길이 bottleneck, MLP 복원 Decoder, 선택적 행동 Head를 추가했다.
논문에 있는 weight normalization은 초기 구현에서 적용하지 않았다.
이 논문이 MORAI 이상주행 탐지 성능을 보장하거나 이 모델의 최적 크기를 증명하지 않는다.

## 3. 파일 안내

| 파일 | 역할 |
|---|---|
| `ai/src/eagleeye_ai/anomaly/model.py` | TCN, bottleneck, Decoder, 행동 Head, 손실 |
| `ai/src/eagleeye_ai/anomaly/data.py` | run 분할 검증, JSONL 읽기, 창 생성, scaler |
| `ai/src/eagleeye_ai/anomaly/runtime.py` | 학습, checkpoint, 점수 계산, 추론 |
| `ai/src/eagleeye_ai/anomaly/cli.py` | CLI 동작과 합성 데이터 생성 |
| `ai/scripts/tcn_model.py` | 실행 진입점 |
| `ai/configs/anomaly/tcn_reconstruction.json` | 이번 모델 설정 |
| `ai/tests/unit/anomaly/test_tcn.py` | 의미 있는 모델/데이터 회귀 테스트 |

공유 `configs/pipelines/active_model.yaml`은 25×7 복원형 TCN의 실시간 입력·윈도우 계약이다.
학습 CLI는 명시적으로 전달한 `tcn_reconstruction.json`을 읽는다. 실시간 ROS 노드는 공유 계약, 피처 계산기, 체크포인트의 크기·순서를 시작할 때 검증한다.
패키지의 지원 Python 버전은 `pyproject.toml`의 Python ≥3.10을 따른다.

## 4. 먼저 연습용 데이터로 실행하기

모든 명령은 `S15P21A205-ai-tcn-120` 저장소 루트 PowerShell 기준이다.
현재 작업 폴더에는 CPU 검증용 `.venv`를 이미 만들었다. 다른 컴퓨터에서는 먼저 다음을 실행한다.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".\ai[anomaly,test]"
```

GPU가 필요하면 PyTorch 공식 설치 선택기 https://pytorch.org/get-started/locally/ 에서
운영체제/드라이버에 맞는 CUDA 빌드를 선택한다. `--device cuda`는 CPU 빌드를 GPU 빌드로 바꾸지 않는다.

```powershell
.\.venv\Scripts\python.exe -c "import torch; print(torch.__version__); print(torch.cuda.is_available())"
```

연습 데이터 → 학습 → 추론:

```powershell
.\.venv\Scripts\python.exe ai/scripts/tcn_model.py demo-data --output ai/datasets/my-tcn-demo

.\.venv\Scripts\python.exe ai/scripts/tcn_model.py train --manifest ai/datasets/my-tcn-demo/manifest.json --config ai/configs/anomaly/tcn_reconstruction.json --output ai/runs/my-tcn-demo-v1 --version my-tcn-demo-v1 --device cpu --epochs 30

.\.venv\Scripts\python.exe ai/scripts/tcn_model.py infer --checkpoint ai/runs/my-tcn-demo-v1/model.pt --manifest ai/datasets/my-tcn-demo/manifest.json --split test --output ai/runs/my-tcn-demo-v1/predictions.json --device cpu
```

이미 사용한 데이터/모델 폴더를 덮어쓰지 않도록 막았다. 재실험은 `v2`처럼 새 출력 폴더를 사용한다.
`model.pt`에는 가중치뿐 아니라 scaler, 피처 순서/단위, 모델 설정, 임계값, 버전이 같이 저장된다.
`metrics.json`은 학습 기록과 데이터 파일 hash, 모델 hash, 테스트 결과를 기록한다.
`predictions.json`은 실제 단위 복원값, 표준화 공간의 피처별 MSE, 점수와 추론 시간을 담는다.
이 파일들은 Git 제외 폴더에 생긴다. 큰 실제 데이터에서는 현재 메모리 로더 대신 streaming dataset 확장이 필요하다.

## 5. 실제 MORAI 데이터로 학습하기

### 단계 A — 정상 주행을 다양하게 모으기

직진만 외우면 정상 좌회전도 이상으로 볼 수 있다. 정상 직진, 좌/우회전, 좌/우 차로 변경,
서로 다른 속도·도로 곡률·주야간 조건을 모은다. 차량 ID와 수집 run을 보존한다.
정지/재출발 준비 구간, 센서 매핑 실패, 다른 차가 섞인 구간은 검토해서 제외한다.
현재 모델 로더는 정지 상태를 자동 판단하지 않는다. 유효한 주행 구간을 upstream에서 선정해야 한다.

8820 수집 페이지의 센서 원본 파일은 모델에 바로 넣을 수 없다.
기존 전처리로 차량별 위치/차선/방향을 구하고, 기존 `FeatureSampleCalculator`로 7개 피처를 계산해 JSONL로 저장한다.
기존 `generate_feature_samples.py`는 고정 샘플 경로를 사용하는 검증 도구이므로 전체 수집 run 변환기라고 가정하지 않는다.
이번 구현은 **그 피처 출력부터 학습/추론까지** 담당한다. 원시 센서→피처 생산 파이프라인 연결은 별도로 필요하다.

한 줄의 형식 예시(실제 파일에는 시점마다 한 줄씩 저장):

```json
{"timestamp_ns":1000000000,"tracking_id":42,"feature_names":["d","v_long","v_lat","a_long","a_lat","heading_error","lane_curvature"],"features":{"d":0.1,"v_long":10.0,"v_lat":0.02,"a_long":0.1,"a_lat":0.0,"heading_error":0.01,"lane_curvature":0.001},"valid_mask":[true,true,true,true,true,true,true],"valid":true,"behavior":-1}
```

이것은 기존 피처 계산기 출력에 선택적 `behavior`를 추가한 형식이다.
모델은 `features`를 이름으로 읽으므로 값 목록의 순서 착오를 막는다.
`behavior`는 생략 가능하다. 없으면 -1로 처리하며 임의로 직진 정답을 넣지 않는다.

| behavior | 의미 |
|---|---|
| -1 | 정답 없음 / 창 안에서 행동 전환 |
| 0 | 직진 |
| 1 | 좌회전 |
| 2 | 우회전 |
| 3 | 왼쪽 차로 변경 |
| 4 | 오른쪽 차로 변경 |

25프레임의 행동 라벨이 모두 같을 때만 그 창의 분류 손실을 적용한다.
행동 정답을 GT로 만들 수 있지만 모델의 7개 입력에는 넣지 않는다.

### 단계 B — 먼저 주행별로 분리하기

책 한 권의 거의 같은 페이지를 공부와 시험 양쪽에 넣으면 시험 점수가 부풀려진다.
그래서 **25개씩 자르기 전에 주행 run을 train/validation/test로 나눈다.**
비슷한 seed·경로·시나리오에서 나온 run은 같은 `group_id`로 묶고 한 split에만 둔다.
분할 비율 70/15/15는 시작 기준이며 이 코드는 사용자가 지정한 분할을 검증한다.

실제 데이터를 `ai/datasets/tcn-real/`에 두고 다음 `manifest.json`을 만든다.
아래는 구조 예시일 뿐이며 실제 수집 파일 이름으로 교체한다.

```json
{
  "sample_hz": 5,
  "feature_order": ["d","v_long","v_lat","a_long","a_lat","heading_error","lane_curvature"],
  "units": ["m","m/s","m/s","m/s^2","m/s^2","rad","1/m"],
  "runs": [
    {"id":"normal-01","group_id":"route-seed-01","split":"train","normal":true,"path":"normal-01.jsonl"},
    {"id":"normal-02","group_id":"route-seed-02","split":"validation","normal":true,"path":"normal-02.jsonl"},
    {"id":"normal-03","group_id":"route-seed-03","split":"test","normal":true,"path":"normal-03.jsonl"},
    {"id":"abnormal-04","group_id":"route-seed-04","split":"test","normal":false,"path":"abnormal-04.jsonl"}
  ]
}
```

실제로는 각 split에 여러 조건의 충분한 run을 넣어야 한다.
한 run에서 정상/이상이 섞이면 위 run 단위 라벨로 정밀 평가할 수 없다.
이벤트 구간별 라벨 평가기를 추가해야 하며 이 CLI의 결과를 이벤트 성능으로 보고하지 않는다.
원본 수집 manifest(seed, map, 센서 설정, simulator 버전 등)도 별도로 보존한다.

### 단계 C — 창과 정규화 이해하기

5 Hz는 1초에 5개 값이다. 25개를 묶으면 관례상 5초 창이다(첫·마지막 표본 간 간격은 4.8초).
학습/오프라인 평가에서는 5개 표본, 즉 1초씩 이동한다.
차량 ID는 섞지 않는다. 시각은 증가해야 하고, 간격은 0.2초 ±1ms여야 한다.
누락/NaN/invalid 또는 간격 단절이 있으면 그 차량의 창을 다시 모은다. 처음 25개가 쌓이기 전에는 창을 내지 않는다.
보간이나 누락 mask 학습은 첫 버전에 포함하지 않았다. 너무 많은 창이 버려지면 `data_stats`를 먼저 확인한다.

속도 10과 방향차 0.01을 그대로 비교하면 큰 단위가 점수를 지배한다.
그래서 **train의 유효한 원본 프레임**으로 채널별 평균/표준편차를 구한다.
겹치는 창을 반복해서 평균내지 않으며 validation/test는 scaler 계산에 사용하지 않는다.
거의 일정한 채널의 0 나눗셈과 과도한 증폭은 물리 단위별 최소 scale로 막는다.

### 단계 D — 학습 명령

```powershell
.\.venv\Scripts\python.exe ai/scripts/tcn_model.py train --manifest ai/datasets/tcn-real/manifest.json --config ai/configs/anomaly/tcn_reconstruction.json --output ai/runs/tcn-real-v1 --version tcn-reconstruction-0.1.0+real-v1 --device auto
```

| 설정 | 기본값 | 쉬운 설명 |
|---|---:|---|
| epochs | 100 | 공부 자료를 최대 100번 반복 |
| batch_size | 64 | 한 번에 64개 창을 보고 수정 |
| learning_rate | 0.001 | 한 번 수정할 때 움직이는 크기 |
| patience | 15 | 검증 복원이 15번 연속 개선되지 않으면 종료 |
| latent | 16 | 정상 움직임을 요약하는 숫자의 수 |
| dropout | 0.1 | 학습 중 일부 통로를 꺼 과도한 의존 억제 |
| behavior_weight | 0.2 | 행동 보조 시험의 비중 |
| quantile | 0.99 | 정상 validation 오차의 99백분위수를 초기 경계로 사용 |

학습 손실은 `Huber(복원, 입력의 앞 6개) + 0.2 × 행동 Cross Entropy`다.
정상 validation 복원 손실이 가장 낮은 epoch의 가중치를 저장한다.
행동 라벨이 전혀 없으면 분류기는 학습되지 않으며 추론의 행동 확률은 `null`이다.
일부 클래스만 학습했으면 `behavior_classes_seen`을 확인하고 전체 5종 분류 성능을 주장하지 않는다.

### 단계 E — 결과 읽기

복원 오차는 각 채널의 표준화된 제곱오차를 25개 시점에 대해 평균낸 다음 6개 채널에 동일 가중치를 준다.
점수는 `오차 / (오차 + 임계값)`이며 0.5 초과가 임계값 초과다. **0.8은 이상일 확률 80%가 아니다.**
validation을 epoch 선택과 임계값 보정에 함께 사용하므로 validation 결과는 독립 성능이 아니다.
99백분위수를 사용했다고 새로운 정상 주행의 오탐률이 1%로 보장되지 않는다.
최종 판단은 보지 않은 test run의 정상 오탐률과 이상 유형별 탐지율로 한다.

이번 구현의 `above_threshold`는 한 창의 이상 후보다. 지속 시간, 의심 진입/해제, 정지/소실 상태는 운영 계층에서 추가해야 한다.
ROS `/ai/anomaly`의 5 Hz 발행은 아직 연결하지 않았다. 1초 평가를 단순 재발행해 새로운 5 Hz 추론이라고 표시하면 안 된다.
실시간 통합에서는 새 표본마다 최근 25개를 평가하거나, 평가 시각과 freshness를 포함하는 합의된 정책을 사용해야 한다.
evidence_codes도 피처 이름과 같지 않으므로 공용 코드로 변환하는 검증된 규칙이 필요하다.

## 6. 공개 Python 추론 API

```python
from eagleeye_ai.anomaly import FEATURES, Predictor

predictor = Predictor("ai/runs/tcn-real-v1/model.pt", "cpu")
# windows: float32 [차량 수, 25, 7], 단위가 원래 물리 단위인 유효한 연속 창
result = predictor.predict(windows, FEATURES)
```

API 입력은 upstream에서 시각·차량·단위를 검증해 구성한 창이다. 배열 자체에는 timestamp가 없으므로
Predictor만으로 시간 간격/차량 혼합을 검증할 수는 없다. JSONL 경로에서는 loader가 시간 연속성을 확인한다.
외부 라이브러리는 모듈 내부 경로 대신 위 공개 진입점을 사용한다.

## 7. 실행 검증 기록 (2026-09-18)

- Python 3.12, PyTorch 2.14.0+cpu, NumPy 2.5.3, Windows, CPU 1 thread.
- 기본 모델 28,795 parameters. 테스트 11개 통과.
- 합성 run 12개: train 168창, validation 56창, test 112창. 30 epochs.
- validation Huber: 0.19699 → 0.03002.
- validation 표준화 MSE: train 평균만 출력하는 baseline 0.39628, 모델 0.06012.
- CPU batch 1, 3회 warmup 뒤 30회: median 1.42ms, p95 2.37ms.
- 측정 범위: 정규화·모델·오차 계산·Python 결과 변환. 센서 전처리/피처 생성/ROS 전송 제외.
- 합성 test: TP 56, FP 13, FN 0, TN 43. 정상 오탐률 **23.2%**.
- 따라서 구조는 학습되지만 임계값의 일반화는 아직 부족하다. 실제 데이터 성능을 검증한 결과가 아니다.

```powershell
.\.venv\Scripts\python.exe -m pytest -c ai/pyproject.toml ai/tests/unit/anomaly -q
```

## 8. 다음에 필요한 것

1. 수집 run을 5 Hz 피처 JSONL로 변환하는 실제 데이터 연결과 품질 확인.
2. 정상 주행 유형/도로/속도/주야간을 넓힌 독립 run 확보.
3. 정상 오탐률, 이상 유형별 Precision/Recall/F1, 이벤트 탐지 지연 평가.
4. validation에서 모델 크기/채널별 가중치/임계값 조정, test는 최종 평가에 보존.
5. 지속 판정·정지/소실·ROS 출력 주기·표준 evidence 매핑을 통합 브랜치에서 검증.

학습 데이터와 가중치는 `ai/datasets/`, `ai/runs/`, `ai/weights/`에 보관한다.
Git에는 코드·설정·문서·재현용 카탈로그만 올린다.
