# 피처 계산 로직

## 폴더 구성

```text
ai/feature/
├── runtime/      # 실환경에서 import하는 피처 계산 코드
├── validation/   # 샘플 생성, GT 비교, 그래프 생성 코드
├── tests/        # 핵심 계산 규칙 자동 테스트
├── sample_data/  # 개발용 입력 데이터
└── output/       # 검증 결과
```

운영 코드에서는 `runtime`만 사용하며, `validation`은 저장된 개발 데이터 확인용입니다.

## 1. 상대 차량 종·횡 속도 및 가속도

핵심 모듈: `runtime/velocity_acceleration_calculator.py`

### 실시간 입력

`MotionFeatureCalculator.update()`에 매 센서 프레임마다 다음 값을 전달합니다.

| 매개변수 | 단위 | 설명 |
|---|---:|---|
| `timestamp_ns` | ns | 현재 프레임 타임스탬프 |
| `lidar_points` | m | LiDAR 기준 `(x, y, z)` 점 목록 |
| `ego_x`, `ego_y` | m | MGeo 좌표계의 자차 중심 위치 |
| `ego_yaw` | rad | MGeo 좌표계의 자차 진행 방향 |

도로 정보(`lane_segments`)와 LiDAR 장착 위치는 계산기 생성 시 한 번만 전달합니다.
핵심 모듈은 파일을 읽지 않으므로 실시간 센서 처리 코드에서 바로 사용할 수 있습니다.
현재 입력 어댑터는 LiDAR 패킷을 0.2초 단위로 묶어 5 Hz로 계산기에 전달합니다.

```python
from ai.feature.runtime import MotionFeatureCalculator

calculator = MotionFeatureCalculator(
    lane_segments=lane_segments,
    lidar_offset_x=0.81,
    lidar_offset_y=0.0,
)

features = calculator.update(
    timestamp_ns=timestamp_ns,
    lidar_points=lidar_points,
    ego_x=ego_x,
    ego_y=ego_y,
    ego_yaw=ego_yaw,
)
```

### 실환경 연동 방법

프로그램 시작 시 MGeo 도로 정보로 계산기를 **한 번만 생성**하고, 같은 객체를 계속 사용합니다.

```python
from ai.feature.runtime import MotionFeatureCalculator
from ai.feature.runtime.velocity_acceleration_utils import make_lane_segments

calculator = MotionFeatureCalculator(
    lane_segments=make_lane_segments(mgeo_link_data),
    lidar_offset_x=0.81,
    lidar_offset_y=0.0,
)
```

센서 수신부에서 0.2초마다 아래 함수를 호출합니다.

```python
features = calculator.update(
    timestamp_ns=timestamp_ns,       # int, ns
    lidar_points=lidar_points,       # [(x, y, z), ...], m
    ego_x=ego_x,                     # MGeo 자차 중심 X, m
    ego_y=ego_y,                     # MGeo 자차 중심 Y, m
    ego_yaw=ego_yaw,                 # rad
)

if features is not None:
    v_long = features["v_long"]     # m/s
    v_lat = features["v_lat"]       # m/s
    a_long = features["a_long"]     # m/s²
    a_lat = features["a_lat"]       # m/s²
```

- `lidar_points`는 LiDAR 센서 좌표계의 디코딩된 점 목록이어야 합니다.
- 앞 차량을 찾지 못하면 `None`을 반환합니다.
- 초기 이력이 부족하면 일부 속도·가속도 필드가 `None`일 수 있습니다.
- 프레임마다 계산기를 새로 생성하면 과거 이력이 사라지므로 반드시 같은 객체를 재사용합니다.

### 계산 과정

1. LiDAR 점을 군집화해 앞 차량의 상대 위치를 찾습니다.
2. 자차 위치와 자세를 이용해 상대 위치를 지도 좌표로 변환합니다.
3. 프레임 사이 이동량을 도로 접선 `s`와 좌측 법선 `d` 방향으로 누적합니다.
4. 최근 0.5초의 `s`, `d` 변화 기울기로 종·횡 속도를 계산합니다.
5. 최근 1초의 지도 X/Y 속도 변화로 `acceleration_x`, `acceleration_y`를 계산합니다.
6. X/Y 가속도를 현재 차선의 접선·법선 방향에 투영해 `a_long`, `a_lat`을 계산합니다.
7. 한 번의 `update()` 호출 결과로 종·횡 속도와 종·횡 가속도를 함께 반환합니다.

미래 프레임은 사용하지 않습니다. 첫 위치만 있을 때 속도는 `None`이며, 두 위치로 첫 속도를 계산한 뒤 속도 표본이 두 개 쌓이면 첫 가속도를 계산합니다.

### 출력

| 필드 | 단위 | 설명 |
|---|---:|---|
| `relative_x`, `relative_y` | m | 자차 중심 기준 상대 차량 위치 |
| `position_x`, `position_y` | m | MGeo 지도 좌표계 상대 차량 위치 |
| `velocity_x`, `velocity_y` | m/s | 지도 좌표계 속도 |
| `v_long`, `v_lat` | m/s | 도로 기준 종·횡 속도 |
| `acceleration_x`, `acceleration_y` | m/s² | 지도 좌표계 가속도 |
| `a_long`, `a_lat` | m/s² | 도로 기준 종·횡 가속도 |
| `confidence` | - | 도로 매칭 거리가 2m 이하면 `HIGH`, 초과하면 `LOW` |

앞 차량을 찾지 못하면 `None`을 반환합니다.

## 2. 차선 중심 편차

핵심 모듈: `runtime/lane_center_deviation_calculator.py`

전처리된 차량 관측값과 MGeo 링크 정보를 사용합니다. 계산기는 프로그램 시작 시 한 번만 생성하고, 5 Hz로 들어오는 관측값마다 `calculate()`를 호출합니다.

```python
from ai.feature.runtime import LaneCenterDeviationCalculator

calculator = LaneCenterDeviationCalculator(mgeo_links)
feature = calculator.calculate(observation)

if feature["valid"]:
    deviation_m = feature["deviation_m"]
    normalized_deviation = feature["normalized_deviation"]
```

### 입력

`mgeo_links`는 MGeo `link_set.json` 형식의 링크 목록입니다. `observation`은 `PREPROCESSING_INTERFACE.md`의 전처리 딕셔너리이며 다음 값이 사용됩니다.

| 필드 | 단위 | 설명 |
|---|---:|---|
| `timestamp_ns` | ns | 관측 시각 |
| `tracking_id` | - | 상대 차량 추적 ID |
| `position_x`, `position_y` | m | 상대 차량의 MGeo 위치 |
| `heading_rad` | rad | 차량 진행방향, 없으면 `None` |
| `lane_id` | - | 차량이 연결된 MGeo 링크 ID |
| `valid`, `confidence` | - | 전처리 결과의 유효성과 신뢰도 |

### 계산 과정

1. `lane_id`에 해당하는 중심선을 찾습니다.
2. 중복 중심점과 길이가 0인 선분을 제외합니다.
3. 차량 위치에서 가장 가까운 중심선 위의 점을 구합니다.
4. 차선 진행방향의 왼쪽 법선에 차량 위치를 투영합니다.
5. 왼쪽은 양수, 오른쪽은 음수인 편차를 계산합니다.
6. 편차를 차선 반폭으로 나눠 정규화합니다.

```text
normalized_deviation = deviation_m / (lane_width_m / 2)
```

정규화 편차는 중심에서 `0`, 왼쪽 경계에서 약 `+1`, 오른쪽 경계에서 약 `-1`입니다.

### 출력

| 필드 | 단위 | 설명 |
|---|---:|---|
| `deviation_m` | m | 차선 중심 기준 좌우 편차 |
| `normalized_deviation` | - | 차선 반폭 기준 정규화 편차 |
| `lane_width_m` | m | 해당 위치에서 보간한 차선 폭 |
| `closest_x`, `closest_y` | m | 중심선 위의 최근접점 |
| `tangent_x`, `tangent_y` | - | 차선 진행방향 단위벡터 |
| `normal_x`, `normal_y` | - | 차선 왼쪽 방향 단위벡터 |
| `valid`, `reason` | - | 계산 유효 여부와 실패 원인 |

차로 연결 신뢰도가 `LOW`이거나 위치·차로·차선 폭이 유효하지 않으면 `valid=False`를 반환합니다.

## 3. 차량·차선 방향 차이

핵심 모듈: `runtime/vehicle_lane_heading_difference_calculator.py`

전처리된 차량 방향과 차선 중심 편차 계산 결과의 접선 방향을 입력으로 사용합니다.

```python
from ai.feature.runtime import VehicleLaneHeadingDifferenceCalculator

calculator = VehicleLaneHeadingDifferenceCalculator()
feature = calculator.calculate(observation, lane_feature)

if feature["valid"]:
    heading_difference_rad = feature["heading_difference_rad"]
```

### 입력

| 입력 | 필드 | 설명 |
|---|---|---|
| 전처리 관측값 | `heading_rad` | MGeo +X축 기준 상대차량 방향(rad) |
| 전처리 관측값 | `ego_heading_rad` | MGeo +X축 기준 자차 방향(rad) |
| 전처리 관측값 | `speed_mps` | 상대차량 속력(m/s) |
| 차선 편차 결과 | `tangent_x`, `tangent_y` | MGeo 중심선 점 순서 기준 차로 진행방향 |
| 공통 | `timestamp_ns`, `tracking_id`, `valid`, `confidence` | 시각·차량 식별 및 유효성 |

### 계산

```text
vehicle_heading_rad = fold(ego_heading_rad - vehicle_map_heading_rad)
lane_heading_rad = fold(ego_heading_rad - lane_map_heading_rad)
heading_difference_rad = fold(vehicle_heading_rad - lane_heading_rad)
```

MGeo 중심선 접선이 차량 진행 방향과 반대라면 접선을 뒤집은 뒤 차이를 계산합니다. 따라서 결과 범위는 `[-π/2, π/2]`이며 차선 전방은 `0`, 왼쪽은 음수, 오른쪽은 양수입니다.

이 피처는 차선 중심선의 저장 방향과 관계없이 차량이 차선에 대해 얼마나 틀어졌는지를 나타냅니다. 반대 방향 접선을 차량 방향에 맞춰 뒤집으므로 역주행 여부는 이 값만으로 판단하지 않습니다.

속력이 `0.5 m/s` 미만이면 `LOW_SPEED`로 무효화하고, `0.8 m/s` 이상이면 방향 계산을 재개합니다. 두 기준 사이에서는 직전 활성 상태를 유지합니다.

### 차체 방향과 이동 방향

- 차체 방향: 차량 앞부분이 향하는 방향이며 실제 피처 입력으로 권장합니다.
- 이동 방향: 연속된 위치 변화로 추정한 방향이며 정지·저속·센서 노이즈 구간에서 불확실할 수 있습니다.
- 현재 센서 샘플의 `heading_rad`는 이동 방향 추정값이고, GT의 `heading_rad`는 차체 방향입니다.
- 방향을 얻지 못했거나 신뢰할 수 없으면 `0` 대신 `valid=False`와 실패 사유를 반환합니다.

### 출력

| 필드 | 단위 | 설명 |
|---|---:|---|
| `ego_heading_rad` | rad | 자차 전방 기준값 `0` |
| `vehicle_heading_rad` | rad | 자차 전방 기준 상대차량 방향 |
| `lane_heading_rad` | rad | 자차 전방 기준 차선 방향 |
| `heading_difference_rad` | rad | 차량 방향과 차선 진행 방향의 부호 있는 차이 |
| `heading_source` | - | `GT_BODY_HEADING`, `MOVEMENT_ESTIMATE` 등 방향 출처 |
| `valid`, `reason` | - | 계산 유효 여부와 실패 원인 |

### 모델 입력과 이상 점수

실시간 피처 함수는 계산할 수 없는 방향을 임의의 값으로 바꾸지 않고 `heading_difference_rad=None`, `valid=False`로 반환합니다. 모델 입력을 만드는 단계에서 다음과 같이 변환합니다.

| 모델 입력 | 유효한 방향 | 무효한 방향 |
|---|---:|---:|
| `heading_diff` | 실제 `heading_difference_rad` | `0.0` |
| `heading_valid` | `1` | `0` |
| `speed_mps` | 실제 속력 | 실제 속력 |

`heading_valid`는 모델에 전달하는 입력이면서 heading 오차를 계산할 때 사용하는 마스크입니다. `heading_valid` 자체의 복원 오차는 차량 행동 이상 점수에 포함하지 않습니다.

```text
heading_error = heading_valid * (input_heading - reconstructed_heading) ** 2
heading_mse = sum(heading_error) / sum(heading_valid)
```

5초 구간에 유효한 heading이 하나도 없으면 heading MSE를 0으로 간주하지 않고 해당 피처의 점수를 제외합니다. 실제 추론에서는 GT를 사용하지 않으며, 센서 입력과 모델 복원값 사이의 오차만 계산합니다. GT는 개발 단계의 센서 피처 검증에만 사용합니다.

## 4. 차선 중심선 곡률

핵심 모듈: `runtime/lane_curvature_calculator.py`

MGeo 차선 중심선을 1m 간격으로 재샘플링하여 차로별 곡률을 미리 계산합니다. 이후 전처리된 차량 관측값의 `lane_id`, `position_x`, `position_y`를 이용해 차량의 차선 투영 위치에 해당하는 곡률을 보간하여 조회합니다.

```python
from ai.feature.runtime import LaneCurvatureCalculator

calculator = LaneCurvatureCalculator(mgeo_links, sample_interval_m=1.0)
feature = calculator.calculate(observation)

if feature["valid"]:
    curvature = feature["curvature_per_m"]
```

- `curvature_per_m`: 부호 있는 차선 곡률(m⁻¹)
- 양수: 좌회전, 음수: 우회전, 0에 가까움: 직선
- 계산 불가능 시 `valid=False`와 `reason` 반환
- 곡률 계산에는 자차 센서값을 직접 사용하지 않으며, 차량 위치는 계산된 지도 곡률을 조회하는 데 사용

검증 및 그래프 생성:

```bash
python ai/feature/validation/validate_lane_curvature.py
```

결과 폴더: `output/lane_curvature_feature/`

## 5. 단일 시점 7피처 통합

핵심 모듈: `runtime/feature_sample_calculator.py`

`FeatureSampleCalculator`는 공통 전처리 관측값 하나를 받아 기존 피처 계산기를 호출하고, 모델 입력의 한 시점에 해당하는 `(7,)` 샘플을 생성합니다. 운영 코드에서는 MGeo 링크 정보로 계산기를 한 번만 생성하고 같은 객체를 계속 사용합니다.

피처 순서와 단위는 다음과 같이 고정합니다.

| 순서 | 피처 | 기존 계산기 출력 | 단위 |
|---:|---|---|---:|
| 1 | `d` | `deviation_m` | m |
| 2 | `v_long` | `v_long` | m/s |
| 3 | `v_lat` | `v_lat` | m/s |
| 4 | `a_long` | `a_long` | m/s² |
| 5 | `a_lat` | `a_lat` | m/s² |
| 6 | `heading_error` | `heading_difference_rad` | rad |
| 7 | `lane_curvature` | `curvature_per_m` | m⁻¹ |

`FEATURE_NAMES` 상수가 위 순서를 정의합니다. 모델이나 시계열 버퍼에서 배열 위치를 임의로 변경하지 않습니다.

### 실시간 사용

```python
from ai.feature.runtime import FeatureSampleCalculator

calculator = FeatureSampleCalculator(mgeo_links)
sample = calculator.calculate(observation)

if sample["valid"]:
    model_input_at_timestamp = sample["values"]
```

`observation`은 `PREPROCESSING_INTERFACE.md`의 차량별 전처리 딕셔너리입니다. 계산기는 차선 중심 편차, 차량·차선 방향 차이, 차선 곡률을 계산하고 차량 위치의 시간 변화로 종·횡 속도와 가속도를 계산합니다.

속도와 가속도 및 저속 방향 유효성은 과거 관측값을 사용하므로 `tracking_id`별로 계산 상태를 분리해 유지합니다. 차량이 소실되거나 ID 수명이 끝나면 `reset(tracking_id)`를 호출합니다. 전체 실행 상태를 초기화할 때는 인자 없이 `reset()`을 호출합니다.

### 출력

| 필드 | 설명 |
|---|---|
| `timestamp_ns` | 입력 관측 시각 |
| `tracking_id` | 차량 추적 ID |
| `lane_id` | 피처 계산에 사용한 전처리 차로 ID |
| `feature_names` | 모델 입력 배열의 고정 피처 순서 |
| `features` | 이름으로 조회할 수 있는 7개 피처 딕셔너리 |
| `values` | 모델에 전달할 수 있는 고정 순서의 길이 7 배열 |
| `valid_mask` | 각 `values` 원소의 유효 여부를 나타내는 길이 7 배열 |
| `valid` | 7개 피처가 모두 유효한지 나타내는 값 |
| `reasons` | 피처별 무효 사유, 유효하면 `None` |

`features`가 의미를 가진 기준 결과이며 `values`는 `FEATURE_NAMES` 순서로 `features`에서 생성합니다. 두 값을 별도로 계산하지 않습니다. 로그와 검증에서는 `features`를 사용하고, 모델 입력 및 `(25, 7)` 시계열 버퍼에는 `values`와 `valid_mask`만 저장하는 것을 권장합니다.

초기 관측에서는 위치 이력이 부족하여 속도나 가속도가 `None`일 수 있습니다. 이 경우 해당 위치의 `valid_mask`는 `False`가 되고 `reasons`에 `VELOCITY_HISTORY_INSUFFICIENT` 또는 `ACCELERATION_HISTORY_INSUFFICIENT`가 기록됩니다. 계산할 수 없는 값을 임의의 0으로 대체하지 않습니다.

이 모듈은 한 시점의 `(7,)`만 생성합니다. 차량별 최근 25개 샘플을 쌓아 `(25, 7)`을 만드는 처리, 정규화 및 모델 호출은 별도의 시계열·추론 파이프라인에서 담당합니다.

### 샘플 결과 생성

저장된 센서 전처리 결과에서 유효한 통합 샘플 10개를 생성하려면 다음 명령을 실행합니다.

```bash
python ai/feature/validation/generate_feature_samples.py
```

결과는 `output/feature_samples/feature_samples_10.jsonl`에 저장됩니다. 각 줄은 차량 한 대의 한 시점에 대한 통합 결과이며, 샘플 생성에도 운영과 동일한 `FeatureSampleCalculator`를 사용합니다.

## 저장 데이터 검증

- `validation/lidar_sample_data_adapter.py`: 저장된 LiDAR·GPS·IMU 파일을 시간순 프레임으로 읽어 실시간 계산기를 호출하는 어댑터. 이 레거시 파일 어댑터는 세 센서 모두 기록된 호스트 수신 시각으로 보간한다. LiDAR 내부 획득 시각은 패킷을 프레임으로 묶는 데만 사용한다. 네트워크 지연 자체는 보정하지 않으므로 결과를 센서 획득 시각 정합 정확도로 해석하지 않는다.
- `validation/validate_velocity_acceleration.py`: 속도·가속도 결과를 GT와 비교해 CSV와 그래프를 생성하는 검증 코드
- `validation/prepare_preprocessed_sample_data.py`: 저장 데이터를 공통 전처리 형식으로 변환하는 코드
- `validation/validate_preprocessed_sample_data.py`: GT·센서 전처리 값을 비교하는 검증 코드

검증 시 GT 위치와 LiDAR 위치는 모두 `PositionMotionCalculator`에 입력됩니다. 두 데이터는 동일한 시간창, 속도 계산, 가속도 계산, 차선 투영 공식을 사용하며 입력 위치의 출처만 다릅니다.

```bash
python ai/feature/validation/validate_velocity_acceleration.py
```

결과 폴더: `output/velocity_acceleration_feature/`

- `gt_lidar_velocity_acceleration_comparison.csv`: 시각별 GT·LiDAR 속도/가속도와 오차
- `gt_lidar_velocity_comparison.svg`: GT·LiDAR 종/횡 속도 비교
- `gt_lidar_acceleration_comparison.svg`: GT·LiDAR 종/횡 가속도 비교
- 동일한 그래프의 고해상도 PNG 파일

GT는 실시간 계산 입력에 사용하지 않고 검증에만 사용합니다.

차선 중심 편차 검증:

```bash
python ai/feature/validation/validate_lane_center_deviation.py
```

결과 폴더: `output/lane_center_deviation_feature/`

- `gt_sensor_lane_center_deviation_comparison.csv`: 시각별 GT·센서 편차와 오차
- `gt_sensor_lane_center_deviation_comparison.png`: matplotlib 비교 그래프
- `gt_sensor_lane_center_deviation_comparison.svg`: 벡터 형식 비교 그래프

차량·차선 방향 차이 검증:

```bash
python ai/feature/validation/validate_vehicle_lane_heading_difference.py
```

결과 폴더: `output/vehicle_lane_heading_difference_feature/`

- `gt_sensor_vehicle_lane_heading_difference_comparison.csv`: 시각별 GT·센서 방향 차이와 원형 각도 오차
- `gt_sensor_vehicle_lane_heading_difference_comparison.png`: matplotlib 비교 그래프
- `gt_sensor_vehicle_lane_heading_difference_comparison.svg`: 벡터 형식 비교 그래프
- `gt_sensor_vehicle_lane_heading_difference_low_speed_filtered.csv`: 저속 무효화를 적용한 GT와 센서 비교 결과
- `gt_sensor_vehicle_lane_heading_difference_low_speed_filtered.png`: 저속 무효화를 적용한 비교 그래프
- `gt_sensor_vehicle_lane_heading_difference_low_speed_filtered.svg`: 저속 무효화를 적용한 벡터 그래프
