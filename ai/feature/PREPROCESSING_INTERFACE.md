# AI 피처 공통 입력 전처리 요청

## 목적

센서 원본 데이터를 처리해 AI 피처가 공통으로 사용할 **차량별 위치 관측값**을 5 Hz(0.2초 간격)로 제공한다.

## 전처리 담당 범위

1. LiDAR에서 차량을 검출한다.
2. 프레임 사이 동일 차량에 같은 `tracking_id`를 부여한다.
3. GPS·IMU와 센서 장착 위치를 반영해 차량 위치를 MGeo 좌표로 변환한다.
4. 가능하면 차량을 MGeo 차로에 연결해 `lane_id`를 제공한다.
5. 입력 누락이나 신뢰할 수 없는 결과를 표시한다.

차선 중심 최근접점, 접선·법선, 차선 폭 보간, 속도·가속도 및 차선 편차 계산은 **피처 모듈에서 담당**한다.

## 필수 출력

한 시점에 검출된 차량들을 목록으로 반환한다.

```python
[
    {
        "schema_version": "1.1.0",
        "timestamp_ns": 1788932956193845000,  # 관측 시각(ns)
        "tracking_id": 1,                     # 주행 중 유지되는 차량 ID
        "camera_tracking_id": 7,              # 카메라 원본 추적 ID

        "relative_x": 10.2,     # 센서 기반, 자차 기준 앞(+)·뒤(-) 거리(m)
        "relative_y": -0.3,     # 센서 기반, 자차 기준 왼쪽(+)·오른쪽(-) 거리(m)
        "position_x": 659.2,    # 센서 기반, 상대 차량의 MGeo X 위치(m)
        "position_y": -1013.3,  # 센서 기반, 계산한 상대 차량의 MGeo Y 위치(m)
        "heading_rad": 2.30,      # MGeo +X축 기준 상대차량 방향(rad), 미측정 시 None
        "ego_heading_rad": 2.31,  # MGeo +X축 기준 자차 방향(rad), 미측정 시 None
        "speed_mps": 11.7,        # 상대차량의 지도 기준 속력(m/s), 미측정 시 None

        "lane_id": "A219AR140014",  # MGeo 링크 idx, 미연결 시 None

        "valid": True,          # 피처 계산 가능 여부
        "confidence": "HIGH",  # 관측 신뢰도: HIGH 또는 LOW
        "reason": None,         # 비정상·저신뢰 원인, 정상이면 None

        # 각 필드는 전체 valid와 별도로 유효성과 출처를 제공한다.
        "position_valid": True,
        "position_source": "LIDAR_CENTER_MEASUREMENT",
        "position_confidence": 0.85,
        "position_reason": None,
        "speed_valid": True,
        "speed_source": "STATE_FILTER",
        "speed_confidence": 0.85,
        "speed_reason": None,
        "heading_valid": True,
        "heading_source": "VELOCITY_DIRECTION",
        "heading_confidence": 0.85,
        "heading_reason": None,
        "lane_valid": True,
        "lane_source": "MGEO_LINK",
        "lane_reason": None,
        "lidar_matched": True,
        "measurement_age_ms": 0.0,
        "tracking_status": "MEASURED",
    }
]
```

## 처리 규칙

- 출력 주기: 5 Hz, 0.2초 간격
- 위치 단위: m, 각도 단위: rad, 시간 단위: ns
- `tracking_id`별 timestamp는 항상 증가해야 한다.
- 같은 차량은 프레임 사이 동일한 `tracking_id`를 유지한다.
- `relative_y`는 차량 진행 방향 기준 왼쪽을 양수로 한다.
- 계산할 수 없는 필드는 임의의 `0` 대신 `None`을 사용한다.
- 유효하지 않은 관측은 `valid=False`와 `reason`으로 구분한다.
- `valid`는 기존 Feature 입력과 호환되는 위치 유효성이다. 속도·방향·차로는 각각 `*_valid`를 확인한다.
- 센서 실측, 필터 예측과 미측정 상태는 `*_source`로 구분한다.
- `tracking_id`는 재연결 후 유지되는 fusion ID이며 `camera_tracking_id`와 구분한다.
- 공통 JSONL 계약 버전은 `schema_version=1.1.0`이다.

## 최신 센서 매핑 출력 변환

```bash
python ai/scripts/export_preprocessed_observations.py \
  --states ai/runs/story156/vehicle_states.csv \
  --associations ai/runs/story155/lidar_vehicle_associations.csv \
  --output ai/runs/story179/sensor_observations.jsonl
```

변환기는 위치·속도·방향을 임의의 `0`으로 채우지 않는다. 차량 상태 출력에 Story 178의 안정화된 `heading_rad`, `heading_valid`, `heading_source`, `heading_reason`이 있으면 그대로 보존한다. 저속 또는 속도 초기화 전에는 `heading_rad=null`, `heading_valid=false`를 출력한다.

권장 실패 사유:

```text
TARGET_NOT_DETECTED
EGO_POSE_MISSING
TIMESTAMP_OUT_OF_RANGE
LANE_NOT_FOUND
LOW_CONFIDENCE
```

## 완료 조건

- 여러 차량에 서로 다른 `tracking_id`가 할당된다.
- 동일 차량의 ID가 프레임 사이 유지된다.
- 차량별 상대 위치와 MGeo 위치가 5 Hz로 제공된다.
- 차로 연결이 가능하면 `lane_id`가 제공된다.
- 정상 관측과 유효하지 않은 관측 예시가 제공된다.

## GT 비교 권장

전처리 결과가 이후 모든 피처에 영향을 주므로, 동일 timestamp의 GT와 비교해 정확도를 점검하는 것을 권장한다. GT는 검증에만 사용하고 실환경 전처리 입력에는 사용하지 않는다.

| 전처리 결과 | 비교할 GT |
|---|---|
| `relative_x`, `relative_y` | `rel_x`, `rel_y` |
| `position_x`, `position_y` | `sus_x`, `sus_y` |
| `heading_rad` | `sus_yaw`을 rad로 변환한 값 |
| `ego_heading_rad` | `pat_yaw`을 rad로 변환한 값 |
| `speed_mps` | `sus_speed_kph`를 m/s로 변환한 값 |

최소 확인 항목:

- 위치·방향 MAE와 최대 오차
- 유효 관측률과 미검출 구간
- GT와 센서 timestamp 차이
- `tracking_id` 변경 횟수
- 차로 매칭 성공률

비교 CSV와 시간에 따른 GT·센서값 그래프를 함께 제공하면 피처 계산 오류와 전처리 오류를 구분하기 쉽다.
