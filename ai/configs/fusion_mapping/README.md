# fusion_mapping 설정

센서 연결·자차 보정·지도 좌표 추적에 필요한 파라미터를 관리한다. 파일명을 목적·실험별로 구분하고 기본값 변경은 해당 모듈 담당이 리뷰한다.

단위·허용 범위·설정 버전을 명시한다. 활성 채널과 주기는 [pipelines](../pipelines/README.md)에서 정의하며 이 폴더에 중복 정의하지 않는다.

## 센서 rig 정합

[`sensor_rig_calibration.json`](sensor_rig_calibration.json)은 MORAI에 선언된 Camera와 LiDAR pose에 공통으로 적용하는 Ego 기준 yaw 보정이다. 센서 원점과 Camera-LiDAR 상대 관계는 유지한다. `morai-camera-lidar-rig-v1.0.0`은 `development-alignment-v1`의 보정용 6개 run에서 산출하고, 같은 batch가 섞이지 않은 검증용 7개 run에서 확인했다.

## 차량 중심점 보정

[`vehicle_center_calibration.json`](vehicle_center_calibration.json)은 LiDAR 표면점에서 차량 중심점을 추정하는 보정의 단일 설정이다. Python 3.10에서도 별도 설정 파서 의존성 없이 읽을 수 있다.

- `calibration_set_version`: 결과에 함께 기록하는 보정 버전
- `source`: MORAI 버전, 차량 제원 및 offset 산출 근거
- `calibration_split_id`: 보정 구간과 검증 구간을 분리한 data catalog 키
- `profiles`: 차종별 크기와 관측 방향별 반치수 대비 중심 offset 비율
- `uncertainty`: 점 개수·거리 분산·차종/방향 불확실성의 covariance 반영값

기존 `vehicle_center_calibration.json`의 `morai-center-v1.0.0`은 과거 결과 재현용으로 보존한다. 활성 기본값인 [`vehicle_center_calibration_v2.json`](vehicle_center_calibration_v2.json)의 `morai-center-v2.0.0`은 공통 rig yaw를 적용한 뒤 다시 산출한 값이다. 다른 차종이나 다른 MORAI 판본에 그대로 덮어쓰지 않고 새 profile 또는 새 calibration version을 추가한다.

## 차량 상태 필터

[`vehicle_state_filter.json`](vehicle_state_filter.json)은 속도 초기화, 동적 측정 잡음, process noise와 innovation gate의 단일 설정이다.

- 첫 관측은 위치만 출력하며 `velocity_valid=false`로 둔다.
- 두 번째 유효 관측의 시간·거리 gate를 통과해야 속도를 초기화한다.
- Story 155의 중심 covariance에 point count, range spread, association confidence를 반영하여 측정 covariance를 만든다.
- innovation Mahalanobis distance가 `9.21`을 초과한 측정은 상태 갱신과 measurement age 초기화에 사용하지 않는다.
- calibration 구간에서 CV와 CA의 위치 MAE와 속도 MAE 합이 작은 모델을 선택한다.

`morai-state-filter-v1.0.0`은 `sample_data-center-v1` calibration 구간에서 CA를 선택했다. 잠긴 validation 구간 결과는 위치 MAE `0.1827 m`, 속도 MAE `0.4095 m/s`로 각각 기준 `0.3 m`, `0.5 m/s`를 충족한다.

## 이동 방향 안정화

[`motion_heading.json`](motion_heading.json)은 속도 벡터 기반 이동 방향의 저속 hysteresis, 활성화 확인 횟수, 최대 회전율과 입력 누락 시간을 관리한다.

- `activation_speed_mps`, `deactivation_speed_mps`: 방향 활성·비활성 속도 경계
- `activation_confirmations`: 재활성화 전에 필요한 연속 관측 수
- `maximum_turn_rate_radps`, `turn_rate_margin_rad`: 순간 반전 제거 기준
- `maximum_gap_seconds`: 장기 누락 후 상태를 초기화하는 기준

차체 방향 센서가 추가되기 전까지 출력의 `heading_source`는 `VELOCITY_DIRECTION` 또는 `HELD_VELOCITY_DIRECTION`이다. 저속·초기화·속도 누락 상태는 `heading_valid=false`와 사유 코드로 전달한다.

## Tracking ID 재연결

[`track_reassociation.json`](track_reassociation.json)은 Camera Tracking ID가 바뀌었을 때 기존 Fusion Track ID를 유지할 조건을 관리한다.

- `max_missing_seconds`: 기존 상태를 재연결 후보로 유지할 최대 누락 시간
- `retirement_seconds`: 더 이상 후보로도 보존하지 않을 시간
- `kinematic_reinitialization_seconds`: 동일 ID를 복구하더라도 운동 필터를 새 관측으로 다시 시작할 누락 시간
- `max_prediction_distance_m`, `prediction_distance_growth_mps`: 기본 위치 gate와 누락 시간에 따른 증가분
- `max_velocity_difference_mps`: 속도 gate
- `max_heading_difference_rad`, `max_appearance_distance`: 진행 방향·appearance gate
- `ambiguity_margin`: 최상위 두 후보가 비슷할 때 강제 연결하지 않는 기준
- `*_weight`: gate를 통과한 후보의 점수 계산 비중

활성 `morai-track-reassociation-v2.1.0`은 상태 예측 0.4초, 운동 상태 재초기화 1초, Fusion ID 기억 3초를 분리한다. BoT-SORT 외형이 유지되고 다른 차량 관측은 정상 연결되는 프레임에서 한 차량의 LiDAR 중심만 갑자기 튀면, 해당 측정값을 버리고 기존 Fusion ID와 마지막 정상 지도 상태를 유지한다. 예측 위치는 벗어났어도 마지막 정상 위치에 가까운 동일 Camera ID 관측은 기존 ID에 다시 연결한다. 여러 차량의 지도 위치가 동시에 이동한 프레임은 이 단일 차량 이상값 규칙을 적용하지 않는다. `v2.0.0`은 13개 개발 run에서 ID switch 합계를 `4→1`로 줄인 이전 버전이며, `track_reassociation_v1.json`은 과거 1초 설정 재현용이다. 물리적 가림 복구율은 가시성 주석이 있는 새 run에서 검증해야 한다.
