# fusion_mapping

역할: 센서 연결·자차 보정·지도 좌표 추적.

입출력: 검출·센서 관측·Ego·지도 → MappedTrackBatch.

track lifecycle·기준 차로·측정/예측·센서 age를 전달한다. Feature와 이상점수를 중복 계산하지 않는다.

`synchronize_to_lidar`는 LiDAR 획득 시각을 기준으로 가장 가까운 Camera·GPS·IMU 관측을 선택한다. 기본 허용 시각 차이는 Camera 100 ms, GPS 200 ms, IMU 100 ms다. 범위를 벗어나거나 누락된 입력은 `None`과 센서별 사유 코드로 반환하며 숫자 0으로 대체하지 않는다. 입력 timestamp는 센서별로 엄격히 증가해야 한다.

Camera는 MORAI 패킷 헤더의 초·나노초를 획득 시각으로 사용한다. VLP-16 LiDAR는 UDP payload의 1200 byte 위치에 있는 `시 정각 이후 마이크로초`를 사용하며, 호스트 수신 시각은 가장 가까운 epoch hour를 복원하는 데만 사용한다. 같은 LiDAR 획득 시각을 가진 패킷만 한 스캔으로 묶고 임의의 수신 시각 구간으로 재구성하지 않는다. 잘못된 길이·범위의 timestamp와 역행하는 LiDAR 시각은 즉시 오류로 처리한다.

`project_lidar_to_image`는 센서 장착 위치·방향과 Camera intrinsic을 적용해 LiDAR 점을 영상에 투영한다. `associate_lidar_to_tracks`는 bbox 내부의 최근접 유효 깊이 군집을 선택하며 같은 원본 점을 두 Tracking ID에 중복 배정하지 않는다.

LiDAR 군집의 중앙값은 차량 표면 관측인 `surface_relative_*`로 유지한다. `estimate_vehicle_center`는 버전이 지정된 차종·관측 방향별 offset을 센서 방사 방향에 적용하여 `center_relative_*`를 별도로 만든다. 수평 중심은 차종 길이·폭과 보정 비율로, Ego ground 기준 수직 중심은 차종 높이의 절반으로 계산한다. 점 개수와 거리 분산, 차종·관측 방향의 불확실성은 `center_covariance_xy`, `center_confidence`, `center_reasons`에 반영한다. 차종이나 방향을 알 수 없으면 설정의 fallback을 사용하되 그 사유를 숨기지 않는다.

차량 상태 필터와 GT 평가는 `center_relative_*`만 사용한다. `surface_relative_*`는 보정 재현과 오차 분석용이며 두 위치를 같은 필드에 저장하지 않는다. 보정 설정은 [`configs/fusion_mapping`](../../../configs/fusion_mapping/README.md), calibration/validation 분할은 [`data_catalog/splits`](../../../data_catalog/splits/sample_data-center-v1.json)에서 버전으로 관리한다.

샘플 검증:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_lidar_association.py ai/datasets/sample_data
```

CSV와 오버레이 영상은 Git에서 제외되는 `ai/runs/story108/`에 생성된다.

중심점 holdout replay:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_vehicle_center.py ai/datasets/sample_data --associations ai/runs/story155/lidar_vehicle_associations.csv
```

`sample_data-center-v1`의 앞 50개 보정 관측은 offset 산출에만 사용하고 이후 관측은 검증에만 사용한다. 현재 고정 검증 구간의 상대 위치 MAE는 `0.1401 m`로 완료 기준 `0.25 m` 이하를 충족한다. GT는 이 검증 CLI에서만 오차 계산에 사용되며 중심점 추정 함수에는 전달되지 않는다.

`relative_to_map`은 Ego FLU 상대 위치와 covariance를 각 시각의 MGeo 지도 좌표로 변환한다. 첫 위치 관측은 `INITIALIZING`이며 속도를 `None`, `velocity_valid=false`로 출력한다. 두 번째 유효 측정부터 속도를 초기화하고, 짧은 측정 누락은 `PREDICTED`, 허용 시간을 넘긴 누락은 `LOST`로 구분한다.

측정 covariance는 중심점 covariance와 LiDAR point count·range spread·association confidence에서 계산한다. `ConstantVelocityTrackFilter`와 `ConstantAccelerationTrackFilter`는 같은 입력으로 비교하며 innovation gate를 넘는 급격한 오연결 측정은 `INNOVATION_REJECTED`로 남기고 예측 상태를 유지한다. 현재 설정 `morai-state-filter-v1.0.0`의 활성 모델은 calibration 구간에서 선택한 CA다.

Ego Motion 및 상태 추정 샘플 검증:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_vehicle_state.py ai/datasets/sample_data
```

CV/CA 고정 split 비교:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_vehicle_state_filters.py ai/datasets/sample_data --associations ai/runs/story155/lidar_vehicle_associations.csv
```

현재 holdout validation 결과는 CA 기준 지도 위치 MAE `0.1827 m`, 속도 MAE `0.4095 m/s`다. 모델 선택은 validation 결과가 아니라 calibration 구간의 위치·속도 MAE 합으로 결정한다.

`MotionHeadingEstimator`는 필터 속도 벡터에서 이동 방향을 계산한다. `0.8 m/s` 이상이 3회 연속 관측될 때 방향을 활성화하고 `0.5 m/s` 미만에서 비활성화한다. 프레임 간 허용 회전율을 넘는 순간적인 방향 반전은 최대 0.6초만 직전 방향을 유지하며 `TURN_RATE_OUTLIER_REJECTED`를 기록한다. 이후에는 방향을 무효화하고 일관된 후보 3개를 확인해 다시 활성화한다. 이 동안 `HEADING_RECOVERY_PENDING`을 기록한다. 저속·속도 부재·초기화 중에도 방향을 `0`으로 채우지 않고 `heading_valid=false`로 출력한다. 값과 정책 버전은 `ai/configs/fusion_mapping/motion_heading.json`에 있다.

`sample_data` 전체 구간에서 위치·속도 결과를 바꾸지 않고 방향 MAE를 `0.0580 rad`에서 `0.0243 rad`로, 최대 오차를 `3.0772 rad`에서 `0.1277 rad`로 줄였다. 이 기준과 파라미터는 `morai-motion-heading-v1.0.0`으로 버전 관리한다.

`MapStateTrackReassociator`는 Camera Tracking ID와 Fusion Track ID를 분리한다. 같은 시각의 관측을 배치로 받아 지도 예측 위치·속도·차로·진행 방향·appearance gate를 통과한 후보를 일대일 할당한다. 카메라 ID가 바뀌어도 3초 이내이면 Fusion ID와 Feature 시계열을 이어 쓴다. 물리 상태는 별도 수명을 사용해 0.4초 이후 `LOST`로 비우고, 1초를 넘겨 ID를 복구하면 Kalman·방향 상태를 재초기화한다. 후보가 없거나 최상위 후보가 모호하면 새 Fusion ID를 만들며 이전 Camera ID, 점수, 예측 거리, memory age와 appearance distance를 출력한다.

ID 재연결 고정 시나리오 검증:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_track_reassociation.py
```

`morai-track-reassociation-v2.1.0`은 기존 3초 ID 기억에 동일 Camera ID의 단일 차량 위치 이상값 보류와 마지막 정상 위치 기반 복구를 더했다. 저장된 2026-09-22 다중 차량 개발 run 9개 중 `005611`의 ID switch가 1→0으로 줄고 다른 8개 run의 연결률·ID switch는 유지됐다. 단, 이 run의 위치·속도 MAE는 소폭 증가했고, 물리적 가림 복구율은 가시성 주석이 없어 측정하지 않았다. `v2.0.0`의 0.5/1/2/3초 복구 결과는 제어 fixture 기준이다.

`assign_lane`은 차량 위치를 MGeo 중심선에 투영하고 heading 및 이전 lane 우선권으로 연결을 안정화한다. `select_target`은 순찰차와 차량 차로의 방향 관계를 사용하며 지도 연결이 불확실하면 `PENDING`을 반환한다.

차로 연결 및 분석 대상 선별 샘플 검증:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_target_selection.py ai/datasets/sample_data
```

테스트는 [unit/fusion_mapping](../../../tests/unit/fusion_mapping/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
