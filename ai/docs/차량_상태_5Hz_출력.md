# 공통 차량 상태: 5 Hz

`active_model.yaml`의 mapped_track_hz / feature_hz / inference_hz는 모두 5다.
기록 데이터의 `validate_vehicle_state.py`에도 실제 200,000,000 ns 출력 시계를 적용한다.
ROS `perception_node`의 `/perception/tracks`도 별도 `tracks.rate_hz=5.0` 타이머로 발행한다.
자차 pose 타이머(`publish.rate_hz=20.0`)와 분리한다. 현재 ROS 노드는 LiDAR/레이더 경로이며
이 문서의 YOLO 융합 재생 경로와 동일한 구현은 아니다. 실환경 처리 성능은 별도 측정이 필요하다.

- 시계 범위: `frame_sync.csv`의 최초~최종 LiDAR 시각. 없으면 association 시각을 사용한다. GT로 범위를 만들지 않는다.
- 필터는 각 원본 관측 시각에 한 번 갱신한다. 출력 시각으로 관측을 옮기거나 같은 관측을 재입력하지 않는다.
- 출력 시각까지 도착한 관측만 이용해 필터 복사본을 예측한다. 출력이 원본 필터의 시각·상태를 변경하지 않는다.
- `timestamp_ns`는 출력 시각, `source_timestamp_ns`는 가장 최근 association 처리 시각이다.
- `measurement_age_ms`는 마지막 **수용된** 위치 관측 이후 시간이다. 원본 association 시각과 다를 수 있다.
- 관측과 출력이 일치하면 기존 상태, 그 사이 출력은 PREDICTED, 초기화 중이면 INITIALIZING이다.
- 필터 설정의 예측 한계 0.4초를 넘으면 LOST와 빈 위치·속도를 출력한다. Fusion ID는 최대 3초까지 별도 기억한다.
- AI 피처의 허용 예측 공백은 별도로 0.2초다. 0.4초 예측값 모두가 유효한 학습 입력은 아니다.
- `relative_x/y`와 Ego 위치는 출력 시각 기준이다. 현재 GPS·IMU 어댑터와 Camera-LiDAR 동기화는 오프라인 보간/최근접 방식이므로 전체 경로가 인과적 실시간 처리라는 뜻은 아니다.
- 차량이 한 대도 없는 출력 시각도 `.ticks.csv`에 남긴다. 누락된 출력 시각을 평가 분모에서 삭제하지 않는다.
- 활성 `morai-track-reassociation-v2.1.0`은 3초 이내 Fusion ID 복구를 목표로 하며, 1초를 넘긴 복구는 Kalman·방향 상태를 재초기화한다. 단일 차량 LiDAR 위치 이상값 때문에 동일 Camera ID가 새 Fusion ID로 분리되는 경우를 막는다. 실제 가림 복구율은 가시성 주석이 있는 다중 차량 데이터로 추가 검증해야 한다.

수집기, 원본 센서 데이터, 차량 중심 보정값, 필터 노이즈 및 gate는 이 변경에서 수정하지 않는다.
