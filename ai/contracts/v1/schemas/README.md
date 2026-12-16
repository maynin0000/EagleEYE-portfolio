# 계약 schema

MappedTrackBatch, FeatureFrame, FeatureWindow, AnomalyPrediction을 버전별 파일로 정의할 자리다. 필수 필드·단위·null·mask 의미와 생산자/소비자를 함께 기록한다.

현재 구현된 계약:

- `PreprocessedObservation 1.2.0`: `eagleeye_ai.contracts.PreprocessedObservation`
- producer: 센서 매핑 파이프라인과 `scripts/export_preprocessed_observations.py`
- consumer: Feature 계산 모듈
- 직렬화: UTF-8 JSONL, 한 줄에 차량 관측 하나

`valid`는 위치를 후속 계산에 사용할 수 있다는 기존 호환 필드다. 위치·속도·방향·차로의 실제 유효성은 각각 `*_valid`를 확인한다. 값이 없으면 숫자 `0`이나 문자열 빈 값으로 바꾸지 않고 JSON `null`을 사용한다.

`measurement_timestamp_ns`는 마지막 실제 측정 시각, `measurement_accepted`는 그 측정의 필터 수용 여부다. `position_std_m`과 `speed_std_mps`는 각각 필터 공분산의 x·y축 대각 분산 중 큰 값의 제곱근이며 GT 오차가 아니다. 예측 상태는 `measurement_age_ms <= 300` 및 `position_std_m <= 2.0`일 때만 `confidence=HIGH`가 될 수 있다. 불확실성이 없거나 경계를 넘으면 값은 보존하되 `confidence=LOW`와 사유를 기록한다.
