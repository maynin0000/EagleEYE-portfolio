# AI 내부 계약

AI 단계 사이의 직렬화 가능한 계약을 버전별로 관리한다. 현재 기본 버전은 `v1`이다.

- `schemas/`: JSON Schema 또는 동등한 기계 검증 schema
- `examples/`: producer와 consumer가 함께 사용하는 최소 fixture
- optional field 추가는 minor, 이름·단위·의미·필수 여부 변경은 major version 변경으로 처리한다.
- ROS 2 외부 계약은 이 디렉터리가 아니라 `docs/spec/06-토픽인터페이스ICD.md`와 `docs/spec/12-AI계약.md`가 기준이다.

구현할 계약은 `MappedTrackBatch`, `FeatureFrame`, `FeatureWindow`, `AnomalyPrediction`, `ConfirmedEvent`이며 세부 결정은 `ai/docs/AI_협업_구조_및_ERD_연동_결정.md`를 따른다.

현재 센서 매핑과 Feature 모듈 사이에는 `PreprocessedObservation 1.2.0`을 사용한다. Python 구현은 `ai/src/eagleeye_ai/contracts`, 공유 예시는 `v1/examples/preprocessed_observations.jsonl`에 있다. 예측 상태는 마지막 측정 시각, 측정 후 경과 시간, 위치·속도 표준편차를 함께 보존한다. 피처 입력에는 경과 시간 300 ms 이하와 위치 표준편차 2.0 m 이하인 예측만 허용한다.
