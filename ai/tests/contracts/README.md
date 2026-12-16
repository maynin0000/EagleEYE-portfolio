# 계약 테스트

ai/contracts의 schema와 example을 생산자·소비자가 함께 검증한다. 이름·단위·필수 필드·mask 모양·version 불일치가 실패해야 한다.

`tests/unit/contracts/test_preprocessing.py`가 `PreprocessedObservation 1.2.0`의 결측값, 필드별 유효성, provenance, tracking ID, 측정 시각·불확실성 및 timestamp 규칙을 검증한다.
