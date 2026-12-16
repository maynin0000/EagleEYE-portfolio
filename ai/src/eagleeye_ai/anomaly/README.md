# anomaly

역할: 학습·window 구성·calibration·추론.

입출력: FeatureFrame/Window → 모델·AnomalyPrediction.

센서 파일이나 GT를 운영 추론에서 직접 읽지 않는다. scaler는 train split으로만 학습한다.

TCN 복원 모델, run 단위 데이터 로더, 학습/보정, checkpoint 추론을 구현했다.
공개 API: `TCNAutoencoder`, `ModelConfig`, `Standardizer`, `Predictor`, `train`, `load_manifest`.
PyTorch 의존성은 `pip install -e "ai[anomaly,test]"`로 설치한다.
실행 진입점은 `ai/scripts/tcn_model.py`이며 자세한 절차는
[TCN 구현과 학습 가이드](../../../docs/TCN_복원모델_구현과_학습_가이드.md)를 따른다.
테스트는 `ai/tests/unit/anomaly/test_tcn.py`, 설정은 `ai/configs/anomaly/tcn_reconstruction.json`이다.
ROS 운영 상태 판정/발행은 포함하지 않는다. 이전 공용 active_model.yaml과 이번 복원 모델 설정을 혼용하지 않는다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
