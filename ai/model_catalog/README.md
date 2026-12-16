# Model catalog

배포 가능한 모델의 메타데이터를 버전 관리한다. 가중치 파일은 `ai/weights/` 또는 팀 공유 스토리지에 두고 Git에 올리지 않는다.

각 모델 release에는 `model_version`, weight checksum·외부 위치, dataset/scaler ID, Feature 순서, 학습 config, commit SHA, 평가 지표를 기록한다.
