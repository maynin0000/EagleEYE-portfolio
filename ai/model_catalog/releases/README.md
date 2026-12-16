# 모델 release 기록

- [`tcn-gt-0.1.0.json`](tcn-gt-0.1.0.json): GT 전용 첫 복원 실험. 정상 후보 test 오경보 1/247창. 이상 재현율은 미측정이며 배포 모델이 아니다. 공유 가중치는 Git LFS의 `ai/weights/tcn-gt-0.1.0.pt`에 있으며 `git lfs pull`로 받는다.

버전마다 weight checksum·저장 위치·dataset/split/scaler ID·Feature 순서·학습 config·commit·평가 결과를 기록한다. .pt/.onnx 등 모델 본문은 ai/weights에 둔다. 현재 배포 모델은 없다.
