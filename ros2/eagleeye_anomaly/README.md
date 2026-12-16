# 7개 피처 TCN 실시간 이상 점수

`/perception/tracks`의 5 Hz Camera–LiDAR 융합 상태를 받아 MGeo 차로를 찾고 `FeatureSampleCalculator`로 7개 피처를 계산한다. 트랙마다 최근 25개 유효 샘플을 보관해 매 0.2초 TCN 복원 점수를 `/ai/anomaly`에 발행한다. `TrackedObject.id == 0`은 ROS 계약에서 추적 번호 없음이므로 제외한다. 전처리 JSON의 `fusion_track_id == 0` 보존 규칙과 구분한다.

상태 시각은 배열의 `header.stamp`만 사용한다. `published_at`과 호스트 수신 시각은 피처 계산에 사용하지 않는다. 측정 상태는 accepted와 confidence 0.7 이상, 실제 `measurement_stamp` 이후 설정된 0.3초 이내를 요구한다. 예측 상태는 마지막 측정 후 0.3초 이내이면서 위치 추정 표준편차가 2.0 m 이하일 때만 사용한다. 공분산이 없으면 예측은 사용하지 않는다. 5 Hz 간격이 80 ms 넘게 벗어나거나 차로·방향·속도가 유효하지 않으면 해당 트랙의 윈도우를 다시 쌓는다. 결측값을 GT나 근처 샘플로 채우지 않는다. 정지·저속에서는 기존 방향 피처가 무효이므로 점수를 내지 않는다.

학습한 체크포인트는 Git에 포함되지 않는다. 실행 전에 WSL ROS 환경에서 `eagleeye_msgs`, `eagleeye_common`, `eagleeye_anomaly`를 빌드하고 PyTorch·PyYAML 및 `ai` 패키지를 설치한다. 카메라 융합 GPU 의존성은 `ros2/eagleeye_perception/scripts/setup_camera_fusion.sh`를 따른다.

```bash
cd /path/to/S15P21A205/ros2
source ~/.ros_env
colcon build --packages-select eagleeye_msgs eagleeye_common eagleeye_anomaly eagleeye_perception eagleeye_bringup
source install/setup.bash
bash eagleeye_bringup/scripts/bringup.sh perception camera_fusion:=true anomaly:=true anomaly_checkpoint:=/absolute/path/model.pt
```

기본 MGeo는 저장소의 KIAPI 링크를 사용한다. 다른 맵으로 수집한 경우 노드의 `mgeo.link_set` 파라미터에 해당 맵의 `link_set.json`을 지정해야 한다. 모델의 실제 MORAI 정확도는 독립 수집 run으로 별도 평가한다.
