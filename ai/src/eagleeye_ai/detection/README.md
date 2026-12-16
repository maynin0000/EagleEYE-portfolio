# detection

역할: 카메라 차량 검출·시각 추적.

입출력: 영상·획득시각 → bbox·검출 신뢰도·시각 track ID.

시각 track ID를 영구 차량 ID로 취급하지 않는다. 지도 변환은 fusion_mapping이 맡는다.

`UltralyticsVehicleTracker`가 YOLO와 Ultralytics tracker의 결과를 안정적인 `DetectionFrame`으로 변환한다. 각 출력에는 센서 획득시각 `timestamp_ns`, 프레임 순번, 이미지 크기, 카메라 세션 범위의 `tracking_id`, bbox, class, confidence가 포함된다. BoT-SORT가 smoothed ReID 벡터를 제공하면 선택적 `appearance`로 함께 전달하고, 내부 API에서 얻을 수 없으면 `None`으로 둔다. 카메라 추적은 원본 10 Hz를 유지하고, 센서 매핑 단계가 LiDAR 관측에 맞춰 공통 차량 위치를 5 Hz로 출력한다. 테스트는 [unit/detection](../../../tests/unit/detection/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

`DetectionFrameBuffer`는 Camera Tracking 결과를 timestamp 순서로 저장하고 LiDAR 획득 시각에 가장 가까운 프레임을 조회한다. 허용 시간 차이를 넘긴 경우 DetectionFrame을 강제로 재사용하지 않고 `CAMERA_DETECTION_TIMESTAMP_OUT_OF_RANGE` 사유를 반환한다. 오프라인 검증은 Camera 전체 프레임을 먼저 추적한 뒤 LiDAR 매핑을 별도 실행하여 두 처리 주기가 서로 영향을 주지 않는지 확인한다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
