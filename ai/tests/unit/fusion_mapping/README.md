# fusion_mapping 단위 테스트

시간 동기화, 좌표 변환, LiDAR 연결, 차량 중심 보정, 상태 필터, ID 재연결과 이동 방향 안정화를 검증한다. 이동 방향 테스트는 저속 hysteresis, 연속 활성화, 각도 wrap, 순간 180도 반전 제거와 장기 누락 초기화를 포함한다.

[fusion_mapping 모듈](../../../src/eagleeye_ai/fusion_mapping/README.md)의 계산과 실패 처리를 검증한다. 실제 MORAI·네트워크·대용량 데이터 없이 작은 입력으로 실행한다.

정상 입력뿐 아니라 결측·단위·시각 경계 등 해당 모듈의 실제 오류 가능성을 검증한다.

- `test_sensor_timestamps.py`: MORAI Camera 초·나노초 변환, VLP-16 시각 복원, 시 경계와 잘못된 payload를 검증한다.
- `test_time_sync.py`: LiDAR 기준 최근접 센서 선택, 허용 시간 차이와 누락 사유를 검증한다.
- `test_lidar_association.py`: 투영 점군과 차량 bbox 연결, 중복 점 배정을 검증한다.
- `test_vehicle_center.py`: 방사 방향 중심 보정, 차종·방향 fallback 사유, covariance 양의 준정부호를 검증한다.
- `test_transforms.py`: 센서 좌표와 지도 좌표 변환을 검증한다.
- `test_track_filter.py`: 차량 상태 필터의 측정·예측·소실 상태를 검증한다.
- `test_filter_config.py`: LiDAR 품질별 동적 covariance와 Ego→Map covariance 회전을 검증한다.
- `test_track_reassociation.py`: 0.5/1/2/3초 ID 복구와 3초 초과 거부, 시간 증가형 거리 gate, 외형·차로·방향 gate, 운동 상태 재초기화 경계, 모호한 후보 분리와 다중 차량 일대일 할당을 검증한다.

`test_track_filter.py`는 첫 관측 속도 무효화, 두 관측 초기화, CV/CA 운동 추정과 innovation outlier 거부까지 포함한다.

`test_track_reassociation.py`는 Camera ID와 Fusion ID를 분리하고, 위치를 아직 얻지 못한 Camera track에도 Fusion ID가 중복 없이 예약되는지 확인한다.

```powershell
.\.venv\Scripts\python.exe -m pytest ai/tests/unit/fusion_mapping
```
