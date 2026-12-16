# evaluation

역할: GT 매칭·정량 평가·리포트.

입출력: 센서 결과·별도 GT → 지표·실패 구간.

GT가 운영 모듈로 유입되지 않게 한다. 데이터 부족과 미측정을 통과로 기록하지 않는다.

`interpolate_ground_truth`는 센서 추정 timestamp를 둘러싼 GT 두 행에서 위치·속도를 선형 보간하고 heading을 원형 보간한다. GT 범위 밖으로 외삽하거나 300 ms를 초과하는 GT 누락 구간을 연결하지 않는다. `match_and_measure`는 보간된 GT와 센서 추정값을 비교하며, 가장 가까운 원본 GT 행과의 시간 차이를 센서 오차와 분리해 기록한다.

`summarize_mapping_errors`는 상대·지도 위치, 속도, 방향의 MAE·p95·최대 오차와 매핑률·ID 변경·최대 연속 누락 구간을 계산한다. `failure_cases.csv`에는 p95 이상 오류와 GT 보간 실패 timestamp, 대응하는 `camera-4.bin` 획득 timestamp를 기록한다. GT 파일은 이 평가 모듈과 평가 스크립트에서만 읽으며 운영 전처리 입력에는 사용하지 않는다.

`evaluate_scenario`는 시나리오별 합격 기준을 판정한다. 위치·속도 MAE와 p95는 `summarize_mapping_errors`를 그대로 쓰고, 여기에 Fusion ID switch·매핑률·단계 처리지연을 더해 게이트마다 통과 여부를 남긴다. 측정값이 없는 게이트는 통과로 기록하지 않고 `측정값 없음` 사유와 함께 실패로 반환한다.

`count_fusion_id_switches`는 GT 객체별로 묶어 Fusion Track ID 변경을 센다. Camera Tracking ID 변경은 재연결이 흡수해야 할 입력이므로 세지 않는다. `summarize_mapping_errors`의 `track_id_changes`는 전체 행을 연속 비교하므로 동시 다중 차량에서는 SIM-03 판정에 쓰지 않는다.

`EstimatedMapping`과 `GroundTruthMapping`은 `gt_object_id`를 포함한다. 다중 차량 GT는 객체별 timestamp 시퀀스로 나누어 보간한다. 여러 GT 객체가 있는데 추정값에 객체 ID가 없거나 매칭 행 수가 기대 추정 수보다 많으면 조용히 잘못된 지표를 만들지 않고 오류를 낸다.

valuate_multi_vehicle는 runtime ID에 GT ID를 주입하지 않고 같은 timestamp의 지도 위치로 일대일 최적 대응을 만든다. 객체별 오차·매핑률·ID switch·fragment·짧은 공백 복구와 Fusion ID의 GT 객체 간 transfer를 보고한다. 거리 gate 밖의 행은 위치 오차에 억지로 포함하지 않고 missed GT와 false track으로 분리한다.

게이트 값과 시나리오 정의는 [`configs/regression`](../../../configs/regression/README.md)에서 버전으로 관리하며 이 모듈에 기본값을 박아 넣지 않는다.

다중 차량 평가의 `mapping_rate`는 과거 호환 필드이며 분모가 평가 가능한 전체 GT 차량 시각이다. 같은 값을 `gt_vehicle_state_coverage_rate`로 명시한다. 카메라 검출을 기준으로 한 센서 연결률은 `summarize_detection_associations`가 별도로 계산한다. 유효하게 동기화된 LiDAR 시각의 카메라 추적 차량을 분모로 삼고, 그중 LiDAR 군집이 연결된 건을 분자로 삼는다. GT 차량이 화면에 있었는지, YOLO가 놓쳤는지, 연결된 군집이 올바른 차량인지까지 이 지표로 판정하지 않는다. 검출이 0건이면 연결률은 `null`로 둔다.

`evaluate_multi_vehicle_mapping.py`는 입력 JSON 옆에 `lidar_vehicle_associations.csv`와 `frame_sync.csv`가 있으면 두 지표를 함께 저장한다. 파일이 다른 위치에 있으면 `--associations`와 `--frame-sync`로 지정한다. 일시적으로 검출되지 않은 차량의 예측 상태는 새 Camera-LiDAR 측정으로 세지 않는다.

`evaluate_alignment_evidence`는 Camera-LiDAR 정합 결과를 완료 게이트와 비교한다. 현재 projection으로 선택한 점군은 자기 일관성 확인용으로만 취급하고 독립 대응점으로 통과시키지 않는다. 마지막 무한 거리 구간은 표준 JSON의 `null`로 직렬화한다.

`derive_intrinsic_candidates`는 MORAI camera 블록이 함축하는 초점거리를 경로별로 따로 만든다. 후보가 어긋나면 그것은 측정 오차가 아니라 설정 결함이므로 평균내지 않고 각각 보고한다.

`fit_axis`는 잔차를 `주점으로부터의 거리 × slope + intercept`로 나눈다. 초점거리 오차는 주점에서 멀어질수록 커지므로 slope로, 장착각 오차는 화면 전체를 밀어내므로 intercept로 나타난다. 두 원인을 이 구조로 분리한다.

LiDAR는 차량 표면만 관측하므로 수직 잔차 `dv`에는 차량 기하에 의한 계통 편향이 있다. extrinsic 판정은 `du`를 기준으로 하며 `fy`와 pitch는 이 방법으로 독립 검증하지 않는다.

샘플 평가:

```powershell
.\.venv\Scripts\python.exe ai/scripts/evaluate_sensor_mapping.py ai/datasets/sample_data
```

Camera-LiDAR 정합 검증:

```powershell
.\.venv\Scripts\python.exe ai/scripts/validate_lidar_association.py ai/datasets/sample_data --output-dir ai/runs/story159 --export-correspondences ai/runs/story159/correspondences.csv --correspondence-stride 8
.\.venv\Scripts\python.exe ai/scripts/validate_extrinsic_alignment.py ai/datasets/sample_data
```

시나리오 회귀 검증:

```powershell
.\.venv\Scripts\python.exe ai/scripts/run_scenario_regression.py
```

기록된 run을 시나리오 입력으로 변환한 뒤 같은 명령으로 판정한다.

```powershell
.\.venv\Scripts\python.exe ai/scripts/export_scenario_input.py ai/datasets/sample_data --scenario-id MAP-LC-01 --associations ai/runs/story158/lidar_vehicle_associations.csv --states ai/runs/story158/vehicle_states.csv --output ai/runs/story158/sample_data_scenario.json --manifest-id sample_data-v1
```

평가 오류 CSV, 실패 사례 CSV, 요약 JSON과 비교 그래프는 Git에서 제외되는 `ai/runs/story109/`에 생성된다. 테스트는 [unit/evaluation](../../../tests/unit/evaluation/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
