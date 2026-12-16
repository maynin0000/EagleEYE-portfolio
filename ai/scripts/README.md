# AI scripts

재현 가능한 얇은 CLI entrypoint만 둔다. 계산 로직은 `eagleeye_ai` 패키지에 두고 script끼리 import하지 않는다.

- `validate_lidar_association.py`: Camera 추적과 LiDAR 군집 연결 후 표면점·보정 중심점 및 BoT-SORT 외형 벡터를 분리해 기록한다. `--candidate-confidence`로 YOLO 후보 하한을 재현하고, `--export-correspondences`를 주면 extrinsic 검증용 2D·3D 대응점 CSV를 함께 내보낸다.
- `validate_extrinsic_alignment.py`: 선언된 intrinsic 후보를 비교하고 reprojection 잔차로 초점거리 오차와 장착각 오차를 분리한다.
- `analyze_spatial_alignment.py`: GT와 연결 관측의 radial/tangential 잔차를 분해하고 GT 시각 이동 스캔으로 공간·시간 원인을 구분한다.
- `fit_sensor_rig_alignment.py`: 잠긴 development split의 보정 run만 사용해 공통 센서 rig yaw와 차량 중심 offset을 산출하고 홀드아웃 run 결과를 함께 기록한다.
- `validate_vehicle_center.py`: 고정된 calibration/validation 분할로 중심점 상대 위치 MAE를 replay 검증한다.
- `validate_vehicle_state.py`: 보정된 차량 중심점을 지도 좌표 상태 필터에 입력하고 Camera ID를 안정적인 Fusion ID로 재연결한다.
- `validate_vehicle_state_filters.py`: 동일한 calibration/validation split에서 CV와 CA를 비교하고 활성 모델의 위치·속도 완료 기준을 검증한다. 실제 MORAI run은 `--partition-mode whole-run`으로 실행해 가감속 속도 응답과 회전 방향 응답의 지연·변화 폭도 함께 기록한다.
- `validate_track_reassociation.py`: 0.5/1/2/3초 가림과 3초 초과, Camera ID 변경, 두 차량 동시 재등장, 외형 불일치와 모호한 후보에서 Fusion ID 유지·거부 및 일대일 할당을 검증한다.
- `run_sensor_preprocessing.py`: 수집 배치를 run 단위로 돌려 공통 전처리 JSONL(`sensor_observations.jsonl`)을 만든다. run 하나가 실패해도 기록만 남기고 계속하며, 이미 변환된 run은 건너뛴다.
- `prepare_sensor_tcn_dataset.py`: 위 관측값을 5 Hz 격자로 리샘플하고 MGeo 차로를 할당해 25x7 학습용 피처와 manifest를 만든다. GT를 읽지 않는다.
- `report_sensor_pilot.py`: 한 run의 센서 결과를 같은 run의 GT와 비교해 위치·방향·속도·`d` 오차와 시계열 그림을 낸다. 진단 전용이며 차로 할당도 이 스크립트 안에서만 한다.
- `evaluate_sensor_mapping.py`: 중심점과 평가 전용 GT의 위치·속도 오차를 산출한다.
- `evaluate_multi_vehicle_mapping.py`: 다중 차량 상태를 객체별 GT와 평가 전용 일대일 매칭하고 차량별 오차·매핑률·ID 유지 지표를 출력한다.
- `export_scenario_input.py`: 기록된 run의 연결·상태 CSV와 GT를 시나리오 회귀 입력 JSON으로 변환한다.
- `run_scenario_regression.py`: 시나리오별 게이트를 판정하고 하나라도 위반하면 exit code 1로 종료한다.

독립 주행 데이터는 `--run-manifest`로 실행한다. manifest는 보정 run 재사용, split, 보정 버전, 최소 run 수와 필수 시나리오를 먼저 검사한다. 검사를 통과한 실제 run만 회귀 게이트에 전달하며 run ID를 CSV와 JSON 결과에 남긴다.

```powershell
.\.venv\Scripts\python.exe ai/scripts/run_scenario_regression.py `
  --run-manifest ai/data_catalog/manifests/independent-drive-regression-v1.json `
  --data-root ai/datasets `
  --output-dir ai/runs/story182
```

최신 시나리오 관제 페이지가 만든 run은 `target_gt/gt.csv`와 `npc_gt/gt.csv`를 자동으로 합쳐 변환한다. 별도 사이드카의 표준 `gt_objects.csv`를 쓸 때만 `--ground-truth <표준 GT CSV>`를 지정한다. 수집 품질은 관제 run 하나만 넘겨 검사한다.

```powershell
python ai/scripts/validate_multi_vehicle_run.py <scenario-run> --output <validation.json>
python ai/scripts/export_scenario_input.py <scenario-run> --scenario-id MAP-MULTI-01 `
  --associations <associations.csv> --states <vehicle_states.csv> --output <scenario_input.json>
python ai/scripts/evaluate_multi_vehicle_mapping.py <scenario_input.json> --output-dir <result-dir>
```

S07 평가는 GT 지도 위치로 일대일 대응을 계산하므로 `--gt-track-map`이 필수는 아니다. 수동 대응을 쓸 때는 영상 근거와 함께 기존 옵션을 지정한다. association은 `(timestamp_ns, camera_track_id)`로 연결하며 차량별 GT 표본을 매핑률 분모로 사용한다.

`validate_extrinsic_alignment.py --gt-box-select`는 카메라 projection과 무관한 MORAI GT 3D box로 LiDAR 점을 선택한다. 적용 중인 intrinsic과 잔차 기울기로 계산한 후보를 원본 영상에 나란히 표시하고 `extrinsic_validation.json`의 완료 게이트를 통과하지 못하면 exit code 1을 반환한다.
