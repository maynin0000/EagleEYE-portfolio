# S07 다중 차량별 매핑 정확도와 ID 유지 성능 평가

Jira: S15P21A205-214

## 현재 상태

평가 코드와 합성 회귀 검증을 구현했다. 최신 시나리오 관제 페이지의 `target_gt/gt.csv`와 `npc_gt/gt.csv`를 직접 읽도록 연결했다. 실제 MORAI 2대 및 5대 결과는 아직 측정하지 않았으므로 성능 통과를 주장하지 않는다.

## 구현 범위

- 같은 timestamp의 Fusion 상태와 객체별 GT를 지도 위치 기준으로 일대일 최적 매칭한다.
- GT는 평가 단계에서만 사용하며 운영 융합 ID나 상태를 덮어쓰지 않는다.
- 차량별 상대 위치, 지도 위치, 속도, 방향의 MAE, P95, 최대 오차를 계산한다.
- 차량별 매핑률, Fusion ID switch, track fragment와 3초 이내 공백 후 동일 ID 복구율을 계산한다.
- Fusion ID가 다른 GT 차량으로 이동한 사건을 별도 transfer로 기록한다.
- GT 미매핑, 잘못 생성된 트랙, 중복 track ID, 한 GT 주변의 중복 후보와 여러 GT 사이의 모호한 후보를 집계한다.
- visibility 주석이 있으면 관측 가능 구간 매핑률과 실제 가림 구간 복구율을 별도로 계산한다. 주석이 없으면 해당 값은 `null`로 남긴다.

## 매칭 규칙

평가 매칭은 매칭 수를 최대로 한 뒤 총 지도 위치 거리를 최소화한다. 기본 거리 gate는 5m이며 `multi_vehicle_evaluation.json`에서 버전으로 관리한다. gate 밖의 추정은 큰 위치 오차 표본으로 강제 연결하지 않고 false track과 missed GT로 분리한다. 따라서 위치 오차와 매핑률을 반드시 함께 해석한다.

## 실행 순서

```powershell
python ai/scripts/validate_multi_vehicle_run.py <scenario-run> --output <validation.json>
python ai/scripts/export_scenario_input.py <scenario-run> --scenario-id MAP-MULTI-01 --associations <associations.csv> --states <vehicle_states.csv> --output <scenario_input.json>
python ai/scripts/evaluate_multi_vehicle_mapping.py <scenario_input.json> --output-dir ai/runs/story214/<run-id>
```

관제 run에서는 SUSPECT와 `npc_*` 차량을 하나의 객체별 GT로 합친다. 기존 S06 사이드카를 평가할 때는 두 번째 인자와 `--ground-truth <gt_objects.csv>`를 계속 사용할 수 있다. 다중 GT 입력에서는 `--gt-track-map` 없이 S07 평가를 실행할 수 있다. 수동 대응이 필요한 경우 영상 근거를 남기고 기존 옵션을 사용할 수 있다.

## 산출물

- `summary.json`: 전체 및 객체별 상세 지표와 ID 사건
- `objects.csv`: 객체별 오차, 매핑률, ID 유지 요약
- `assignments.csv`: timestamp별 평가 전용 GT와 Fusion ID 대응

## 합성 검증 결과

기존 `map_multi_01.json`의 5대, 20 frame fixture에서 100개 GT 표본을 모두 일대일 매칭했다. 합성 입력 결과는 매핑률 1.0, ID switch 0, false track 0이다. 이 값은 계산 코드 검증용이며 실제 MORAI 성능이 아니다.

## 남은 완료 조건

- 최신 관제 페이지에서 객체별 GT가 포함된 실제 2대 및 5대 run을 각각 확보한다.
- Camera, LiDAR, GPS, IMU, Ego, GT 공통 구간 15초와 품질 검사를 통과시킨다.
- 실제 run의 객체별 결과, 전체 결과, 실패 timestamp와 영상 근거를 남긴다.
- 품질 검사를 통과한 run만 Story 182 manifest에 등록한다.
