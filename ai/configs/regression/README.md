# regression 설정

센서 매핑 회귀 검증의 시나리오 정의와 합격 기준을 관리한다. 지표 계산 방법은 `eagleeye_ai.evaluation`에 두고 이 폴더에는 값만 둔다.

## 시나리오 회귀

[`scenario_regression.json`](scenario_regression.json)은 시나리오별 게이트의 단일 설정이다.

- `id_switch_basis`: ID switch를 세는 기준. `fusion_track_id`이며 Camera Tracking ID 변경은 재연결이 흡수해야 할 입력이므로 실패로 세지 않는다.
- `latency_scope`: 측정 구간. fusion_mapping 단계만 측정한다.
- `unverified_requirements`: 이 하네스로 검증할 수 없는 요구사항과 그 이유. `NFR-01`의 센서→제어 E2E는 제어 노드를 포함하므로 여기서 충족을 주장하지 않는다.
- `default_gates`: 모든 시나리오에 적용하는 기본 합격 기준
- `scenarios[].gate_overrides`: 시나리오별 예외와 `gate_override_reason`
- `scenarios[].data_status`: 해당 시나리오의 run 수집 여부

`morai-scenario-regression-v1.1.0`의 게이트는 `morai-state-filter-v1.0.0`의 holdout 결과와 요구사항 SIM-03에서 정한 **초기값**이다. 가림·차로 변경·반대차로·직선·곡선·가감속·5대 동시 평가를 정의했으며 모든 시나리오의 `data_status`는 `pending_collection`이다. 실제 run을 수집해 ID switch와 오연결률을 측정한 뒤 버전을 올려 조정한다.

합성 fixture는 계산 경로와 게이트 동작을 검증한다. 실제 정확도와 5대 5 Hz 처리 성능을 증명하지 않는다.

run 단위 재현 정보는 [data_catalog/manifests](../../data_catalog/manifests/README.md)에서 관리하며 이 폴더에 중복 정의하지 않는다.

## Camera-LiDAR 정합 완료 게이트

[`extrinsic_validation.json`](extrinsic_validation.json)은 독립 대응점 기반 정합 검증의 완료 기준이다. 대응점 수, 채워진 거리 구간 수, 수평 평균·p95 오차, bbox 내부 점 비율, 오버레이 프레임 수를 검사한다. 현재 projection으로 먼저 고른 `association_selected` 점은 독립 증거로 인정하지 않으며 수동 landmark, calibration target, MORAI GT 3D box로 고른 점만 허용한다.
