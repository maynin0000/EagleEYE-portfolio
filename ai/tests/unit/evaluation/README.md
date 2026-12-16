# evaluation 단위 테스트

[evaluation 모듈](../../../src/eagleeye_ai/evaluation/README.md)의 계산과 실패 처리를 검증한다. 실제 MORAI·네트워크·대용량 데이터 없이 작은 입력으로 실행한다.

정상 입력뿐 아니라 결측·단위·시각 경계 등 해당 모듈의 실제 오류 가능성을 검증한다.

`test_sensor_mapping.py`는 다음 항목을 검증한다.

- 위치·속도의 선형 보간과 추정 timestamp 일치
- ±π 경계를 지나는 heading 원형 보간
- GT 범위 밖 외삽 및 과도한 GT 간격 거부
- nearest 원본 GT 시각 차이와 센서 오차 분리
- 위치·속도·방향 MAE·p95·최대값, ID 변경과 연속 누락 요약

`test_multi_vehicle.py`는 2대와 5대의 일대일 매칭, 객체별 오차, ID switch, Fusion ID transfer, 3초 이내 가림 복구와 평가 설정 schema를 검증한다.

`test_regression.py`는 시나리오 게이트 판정을 검증한다.

- 시나리오별 `gate_overrides`가 `default_gates` 위에 병합되는지
- 잘못된 schema version·중복 시나리오 ID·빈 시나리오 목록 거부
- 게이트 값의 범위 검증 (매핑률 0~1, ID switch 음수 금지)
- GT 객체별 Fusion ID switch 계산과 서로 다른 객체 간 전환 제외
- 한 객체가 한 시각에 두 번 배정되면 거부
- 측정값이 없을 때 통과를 주장하지 않고 실패로 반환
- 집계 지연(`stage_latency_p95_ms`)이 샘플보다 우선하고 음수를 거부

`test_scenario_regression_fixtures.py`는 커밋된 fixture와 CLI를 함께 검증한다. 정의된 모든 시나리오에 기준선 fixture가 존재하는지, 기준선이 게이트를 만족하는지, `violations/`의 fixture가 실패하며 재현 timestamp를 남기는지 확인한다. CLI는 기준선에서 exit 0, 위반에서 exit 1을 반환해야 하며 기준선 디렉터리 탐색이 `violations/`를 훑지 않아야 한다.

`test_independent_runs.py`는 보정 run 누수, 불완전한 시나리오 범위, 누락 입력, 데이터 루트 밖 경로를 거부하고 독립 검증 run만 실행 계획으로 만드는지 확인한다.

`test_export_scenario_input.py`는 같은 시각의 다중 차량 association 분리, 차량별 분모, Fusion ID와 GT 객체 ID 연결을 확인한다.

`test_extrinsic.py`는 초점거리 잔차 기울기와 보정 배율, 표준 JSON 거리 구간, 독립 대응점·거리대·오버레이 완료 게이트를 검증한다.

`test_extrinsic.py`는 정합 검증의 판별력을 검증한다. 알려진 오차를 일부러 넣고 그 원인이 구분되는지 본다.

- 선언 경로별 초점거리 후보가 따로 보고되고 수평 불일치가 측정되는지
- 초점거리 오차가 slope 로, 장착각 오차가 intercept 로 나타나는지
- slope 에서 참 초점거리가 역산되는지
- 화면 위치가 한 곳뿐이거나 잔차가 3건 미만이면 분리 불가로 거부
- yaw 는 수평, pitch 는 수직만 움직이고 광축 방향 이동은 거의 영향이 없는지
- 빈 거리 구간을 지우지 않고 남기는지

```powershell
.\.venv\Scripts\python.exe -m pytest ai/tests/unit/evaluation
```
