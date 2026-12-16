# 테스트 입력

작고 결정적인 synthetic 데이터만 커밋한다. 정상·결측·시간 역행·차로 변경 사례를 모듈별 파일로 분리한다. 실제 캡처와 학습 데이터는 ai/datasets에 둔다.

## scenario_regression

시나리오 회귀 기준선이다. MORAI 없이 CI에서 실행한다. 각 파일은 `construction`에 생성 규칙을 남긴다.

- `map_occ_01.json`: 가림 6주기 결측 후에도 Fusion ID를 유지한다. 매핑률 0.65로 `MAP-OCC-01`의 완화된 게이트(0.6)를 실제로 사용한다.
- `map_lc_01.json`: 3.38 m 횡이동 중 Fusion ID를 유지한다.
- `map_onc_01.json`: 반대차로 고정 횡오프셋에서 위치·속도 오차가 게이트 안에 머문다.
- `map_str_01.json`: 직선 일정 속도 기준선이다.
- `map_cur_01.json`: 곡선 위치·진행 방향 기준선이다.
- `map_acc_01.json`: 가속 후 감속하는 속도 기준선이다.
- `map_multi_01.json`: 같은 시각의 차량 5대를 서로 다른 GT 객체와 비교한다.
- `violations/map_occ_01_violation.json`: Fusion ID가 4회 바뀌어 SIM-03 게이트를 넘긴다. exit code 1 경로 검증 전용이며 회귀 기준선이 아니다.

`violations/`를 하위 디렉터리로 분리한 이유는 기준선 실행이 파일명 규칙에 의존하지 않게 하기 위함이다. `run_scenario_regression.py`의 디렉터리 탐색은 하위 디렉터리를 훑지 않는다.

이 fixture는 게이트 판정 경로와 다중 객체 계산을 고정할 뿐 실제 센서 성능이나 5대 5 Hz 처리량을 증명하지 않는다. 실측 결과는 수집한 run으로 따로 산출한다.
