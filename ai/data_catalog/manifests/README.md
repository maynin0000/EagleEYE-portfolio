# 데이터 manifest

- [`tcn-gt-clean-v1.json`](tcn-gt-clean-v1.json): 완료된 정상 후보 400개 run의 선택·도로 그룹·분할·원본 hash 목록. 품질 검사 후 271개 run을 GT 복원 모델에 사용했다. 원본과 피처 본문은 외부/로컬 제외 폴더에 둔다.

run ID·checksum·센서 설정·clock·map/calibration 버전·seed·수집 commit을 기록한다. 원시 파일은 외부 저장 위치와 상대 경로로 참조한다. 데이터 본문과 개인 절대 경로는 넣지 않는다.

`purpose`로 해당 run이 보정용인지 평가용인지 구분한다. 보정에 사용한 run으로 산출한 수치는 최종 지표가 아니다.

기록할 값이 없으면 지어내지 않고 `null`과 사유를 함께 남긴다. 수집 메타에 없는 값을 다른 문서에서 가져왔으면 출처 필드를 함께 적는다.

- [`sample_data-v1.json`](sample_data-v1.json): `S15P21A205-47`의 `collect_suspect` run. `morai-center-v1.0.0`·`morai-state-filter-v1.0.0` 보정에 사용했으므로 `purpose`가 `calibration`이다. 수집 스크립트가 seed를 남기지 않아 `seed`는 `null`이고, MORAI 판본은 `morai_build_source`에 출처를 적었다.
