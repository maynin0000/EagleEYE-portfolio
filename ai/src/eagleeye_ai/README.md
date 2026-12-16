# eagleeye_ai

AI 전처리·검출·센서 매핑·피처·평가 기능을 모듈 경계에 따라 구현하는 Python 패키지다.

- [common](common/README.md): 시간·좌표·수학 공통 함수
- [ingest](ingest/README.md): 원시 데이터·재생 입력과 manifest 검증
- [detection](detection/README.md): 카메라 차량 검출·시각 추적
- [lane](lane/README.md): 차선 인식·지도 geometry
- [fusion_mapping](fusion_mapping/README.md): 센서 연결·자차 보정·지도 좌표 추적
- [features](features/README.md): 인과적 Feature 산출
- [anomaly](anomaly/README.md): 학습·window 구성·calibration·추론
- [evaluation](evaluation/README.md): GT 매칭·정량 평가·리포트
- [pipelines](pipelines/README.md): 모듈 조립과 실행 흐름

공용 계약은 [contracts](../../contracts/README.md), 실행 구성은 [configs](../../configs/README.md)를 따른다. 모듈 간 순환 import를 만들지 않는다.
