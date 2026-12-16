# common

역할: 시간·좌표·수학 공통 함수.

입출력: 명시적인 시각·frame·단위 → 변환된 값.

모델, 센서 reader, DB, 이상 판정 정책에 의존하지 않는다.

현재는 패키지 골격이며 기능 구현은 아직 없다. 테스트는 [unit/common](../../../tests/unit/common/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
