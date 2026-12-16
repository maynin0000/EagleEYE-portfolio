# ingest

역할: 원시 데이터·재생 입력과 manifest 검증.

입출력: raw 센서·자차 로그·manifest → 시각과 출처가 있는 관측.

Target GT는 운영 입력에 넣지 않는다. 포맷별 reader를 분리한다.

현재는 패키지 골격이며 기능 구현은 아직 없다. 테스트는 [unit/ingest](../../../tests/unit/ingest/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
