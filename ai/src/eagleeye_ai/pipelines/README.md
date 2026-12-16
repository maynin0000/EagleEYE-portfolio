# pipelines

역할: 모듈 조립과 실행 흐름.

입출력: manifest·config·모듈 → 재현 가능한 실행 결과.

계산 로직은 각 모듈에 둔다. 운영 경로는 evaluation에 의존하지 않는다.

현재는 패키지 골격이며 기능 구현은 아직 없다. 테스트는 [unit/pipelines](../../../tests/unit/pipelines/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
