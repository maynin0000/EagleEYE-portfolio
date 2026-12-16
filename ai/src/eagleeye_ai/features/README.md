# features

역할: 인과적 Feature 산출.

입출력: MappedTrackBatch·LaneContext → FeatureFrame과 필드별 mask.

순서·단위는 활성 설정을 따른다. geometry와 motion 계산을 별도 파일로 나누고 통합 담당만 조립 코드를 수정한다.

현재는 패키지 골격이며 기능 구현은 아직 없다. 테스트는 [unit/features](../../../tests/unit/features/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
