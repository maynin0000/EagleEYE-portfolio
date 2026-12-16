# lane

역할: 차선 인식·지도 geometry.

입출력: 영상 또는 MGeo → 차선 geometry·투영·접선·곡률 조회.

기준 차로 선택은 fusion_mapping이 맡고, features는 동일 geometry를 사용한다.

현재는 패키지 골격이며 기능 구현은 아직 없다. 테스트는 [unit/lane](../../../tests/unit/lane/README.md)에 둔다. 설정은 [configs](../../../configs/README.md), 공용 형식은 [contracts](../../../contracts/README.md)를 따른다.

협업 시 모듈 내부 파일을 다른 모듈에서 직접 import하지 않고 공개 진입점과 계약을 사용한다. 공개 입출력 변경에는 생산자·소비자 리뷰가 필요하다.
