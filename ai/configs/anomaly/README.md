# anomaly 설정

학습·window 구성·calibration·추론에 필요한 파라미터를 관리한다. 파일명을 목적·실험별로 구분하고 기본값 변경은 해당 모듈 담당이 리뷰한다.

단위·허용 범위·설정 버전을 명시한다. 활성 채널과 주기는 [pipelines](../pipelines/README.md)에서 정의하며 이 폴더에 중복 정의하지 않는다.

## TCN 복원 모델 실험

`tcn_reconstruction.json`은 S15P21A205-120의 독립 학습/추론 구현 설정이다.
최신 `ai/README.md`의 25×7 입력/25×6 복원을 사용한다. 실시간 입력·윈도우 계약은 `configs/pipelines/active_model.yaml`과 함께 검증한다.
각 항목의 의미·단위와 실행 절차는 [학습 가이드](../../docs/TCN_복원모델_구현과_학습_가이드.md)를 참고한다.
