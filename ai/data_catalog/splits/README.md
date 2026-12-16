# 데이터 분할

window 생성 전에 run 그룹을 train/validation/test로 배정한다. 원본 run과 그 파생·증강본은 같은 split을 유지한다. 분할 seed와 그룹 규칙을 기록하고 test는 최종 평가까지 잠근다.

`sample_data-center-v1.json`은 차량 중심점 보정 전용 분할이다. timestamp 순으로 정렬한 첫 50개 LiDAR 매칭 관측만 offset 보정에 사용하고 이후 관측은 holdout 검증에만 사용한다. 검증 결과를 보고 같은 버전의 offset을 다시 맞추면 안 되며, 재보정 시 split ID와 calibration version을 함께 올린다.

차량 상태 필터도 같은 경계를 사용한다. 첫 50개 관측에서 CV/CA 모델을 선택하고 이후 관측에서는 위치·속도 완료 기준만 확인한다. validation 결과를 근거로 같은 filter config version의 파라미터나 활성 모델을 바꾸지 않는다.
