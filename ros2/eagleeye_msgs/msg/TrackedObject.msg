# 인지 노드가 센서로 추정한 주변 물체 하나.
#
# 시뮬레이터 참값(morai_ros2_msgs/ObjectStatus)과 의도적으로 다르다. 참값은
# 완전한 정보를 주지만 이쪽은 센서로 본 것만 담는다. 못 본 값은 채우지 않고
# 0 으로 두되, 무엇이 비어 있는지 알 수 있게 source 와 confidence 를 같이 낸다.

# 프레임 간 유지되는 추적 번호. 새 물체면 새 번호가 붙는다 (요구사항 SIM-03).
#
# 레이더 · LiDAR 가 번호 발급기를 같이 써서 센서가 달라도 번호가 겹치지 않는다.
#
# **0 은 "번호 없음"** 이다. 시간 연관을 하지 않은 검출이라는 뜻이다 — 이번 프레임의
# 3번이 다음 프레임의 3번과 같은 물체라고 말할 근거가 없을 때 0 을 둔다. 번호를
# 붙여 주면 받는 쪽이 추적된 것으로 오해한다. LiDAR 클러스터도 프레임 간 추적을
# 붙인 뒤로는 번호가 있다(S15P21A205-132).
uint32 id

# 분류. 레이더·LiDAR 만으로는 대개 UNKNOWN 이다. 카메라 인지가 붙으면 채워진다.
uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_PEDESTRIAN=2
uint8 CLASS_OBSTACLE=3
uint8 classification

# 맵 좌표계 (m). 센서 기준이 아니라 자차 pose 로 변환한 뒤의 값이다.
geometry_msgs/Point position

# 맵 좌표계 속도 (m/s). MORAI 레이더의 rangerate 는 항상 0 이라
# 프레임 간 추적으로 추정한 값이 들어간다.
geometry_msgs/Vector3 velocity

# 진행 방향 (rad). 속도 크기가 작으면 의미가 없다.
float32 heading

# 어느 센서에서 왔는지 — 'lidar' · 'radar' · 'fused'.
# 값이 이상할 때 어느 경로를 봐야 하는지 알려면 이게 있어야 한다.
string source

# 0~1. 추적이 얼마나 안정적인지. 한 프레임만 보인 물체는 낮다.
float32 confidence

# 관측된 크기 (m). **물체가 어느 쪽을 보고 있는지는 모른다** — LiDAR 는 보이는
# 면만 찍히고, 같은 차가 뒤에서는 폭 1.8 m, 옆에서는 길이 4.5 m 로 잡힌다.
# 그래서 '길이 · 폭' 이 아니라 자차 축에 나란한 수평 상자의 긴 변 · 짧은 변이다.
#
#   x  수평 긴 변
#   y  수평 짧은 변
#   z  지면 위 높이. 밑면은 지면 제거로 잘려서 안 보이므로 점의 최저 z 가 아니라
#      지면에서 잰다 — 최저 z 로 재면 먼 물체일수록 작아진다
#
# **0 은 "모른다"** 다. 레이더는 크기를 주지 않고, LiDAR 도 분류 거리 밖이면
# 점이 성겨 크기를 믿을 수 없다 (S15P21A205-162).
geometry_msgs/Vector3 size

# 공통 상태 품질. measurement_stamp 는 마지막 실제 Camera-LiDAR 측정 시각이고,
# 배열 header.stamp 는 현재 5 Hz 상태 시각이다. 예측 출력은 두 시각이 다르다.
builtin_interfaces/Time measurement_stamp
bool position_valid
bool velocity_valid
bool heading_valid
bool measurement_accepted
string tracking_status
float32 measurement_age_ms
bool position_uncertainty_valid
float32 position_std_m
bool speed_uncertainty_valid
float32 speed_std_mps
string quality_reason
