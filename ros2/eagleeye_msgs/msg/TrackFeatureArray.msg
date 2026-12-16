# 이번 틱에 본 주변 차량들의 차선 기준 관측값 — 이상주행 AI 입력 (S15P21A205-205).
#
# 5 Hz 로 낸다(AI 계약의 피처 생성 주기와 같다). 인지 트랙은 20 Hz 지만 AI 가 쓰는 창이
# 5 Hz · 25 step 이라, 더 자주 내면 그쪽에서 버린다.
#
# header.stamp 는 **이 값을 만든 인지 트랙의 시각**이다 — 발행 시각이 아니다.
# 시계열을 맞추는 쪽이 센서 시각을 기준으로 삼아야 한다(TrackedObjectArray 와 같은 규약).
std_msgs/Header header

# 자차 pose 도 같이 싣는다 — 상대 좌표로 바꾸거나 자차 거동과 견주는 데 쓴다.
# (AI 계약의 ego_heading_rad · 자차 위치)
float64 ego_x
float64 ego_y
float32 ego_heading_rad
float32 ego_speed_mps

TrackFeature[] tracks
