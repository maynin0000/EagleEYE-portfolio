# 주변 차량 하나의 **차선 기준** 관측값 — 이상주행 AI 입력 (S15P21A205-205).
#
# AI 모델이 쓰는 7 피처(ai/README.md 「차량별 입력 피처」)는 전부 차선 기준인데,
# /perception/tracks 는 맵 좌표만 준다. 그 변환을 **우리가 한 번만** 한다 —
# 판단 노드가 이미 같은 값을 위험도 판정에 쓰고 있어서(risk.py), AI 가 따로 계산하면
# 같은 트랙을 두 곳이 다르게 보게 된다.
#
#   AI 피처        여기서 주는 것
#   d              lateral_m
#   v_long         speed_long_mps
#   v_lat          speed_lat_mps
#   heading_error  heading_error_rad
#   lane_curvature curvature_1pm
#   a_long · a_lat  **주지 않는다** — 5 Hz 시계열에서 미분하는 쪽이 자연스럽다
#
# 부호 규약은 AI 계약과 같다 — **차선 진행 방향 기준 왼쪽이 +** 다.

# 트랙 번호(TrackedObject.id). 0 이면 번호 없음이라 이 메시지에 싣지 않는다.
uint32 track_id

# 이 차가 올라간 MGeo 링크. 못 찾았으면 빈 문자열이고 lane_valid 가 false 다.
string lane_id

# 차선 중심에서 옆 거리 (m, 왼쪽 +).
float32 lateral_m

# 차선 진행 방향 속도 (m/s). 뒤로 가면 음수다.
float32 speed_long_mps

# 차선 좌우 방향 속도 (m/s, 왼쪽 +).
float32 speed_lat_mps

# 차량 진행 방향과 차선 진행 방향의 차이 (rad, −π~π).
float32 heading_error_rad

# 그 자리 차선 곡률 (1/m). 왼쪽으로 굽으면 +. 모르면 0 이고 curvature_valid 가 false 다.
float32 curvature_1pm

# 중심선에서 좌우 차선까지 거리 (m). 모르면 0 이다 — 차로 폭을 아는지는 lane_valid 와 별개다.
float32 left_half_m
float32 right_half_m

# **무엇을 믿을 수 있는지 드러낸다.** 0 을 그대로 쓰면 AI 가 정상값으로 오해한다.
#   lane_valid      링크를 찾았고 lateral · heading_error 가 유효하다
#   speed_valid     속도를 믿을 만하다(번호가 충분히 이어졌다 — risk.velocity_known_sec)
#   curvature_valid 곡률을 냈다
bool lane_valid
bool speed_valid
bool curvature_valid
