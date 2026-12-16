# 신호등 상태 묶음. 토픽 /ground_truth/traffic_lights (S15P21A205-100).
#
# 지금은 시뮬레이터 신호 상태를 morai_io_node 가 gRPC 로 읽어 낸다. 명세 07 GT 사용 규칙의 참값이라
# 토픽을 /ground_truth/ 아래에 둔다 — 리뷰에서 바로 보이게. 카메라 인지가 신호를 내게 되면 같은 타입을
# /perception/traffic_lights 로 내고, 제어 노드는 traffic_light.topic 파라미터만 바꾼다.
#
# 10 Hz. QoS 는 센서 프로파일(BEST_EFFORT · VOLATILE · depth 1)이다 — 지난 상태는 쓸모가 없다.
# 받는 쪽은 신호마다 도착 시각으로 나이를 잰다. 끊기면 제어 노드가 정지선 앞에 선다.
std_msgs/Header header

# 어디서 온 상태인지 — 'sim'(시뮬레이터 신호 상태) · 'camera'(카메라 인지).
string source

# 이번에 읽은 신호. 조회에 실패한 교차로의 신호는 빠진다 — 받는 쪽에서는 그 신호의 나이가 늘어 끊김이 된다.
TrafficLight[] lights
