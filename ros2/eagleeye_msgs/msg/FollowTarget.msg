# 판단 노드가 제어 노드에 내리는 추종 목표. 토픽 ICD(docs/spec/06) §(3) 의 /decision/target.
#
# 제어 노드는 mode 를 보고 움직일지를 정한다. 이 토픽이 끊기면 제어 노드는
# 제동한다 — 마지막으로 받은 PATROL 을 믿고 계속 달리지 않는다. QoS 는 제어
# 지령 프로파일(RELIABLE · VOLATILE · depth 1)이다. 지난 지령이 늦게 뜬
# 제어 노드에 배달되면 안 되므로 TRANSIENT_LOCAL 을 쓰지 않는다.
std_msgs/Header header

# 차량 거동. 순찰 상태(PatrolState.state)와는 다른 축이다 — 상태가 PATROL 이어도
# 경로가 아직 서지 않았거나 측위가 끊기면 HOLD 를 낸다.
uint8 MODE_PATROL=0
uint8 MODE_FOLLOW=1
uint8 MODE_HOLD=2
uint8 MODE_RETURN=3
uint8 mode

# 추종 대상의 번호(TrackedObject.id). 대상이 없으면 0.
uint32 target_id

# FOLLOW 에서 유지할 차간거리 (m). 다른 모드에서는 쓰지 않는다(0).
float32 desired_gap

# FOLLOW 에서 따를 속도 (m/s). 다른 모드에서는 쓰지 않는다(0) — PATROL 속도는
# 제어 노드가 경로 곡률과 제한속도로 정한다.
float32 desired_speed
