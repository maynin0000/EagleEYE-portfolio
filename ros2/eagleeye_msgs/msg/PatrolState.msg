# 판단 노드의 순찰 상태. 토픽 ICD(docs/spec/06) §(3) 의 /decision/state.
#
# 상태가 바뀔 때만 내지 않고 10 Hz 로 계속 낸다. 받는 쪽은 도착이 끊긴 것으로
# 판단 노드가 죽었음을 안다. QoS 는 이벤트/상태 프로파일(RELIABLE ·
# TRANSIENT_LOCAL · depth 10)이라 늦게 뜬 구독자도 마지막 상태를 바로 받는다.
std_msgs/Header header

# 상태 코드 — 명세 §3.7-(1). 숫자 대신 이 이름으로 비교한다.
uint8 STATE_PATROL=0
uint8 STATE_OBSERVE=1
uint8 STATE_REPORT=2
uint8 STATE_TRACKING=3
uint8 STATE_HANDOVER=4
uint8 STATE_RETURN=5
uint8 STATE_ABORT=6
uint8 state

# 추적 중인 대상의 번호(TrackedObject.id). 대상이 없으면 0.
uint32 target_id

# 위험도 0~100 (명세 §3.7-(2)). 위험도를 산정하기 전에는 0.
float32 risk_score

# OBSERVE 에 들어간 뒤 흐른 시간 (s). OBSERVE 가 아니면 0.
float32 observe_elapsed

# ABORT 이유. ABORT 일 때만 채운다 — 예) '경로 이탈 6.3 m', '과속 31.2 m/s'.
string abort_reason

# 서 있는 이유. HOLD 일 때만 채운다 — 예) '관제 순찰 정지', '경로 없음', '인지 pose 끊김'.
# **관제가 순찰 정지를 확인하는 근거다.** state 는 STATE_PATROL 그대로라 이 필드가 없으면
# 정지했는지 순찰 중인지 구분할 수 없고, STOP_PATROLLING 명령이 늘 STATE_NOT_CONFIRMED 로
# 실패한다(2026-09-22 실측).
string hold_reason
