# AI 이상 점수 — AI 파트가 트랙 하나마다 낸다. 토픽 ICD(docs/spec/06) §(3) 의 /ai/anomaly · AI 계약(docs/spec/12) §4.1.
#
# 판단 노드가 룰 위험도와 결합한다 — final = α · 룰 + (1 − α) · 100 · score (명세 08 §3.7-(3)). 1.0 s 넘게 끊기면
# α 1.0(룰 베이스만)으로 물러선다. 주기 ≥ 5 Hz · 동시 대상 최대 5대.
std_msgs/Header header

# 점수를 매긴 트랙의 번호(TrackedObject.id).
uint32 track_id

# 이상 점수 0.0 ~ 1.0.
float32 score

# 근거 코드 — 명세 12 §4.2 표준 코드만: LANE_TOUCH · LANE_CROSS · SWERVE · ZIGZAG · HARD_BRAKE · HARD_ACCEL ·
# FLOW_DEV · WEAVING · UNKNOWN. 표에 없는 코드는 판단 노드가 버린다.
string[] evidence_codes

# evidence_codes 와 같은 순서의 값. 뜻은 모델마다 다르다(세기 · 확률 등).
float32[] evidence_values

# 판정에 쓴 관측 구간 길이 (s).
float32 window_sec

# 모델 판본 — 예) 'iforest_v3' · 'rule_baseline_v1'. 관제 DB 에 저장된다(명세 12 §4.3).
string model_version
