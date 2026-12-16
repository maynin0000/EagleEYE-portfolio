# 판단 노드가 관제로 올리는 이상주행 사건. 토픽 ICD(docs/spec/06) §(3) 의 /decision/event (decision → comm, 이벤트성).
#
# 같은 사건의 REPORT · UPDATE · HANDOVER · ABORT 는 같은 event_id 를 쓴다. QoS 는 이벤트/상태 프로파일(RELIABLE ·
# TRANSIENT_LOCAL · depth 10)이다 — 늦게 뜬 comm 도 최근 사건을 받는다.
std_msgs/Header header

# 사건 번호 — UUID 문자열.
string event_id

# 사건 종류. 숫자 대신 이 이름으로 비교한다.
uint8 EVENT_REGISTER=0
uint8 EVENT_REPORT=1
uint8 EVENT_UPDATE=2
uint8 EVENT_HANDOVER=3
uint8 EVENT_ABORT=4
uint8 event_type

# 대상 트랙 번호(TrackedObject.id).
uint32 track_id

# 번호판 · 외형 — 카메라 인지 전에는 빈 문자열(명세 §10-5). 예) vehicle_desc "빨간색 세단".
string plate_no
string vehicle_desc

# 위험도 0~100 (PatrolState.risk_score 와 같은 값).
float32 risk_score

# 대상 위치(WGS84 도) · 진행 방향(rad, 맵 x 축 동쪽 0 · 반시계 +) · 속력(m/s).
float64 suspect_lat
float64 suspect_lon
float32 suspect_heading
float32 suspect_speed

# 순찰차 위치(WGS84 도).
float64 patrol_lat
float64 patrol_lon

# 근거 코드(명세 12 §4.2 표준 코드)와 같은 순서의 값 — 룰 베이스는 코드별 위험도 기여분(감쇠 뒤).
string[] evidence_codes
float32[] evidence_values
