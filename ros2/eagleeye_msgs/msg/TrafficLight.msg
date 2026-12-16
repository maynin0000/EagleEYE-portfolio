# 신호등 하나의 상태. TrafficLightArray 의 원소 (S15P21A205-100).
#
# 번호는 MGeo traffic_light_set.json 의 idx 다(예: C119BS010024). 받는 쪽은 같은 맵에서 그 신호가
# 물린 링크를 찾아 정지선으로 쓴다. 시뮬레이터 gRPC 신호 id 와 같은 문자열이다(2026-09-14 실측).
string id

# 켜진 등 — 비트 조합이다. 여러 등이 같이 켜진다 — 48 = 직진 녹색 + 좌회전 녹색, 20 = 황색 + 직진 녹색.
# 값은 MORAI TrafficLightColor 비트와 같다. 여기 없는 비트(64 이상 · 우회전 · 유턴 화살표)도 받은 그대로 싣는다.
uint16 COLOR_RED=1
uint16 COLOR_YELLOW=4
uint16 COLOR_GREEN=16
uint16 COLOR_LEFT=32
uint16 color
