# 주행 기능 구현

순찰차의 주행 기능 넷이 **지금 코드에서** 어떻게 돌아가는지 정리한다(2026-09-26 작업 트리 기준). 값은 설정 파일의 현재 값이다.

| 문서 | 내용 |
|---|---|
| [자율주행.md](자율주행.md) | 순찰 기본 주행 — 노드 · 경로 · 조향 · 속도 · ACC · 신호 · 판단 상태 기계 · MORAI 연결 |
| [추월.md](추월.md) | 느린 앞차를 옆 차로로 앞지르고 돌아오기 — 느림 판정 · 상태 기계 · 차선 변경 기동 · 공격성 단계 |
| [보행자-급제동.md](보행자-급제동.md) | 사람이 있을 때 서기 — 횡단보도 정지 · 긴급제동(AEB) · 사람 분류 |
| [추적.md](추적.md) | 의심 차량 쫓기 — 대상 고르기 · 번호가 바뀌어도 이어 잡기 · 붙어 가기 · 칼치기 따라가기 · AI 카메라 융합 |

## 한 장 요약

| 기능 | 누가 정하나 | 누가 움직이나 | 핵심 파일 |
|---|---|---|---|
| 자율주행 | 판단 노드 — 순찰 상태 · 경로 | 제어 노드 — Pure Pursuit · 속도 PID | `eagleeye_decision/decision_node.py` · `eagleeye_control/control_node.py` · `driving/driver.py` |
| 추월 | 제어 노드 — 느린 앞차 판정 | 제어 노드 — 차선 변경 기동 | `driving/overtake.py` · `driving/lane_change.py` |
| 보행자 급제동 | 제어 노드 — 횡단보도 · 긴급제동 판정 | 제어 노드 — 속도 상한 · 풀 브레이크 | `driving/crosswalk_gate.py` · `driving/aeb.py` |
| 추적 | 판단 노드 — 대상 고르기(위험도 · AI 점수 또는 시연 모드) | 제어 노드 — 대상 쥐기 · 추종 · 차로 따라가기 | `eagleeye_decision/target.py` · `driving/chase_lock.py` · `driving/follow.py` · `driving/chase_lane.py` |

경로는 모두 `ros2/` 아래다. 제어의 `driving/` 은 `ros2/eagleeye_control/eagleeye_control/driving/` 이다.
