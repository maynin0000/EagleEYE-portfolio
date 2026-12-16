# eagleeye_decision — 순찰 판단

인지 pose 로 순찰 상태를 정하고 제어 노드에 추종 목표를 내린다. 경로 이탈 · 과속 ABORT 를 판정하고, 주변 트랙 위험도(룰 베이스 v1)로 따라갈 대상을 골라 OBSERVE · REPORT · TRACKING 으로 FOLLOW 를 내고, 관제 명령(`/comm/command`)으로 기각 · 인계 · 순찰 정지를 한다.

## 노드·토픽

| 방향 | 토픽 | 타입 | 주기 | QoS |
|---|---|---|---|---|
| 구독 | `/perception/pose` | `nav_msgs/Odometry` | 인지 노드 발행 주기 | SensorData (BEST_EFFORT) |
| 구독 | `/perception/tracks` | `eagleeye_msgs/TrackedObjectArray` | 인지 노드 발행 주기 | SensorData (BEST_EFFORT) |
| 구독 | `/ai/anomaly` | `eagleeye_msgs/AnomalyScore` | AI 파트 ≥ 5 Hz — 없으면 룰 베이스 | BEST_EFFORT · VOLATILE · 10 |
| 구독 | `/comm/command` | `std_msgs/String` (JSON) | 관제 · 관리 패널 — 이벤트성 | RELIABLE · VOLATILE · 10 |
| 발행 | `/decision/state` | `eagleeye_msgs/PatrolState` | 10 Hz | RELIABLE · TRANSIENT_LOCAL · 10 |
| 발행 | `/decision/target` | `eagleeye_msgs/FollowTarget` | 10 Hz | RELIABLE · VOLATILE · 1 |
| 발행 | `/decision/event` | `eagleeye_msgs/SuspectEvent` | REPORT · 보고한 대상을 놓을 때 | RELIABLE · TRANSIENT_LOCAL · 10 |
| 발행 | `/control/lane_change_request` | `std_msgs/String` | 대상 차로 변경을 따라갈 때 한 번 | RELIABLE · VOLATILE · 10 |
| 발행 | `/decision/route` | `std_msgs/String` (JSON) | 경로가 바뀔 때 | RELIABLE · TRANSIENT_LOCAL · 1 |

| 항목 | 값 |
|---|---|
| 노드 · ParticipantIndex | `decision_node` · 10 |
| 보지 않는 것 | 참값(`/ground_truth/*`) · MORAI. 판단은 인지한 값으로만 한다 |

## 실행

```bash
# 1) 인지 — eagleeye_perception/scripts/perception.sh
# 2) MORAI 경계 — 제어권 인수. 제어 명령이 올 때까지 제동한다
wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_morai_io/scripts/morai_io.sh
# 3) 판단 — 순찰 경로 인자는 제어 노드와 같게 준다
wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_decision/scripts/decision.sh -p map_name:=R_KR_PG_K-City
# 4) 제어 — 판단 노드가 PATROL 을 내기 전까지 제동한 채 서 있다
wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_control/scripts/control.sh -p map_name:=R_KR_PG_K-City
```

| 상황 | 할 일 |
|---|---|
| 빌드 | `colcon build --packages-select eagleeye_common eagleeye_decision` — 경로 코드를 `eagleeye_common` 에서 가져온다 |
| 메시지 | `PatrolState` · `FollowTarget` 이 든 `eagleeye_msgs` 를 ASCII 워크스페이스에 빌드해 둔다 ([eagleeye_msgs](../eagleeye_msgs/README.md)) |
| ABORT 뒤 | 선 채로 3 s 뒤 RETURN 으로 경로에 다시 붙는다(아래 경로 복귀). 복귀가 안 되면 ABORT 가 남는다 — 차를 경로 위에 두고 `decision.sh` 를 다시 띄운다 |

## 상태와 모드

`state` 는 순찰 임무가 어디까지 왔는지, `mode` 는 차가 지금 어떻게 움직여야 하는지다. 명세 §3.7-(1) 일곱 상태를 모두 낸다.

| 상황 | state | mode | 제어 노드 |
|---|---|---|---|
| 경로 생성 전 | PATROL 0 | HOLD 2 | 제동 |
| 인지 pose 가 `pose_timeout_sec` 넘게 끊김 | PATROL 0 | HOLD 2 | 제동. pose 가 돌아오면 바로 PATROL |
| 순찰 주행 | PATROL 0 | PATROL 0 | 주행 |
| 따라갈 수 있는 트랙 위험도 ≥ 25 | OBSERVE 1 | FOLLOW 1 · 대상 번호 | 대상과 갭을 맞춘다 — 추월 · 회피를 새로 시작하지 않는다 |
| 위험도 ≥ 65 · 관찰 ≥ 10 s · 근거 2종 | REPORT 2 | FOLLOW 1 · 대상 번호 | 같다 |
| REPORT 뒤 `tracking.start` auto(바로) · command(`START_TRACKING`) | TRACKING 3 | FOLLOW 1 · 대상 번호 | 같다 |
| TRACKING 에서 관제 `RETURN_TO_PATROL`(인계) | HANDOVER 4 → RETURN 5 | FOLLOW 1 → RETURN 3 | 3 s 따라가다 경로로 붙는다 |
| OBSERVE · REPORT 에서 관제 `RETURN_TO_PATROL`(기각) | PATROL 0 | PATROL 0 | 순찰로 — 그 번호는 60 s 다시 관찰하지 않는다 |
| 관제 `STOP_PATROLLING` | PATROL 0(대상을 놓는다) | HOLD 2 | 제동. `START_PATROL` 까지 — ABORT 는 풀지 않는다 |
| 대상 차로 변경 2회(SAFE-06) | PATROL 0 | PATROL 0 | **관찰 중에만.** 순찰로 돌아간다 — 그 번호는 60 s 다시 관찰하지 않는다. 추적 중에는 몇 번을 바꿔도 안 놓는다 |
| geofence · 경로 이탈 · 과속 | ABORT 6 | HOLD 2 | 제동. 선 채로 `return.abort_hold_sec` 3 s 가 지나면 RETURN |
| 추종 중 SAFE-02 3 s · 대상 소실 5 s(SAFE-05) | ABORT 6 | HOLD 2 | 같다 |
| 경로 복귀 중 | RETURN 5 | RETURN 3 | 3 m/s 이하 · 앞보기 8 m 로 경로에 붙는다. 합류하면 PATROL |
| 복귀 불가 · 시간 초과 · 시도 초과 | ABORT 6 | HOLD 2 | 제동. 풀리지 않는다 |
| 판단 노드 없음 · 지령 끊김 | — | — | `decision.timeout_sec` 1.0 s 뒤 제동 |

## ABORT 판정

| 조건 | 파라미터 | 기본값 | 재는 값 |
|---|---|---|---|
| geofence (SAFE-04) | `abort.geofence_m` | 500.0 m | 경로 이탈과 같은 거리 — 먼저 본다 |
| 경로 이탈 | `abort.path_offset_m` | 6.0 m | 인지 pose 에서 경로 최근접 웨이포인트까지 거리 |
| 과속 | `abort.speed_mps` | 30.0 m/s | 인지 pose 종방향 속력 |

| 규칙 | 이유 |
|---|---|
| 한계와 같으면 위반이 아니다(`>`) | 제어 노드에 있던 판정과 같다 |
| 모르는 값으로는 ABORT 하지 않는다 | pose 가 끊기면 HOLD 로 세우고 기다린다 |
| 이유에 측정값과 한계를 같이 적는다 | `경로 이탈 6.30 m > 6.00 m` — 한계를 낮춘 시험에서도 읽힌다 |
| ABORT 순간의 위치 · heading · 속력을 로그에 남긴다 | 명세 §3.7 "마지막 위치·시각·방향". 관제 전송은 comm 몫 |

## 경로 복귀 (RETURN) — S15P21A205-99

명세 §3.7-(1) ABORT → RETURN → PATROL. 복귀 수치는 명세에 없어 정했다(`return.*`, `patrol_fsm.ReturnRules`).

| 단계 | 조건 | 결과 |
|---|---|---|
| ABORT | geofence · 경로 이탈 · 과속 | 제동(HOLD). 이유 · 위치를 로그에 남긴다 |
| 복귀 시작 | 선 채로(`stop_speed_mps` 0.3 m/s 미만) `abort_hold_sec` 3 s | RETURN — 제어 노드가 `return.max_speed_mps` 3 m/s 이하 · 앞보기 하한 `return.min_lookahead_m` 8 m 로 붙는다 |
| 합류 | 중심선까지 `merge_offset_m` 0.5 m 안 · 진행 방향 차이 `merge_heading_deg` 15° 안이 `merge_hold_sec` 2 s 이어짐 | PATROL |
| 복귀 중 ABORT | 과속 · 복귀를 시작할 때보다 `max_away_m` 10 m 넘게 멀어짐 | ABORT → 다시 복귀(시도 횟수에 센다) |
| 풀리지 않는 ABORT | 복귀를 시작할 때 이탈 `max_offset_m` 30 m 초과 · 복귀 `timeout_sec` 90 s 초과 · `max_attempts` 3 번 모두 합류 못 함 | 사람이 차를 경로 위에 두고 판단 노드를 다시 띄운다 |

| 규칙 | 이유 |
|---|---|
| 복귀 중에는 경로 이탈 · geofence 를 보지 않는다 | 일부러 경로 밖에서 돌아오는 중이라 그대로 보면 곧바로 다시 ABORT 한다 |
| 합류에 진행 방향을 같이 본다 | 경로를 가로지르는 순간에도 이탈은 0 에 가깝다 |
| 진행 방향 차이 | 자차 yaw 와 가장 가까운 경로점에서 다음 점으로 가는 방향의 차이 |
| 시험 배치 | `python3 eagleeye_morai_io/scripts/place_on_route.py --map R_KR_PG_K-City --link <링크> --lateral 3.0 --go` — 출발점에서 옆으로 비켜 둔다(왼쪽 +) |

## 관찰 · 보고 — S15P21A205-102

명세 §3.7-(1) · §3.11. REPORT 뒤 추적 · 인계 · 관제 명령은 아래 절(S15P21A205-103). `/ai/anomaly` 구독 · `/decision/event` 는 동결 메시지(AnomalyScore · SuspectEvent)와 함께 두 번째 MR 로 올린다.

| 전이 | 조건 |
|---|---|
| PATROL → OBSERVE | 따라갈 수 있는 트랙의 최종 위험도 ≥ 25 — 그 트랙이 대상이고 FOLLOW 에 번호를 싣는다 |
| OBSERVE → REPORT | 위험도 ≥ 65 · 관찰 ≥ 10 s · 서로 다른 근거 ≥ 2종 |
| OBSERVE → PATROL | 관찰 ≥ 40 s · 위험도 < 25 |
| OBSERVE · REPORT → PATROL | SAFE-06 추종 포기 |
| OBSERVE · REPORT → ABORT | 안전 한계(geofence · 경로 이탈 · 과속) · SAFE-02 · SAFE-05 — 선 채로 3 s 뒤 RETURN |

| 규칙 | 판정 | 명세에 없어 정한 것 · 이유 |
|---|---|---|
| 따라갈 수 있다 | 순찰 경로에서 5 m 안 · 진행 방향 45° 안 · 앞범퍼에서 경로를 따라 0~80 m | 제어 FOLLOW 는 순찰 경로를 따라 갭을 잰다 — 경로 밖 · 뒤 · 마주 오는 차는 못 따라간다 |
| 번호 다시 잇기 | 대상 번호가 사라지면 마지막 자리를 속도로 민 곳 3 m 안 · 방향 45° 안 가장 가까운 트랙(1 s 안). 위험도 사건 · 차로 변경 수를 새 번호로 옮긴다 | 레이더 추적기는 한 프레임만 놓쳐도 새 번호를 준다 · 레이더와 LiDAR 가 번갈아 잡으면 번호가 바뀐다 |
| SAFE-02 | **모드가 문턱을 정한다**(2026-09-22) — 순찰(OBSERVE · REPORT)은 갭 < 8 m 또는 차두시간 < 0.8 s, 추적(TRACKING · HANDOVER)은 < 2 m 또는 < 0.2 s 가 3 s 이어지면 ABORT | 자차가 3 m/s 보다 느리면 세지 않는다 — 신호 대기 · 정체에서 앞차 뒤에 서는 것. 명세 25 m · 1.5 s 에서 내린 값이다 — 추적 차간 5 m 를 사용자가 정했고(2026-09-22) 순찰도 그에 맞춰 15 m 로 잡았다. 제어 쪽 차간표는 [제어 README 「모드별 차간」](../eagleeye_control/README.md#모드별-차간-2026-09-22-결정) |
| SAFE-05 | 대상을 5 s 넘게 못 따라가면(안 보임 · 범위 밖) ABORT — 대상 마지막 자리를 로그에 남긴다 | |
| SAFE-06 | **관찰(OBSERVE·REPORT)에서만** — 대상 차로 변경 1회 → 같은 쪽으로 `/control/lane_change_request`, 2회 → PATROL. **추적(TRACKING·HANDOVER)에서는 제한이 없다**(2026-09-24 · 명세 이탈 — 차로를 두 번 바꾸며 달아나는 차를 놓게 된다). 포기한 번호는 60 s 다시 관찰하지 않는다 |
| AI 결합 | `final = α · 룰 + (1 − α) · 100 · AI 점수`, α 기본 1.0. `/ai/anomaly` 가 1 s 끊기면 α 1.0 으로 폴백하고 로그 | 그 트랙 점수가 없으면 그 트랙만 α 1.0 · 2종에 AI 코드를 합쳐 센다(UNKNOWN 제외) |
| 관제 사건 | REPORT 에 들어갈 때 `/decision/event` REPORT(새 사건 번호), 보고한 대상을 안전 ABORT · 추종 포기로 놓으면 같은 번호로 ABORT. 위경도는 MGeo 원점(UTM 52N) · 근거 값은 코드별 위험도 기여분 | REGISTER 는 내지 않는다 — 관제 API 는 확정 사건만 등록한다(명세 14 §7.5). UPDATE · HANDOVER 는 아래 절 |

| 로그 | 예 |
|---|---|
| 전이 | `판단 PATROL·PATROL → OBSERVE·FOLLOW #12 — 관찰 시작 #12 — 위험도 34.0 ≥ 25` |
| 번호 다시 잇기 | `대상 번호 #12 → #15 — 인지가 같은 차를 새 번호로 냈다(예측 자리 3 m 안)` |
| 차로 변경 따라감 | `대상 #15 차로 변경 1회째 — 제어에 차선 변경 left 요청 (관찰 — 1회까지)` · 추적 중이면 `(추적 — 제한 없음)` |
| ABORT | `ABORT — SAFE-05 대상 #15 소실 5.1 s > 5 s · 위치 (…) · 대상 마지막 자리 (…). 차를 세운다` |
| 사건 | `사건 REPORT #15 — 위험도 71.0 · 근거 LANE_CROSS·SWERVE · 대상 37.2…, 126.7… · 사건 1b2c3d4e` |
| AI 점수 | `AI 점수 들어옴 — α 0.5` · `AI 점수 1 s 넘게 끊김 — α 1.0 으로 폴백(룰 베이스만)` |

## 추적 · 인계 · 관제 명령 — S15P21A205-103

추적 시작 트리거는 백엔드가 정해지면 `tracking.*` 파라미터만 바꾼다(2026-09-15 결정). 관제 연동 노드(comm)가 붙기 전에는 `scripts/comm_command.py` 로 명령을 흉내 낸다.

| 전이 | 조건 |
|---|---|
| REPORT → TRACKING | `tracking.start` `auto`(기본) — 보고 뒤 `auto_after_sec` 0 s · `command` — `start_command` `START_TRACKING` 명령 |
| REPORT → OBSERVE | SAFE-07 — `command` 에서 보고 뒤 `response_timeout_sec` 120 s 명령이 없으면. 관찰 10 s 를 다시 채우면 같은 사건 번호로 다시 보고 |
| OBSERVE · REPORT → PATROL | `end_command` `RETURN_TO_PATROL` — 기각. 그 번호는 60 s 다시 관찰하지 않는다 |
| TRACKING → HANDOVER → RETURN → PATROL | `RETURN_TO_PATROL` — 인계 완료로 본다(백엔드는 인계 버튼 · 기각 모두 이 명령). `handover_sec` 3 s 따라간 뒤 경로로 붙는다. 경찰차 위치는 쓰지 않는다 |
| 어느 상태 → HOLD | `STOP_PATROLLING` — 대상을 놓고 선다. `START_PATROL` 로 다시 순찰. ABORT 는 풀지 않는다 |

| `/comm/command` | 규칙 |
|---|---|
| 형식 | 백엔드 `command.request` 의 `data` 그대로 — `command_id` · `command_type` · `session_id` · `vehicle_code` · `route_code` · `scenario_id` · `event_id` · `track_id`. 봉투째 와도 받는다 |
| 거르는 것 | 이미 받은 `command_id` · 읽을 수 없는 글 · 모르는 `command_type` · 열린 사건과 다른 `event_id` · 지금 대상과 다른 `track_id`(`TRACK-17` · 17) |
| 관제 사건 | TRACKING 동안 UPDATE(`event.update_sec` 1 s) · HANDOVER 에 들어갈 때 HANDOVER · 기각 · 인계 · 정지로 놓으면 닫기만(백엔드가 이미 닫았다) |

| 시험 도구 | 예 |
|---|---|
| 순찰 정지 · 시작 | `python3 eagleeye_decision/scripts/comm_command.py STOP_PATROLLING` · `… START_PATROL` |
| 기각 · 인계 | `… RETURN_TO_PATROL --event-id <사건 번호> --track-id 17` |
| 추적 시작(`command` 모드) | `… START_TRACKING` |
| 같은 명령 다시 · 깨진 글 | `… START_PATROL --command-id same` · `… 'not json' --raw` |

## 대상 선정 — 누구를 쫓나 (S15P21A205-204)

`target.choose` 가 **따라갈 수 있는 트랙 가운데 하나**를 고른다. 무엇을 기준으로 고를지는
파라미터 `suspect.source` 다. 추종 범위(경로 앞 `target.range_m` · 옆 `max_offset_m` ·
진행 방향 `max_heading_deg`)는 `follow_view` 가 먼저 걸러 준 뒤다.

| `suspect.source` | 고르는 기준 | 언제 |
|---|---|---|
| **`rule`** (기본) | 최종 위험도가 가장 높은 트랙. **위험도 0 이면 후보가 아니다** | 운영 |
| `ahead` | 갭이 가장 작은 **움직이는** 앞차. 위험도를 보지 않는다 | **시험용** |

`ahead` 는 AI(의심 판별)가 없는 동안 추적 배관(대상 선정 → OBSERVE → FOLLOW → TRACKING →
소실 복귀)을 돌려 보기 위한 자리다. 정상 주행하는 앞차는 룰 위험도가 0 이라 `rule` 로는
영원히 후보에 들어오지 않는다. **정상 차를 쫓으므로 시연 · 데이터 수집에 쓰지 않는다** —
켜면 기동 로그에 경고 한 줄이 나온다.

| 규칙 | 이유 |
|---|---|
| 고른 트랙에 위험도 바닥값 `suspect.ahead_risk`(30)를 준다 | 25(OBSERVE)는 넘고 65(REPORT)는 안 넘어 기본은 OBSERVE 까지다. TRACKING 까지 보려면 70 을 준다 |
| **추종 범위 안일 때만** 바닥값을 준다 | 모든 트랙에 주면 길가 구조물까지 위험도를 갖는다 |
| 룰 위험도가 더 높으면 그쪽이 이긴다 | `max(실제 위험도, ahead_risk)` |
| **움직이는 것만 고른다** (`suspect.ahead_min_speed_mps` 2.0) | 갭만 보면 구조물 · 정차한 차가 대상이 되고 그 앞에 서서 추적이 시작되지 않는다 — 2026-09-18 K-City 실측에서 갭 18.8 m 가 몇 분간 안 변한 채 정지했다. 위험도 룰의 `min_speed_mps` 와 같은 값이어야 한다 |
| 마주 오는 차는 빠진다 | 경로 방향 속도가 음수다 |
| 같은 값이면 번호가 작은 쪽 | 틱마다 대상이 흔들리면 FSM 이 잡았다 놓기를 되풀이한다 |

AI 가 붙으면 이 자리만 `rule` 로 되돌리고 `/ai/anomaly` 점수를 결합한다 — 배선은 그대로다.

## 위험도 — S15P21A205-101

명세 §3.7-(2) 룰 베이스 v1. `risk = min(100, Σ w · 0.5^(Δt / 20 s))` — 최근 20 s 사건만, 사건 하나가 n 하나. 트랙 번호마다 따로 재고 `PatrolState.risk_score` · `target_id` 에 가장 높은 트랙을 싣는다(없으면 0). OBSERVE 전이는 S15P21A205-102.

| 입력 | 내용 |
|---|---|
| 트랙 | `/perception/tracks` 번호 · 위치 · 속도. 번호가 `risk.velocity_known_sec` 1 s 넘게 이어져야 속도를 믿는다. 같은 위치로 다시 온 트랙은 표본으로 넣지 않는다 |
| 차로 | `eagleeye_common.lane_index` — 같은 방향 차로 중심선까지 옆 거리 · 좌우 차선까지 반폭 · 흰 점선인지 · 제한속도. 경로를 세울 때 같은 맵으로 만든다 |
| 카메라 | 쓰지 않는다(2026-09-15 결정) |

| 코드 | w | 명세 판정 | 세는 방법 — 명세에 없어 정한 것 |
|---|---|---|---|
| `LANE_TOUCH` | 12 | \|옆 거리\| > 반폭 − 0.9 m 가 0.3 s | 한 번 다가갈 때 1. 차로 안으로 돌아올 때 · 4 s 넘게 머물 때 센다 |
| `LANE_CROSS` | 22 | \|옆 거리\| > 반폭 | 한 번 넘을 때 1. 넘지 않는 선(실선 · 황색)은 넘는 순간, 흰 점선은 돌아올 때 · 4 s 넘게 걸칠 때 |
| (차로 변경) | — | — | 흰 점선을 넘어 옆 차로 안쪽에 0.5 s 자리 잡으면 그 넘음은 세지 않는다 — 방향지시등을 못 봐 정상 변경과 못 가른다 |
| `SWERVE` | 12 | 부호 반전 + 진폭 > 0.3 m, 2 s 안 | +0.3 m 너머에서 −0.3 m 너머로(또는 반대로) 2 s 안에 건너갈 때 1 |
| `ZIGZAG` | 25 | SWERVE 3회 / 6 s | SWERVE 와 따로 더한다. 센 뒤 SWERVE 를 새로 3번 모아야 다시 |
| `HARD_BRAKE` · `HARD_ACCEL` | 10 · 8 | a_x < −3 · > +3 m/s² | 1 s 창 속력 최소제곱 기울기가 0.5 s 이어지면 1. 2 m/s² 안으로 풀려야 다시 |
| `FLOW_DEV` | 10 | \|속도 − 흐름\| > 5.5 m/s | 2 s 이어지면 1 · 계속되면 10 s 마다. 흐름은 같은 방향 트랙 3대 이상 중앙값, 모자라면 제한속도 — 그때는 빠를 때만(SC-04 정체 저속) |

| 오탐 막기 | 이유 |
|---|---|
| 2 m/s 넘게, 처음 자리에서 3 m 넘게 움직인 트랙만 | 서 있는 물체 · 흔들리는 클러스터 |
| 차선을 아는 차로 안쪽에 1 s 머문 뒤부터 센다. 이어진 차로(앞뒤 링크)를 잃으면 다시 | 가드레일 · 벽 클러스터는 자차를 따라 움직여 달리는 차처럼 보여도 차로 밖이다 |
| 옆 거리 0.6 s 저역통과 | 클러스터 중심 · 레이더 반사점이 프레임마다 흔들린다 |
| 차선을 모르는 곳에서는 차선 사건을 보지 않는다 | K-City 코스 표본의 16 % — 대부분 교차로 안 |

| 로그 | 예 |
|---|---|
| 사건 | `위험 사건 #12 LANE_CROSS +22 — 왼쪽 흰 점선 · 최대 옆 2.05 m / 반폭 1.76 m · 차로 안으로 돌아옴 · 위험도 34.0` |
| 상태 줄 | `[PATROL·PATROL] 이탈 0.12 m · v  8.00 m/s · 위험 #12 34 (LANE_TOUCH·LANE_CROSS) · 트랙 8 · 움직임 1 · 차로 1` — 움직임 · 차로는 위 오탐 막기를 지난 트랙 수 |

## 순찰 경로

| 항목 | 내용 |
|---|---|
| 만드는 곳 | `eagleeye_common.route.plan_route` — 제어 노드 · 주행 기록기와 같은 함수 ([`eagleeye_common`](../eagleeye_common/README.md)) |
| 시작 링크 | `start_link` 파라미터. 비우면 첫 pose 에서 진행 방향이 맞는 링크 |
| 제어 노드와 같은 경로인 근거 | 같은 링크면 같은 점이 나온다. 위치로 고를 때는 차가 서 있어야 하는데, 제어 노드는 PATROL 을 받기 전에 출발하지 않는다 |
| 경로 규칙을 바꿀 때 | `plan_route` 만 고친다 (웨이포인트 CSV 등) |

## 추적 경로 — S15P21A205-163

대상이 교차로에서 순찰 코스를 벗어나면 추종 범위(경로 앞 80 m · 옆 5 m) 밖으로 나가 5 초 뒤 SAFE-05 로 ABORT 됐다. 이제 **대상이 있는 링크까지 경로를 다시 깐다**.

| 언제 | 무엇을 |
|---|---|
| OBSERVE · REPORT · TRACKING · HANDOVER 중 대상 링크가 지금 경로에 없다 | 자차 링크 → 대상 링크 최단 chain + 그 앞 `chase.ahead_links` 만큼 (`chase.plan_chase`) |
| 추적이 끝났고 자차가 코스 위다 | 순찰 코스로 되돌린다 |
| 추적이 끝났고 자차가 코스 밖이다 | 코스의 **아무 링크**까지 chain — 거기 닿으면 코스로 바뀐다 (`chase.plan_back` → `LinkMap.path_to_any`). **첫 링크 하나만 노리면 그 링크가 뒤에 있을 때 길이 없다고 나와 자차가 갇힌다**(2026-09-24 실측) |

**경로는 좌표가 아니라 MGeo 링크 번호 목록(chain)으로 제어 노드에 보낸다.** 판단과 제어는 각자 경로를 만들기 때문에 둘이 다른 경로를 보면 제어는 멀쩡히 따라가는데 판단이 경로 이탈로 ABORT 한다. 같은 chain 을 같은 `route.build_chain` 에 넣어야 글자 그대로 같은 경로가 되고, 받는 쪽이 정지선 · 방향지시등 · 차선 변경 구간까지 다시 만들 수 있다.

```json
{"kind": "chase", "closed": false, "chain": ["A219BS010323", "A219BS010324"]}
```

경로 전환은 이탈 판정보다 **먼저** 한다 — 새 경로로 옮긴 뒤 그 경로에 대고 재야 옮기는 순간 거짓 이탈이 나지 않는다.

## 파라미터 (`config/decision.yaml`)

| 키 | 기본값 | 뜻 |
|---|---|---|
| `rate_hz` | 10.0 | 발행 주기 |
| `map_name` · `mgeo_dir` · `start_link` | `R_KR_PG_KIAPI` · '' · '' | 순찰 경로. 제어 노드와 같게 준다 |
| `pose_timeout_sec` | 1.0 | 인지 pose 가 이만큼 끊기면 HOLD |
| `abort.path_offset_m` · `abort.speed_mps` · `abort.geofence_m` | 6.0 · 30.0 · 500.0 | ABORT 한계 |
| `return.*` | 3.0 · 0.3 · 30.0 · 10.0 · 0.5 · 15.0 · 2.0 · 90.0 · 3 | 경로 복귀 — `abort_hold_sec` · `stop_speed_mps` · `max_offset_m` · `max_away_m` · `merge_offset_m` · `merge_heading_deg` · `merge_hold_sec` · `timeout_sec` · `max_attempts` (위 표) |
| `risk.velocity_known_sec` | 1.0 | 번호가 이만큼 이어져야 속도를 믿는다 |
| `risk.*` | `risk.RiskConfig` | 위험도 판정 수치 — 위 표. `decision.yaml` 에 키마다 뜻을 적었다 |
| `risk.weight.*` | 12 · 22 · 12 · 25 · 10 · 8 · 10 | 명세 가중치 — `lane_touch` · `lane_cross` · `swerve` · `zigzag` · `hard_brake` · `hard_accel` · `flow_dev` |
| `observe.*` | 25 · 65 · 10 · 2 · 40 · 5 · 1 · 60 · 8 · 0.8 · 3 · 3 | 관찰 · 보고 — `observe_risk` · `report_risk` · `report_after_sec` · `report_codes` · `release_after_sec` · `lost_sec` · `max_lane_changes` · `cooldown_sec` · `safe_gap_m` · `safe_thw_sec` · `safe_violation_sec` · `safe_min_speed_mps`. 추적 문턱은 `chase_safe_gap_m`(2) · `chase_safe_thw_sec`(0.2) |
| `target.*` | 80 · 5 · 45 · 3.7 · 10 · 3 · 1 · 2 | 추종 대상 — `range_m` · `max_offset_m` · `max_heading_deg` · `ego_front_m` · `back_m` · `reattach_m` · `reattach_sec` · `min_speed_mps` |
| `suspect.source` | `rule` | 대상 선정 기준 — `rule`(위험도) · `ahead`(앞차, **시험용**). 위 표 |
| `suspect.ahead_risk` · `suspect.ahead_min_speed_mps` | 30.0 · 2.0 | `ahead` 에서 줄 위험도 바닥값 · "움직이는 차" 로 볼 최소 경로 방향 속도 |
| `ai.alpha` · `ai.fresh_sec` | **0.8** · 1.0 | AI 점수 결합 α · 끊김 판정. 0.8 은 실측으로 골랐다 — 정상 주행 차량의 AI 점수가 중앙 0.617 이라 더 낮추면 지나가는 차가 전부 관찰 대상이 된다([decision.yaml](config/decision.yaml) 주석에 α별 표) |
| `tracking.*` | auto · 0 · START_TRACKING · RETURN_TO_PATROL · 120 · 3 | 추적 · 인계 — `start` · `auto_after_sec` · `start_command` · `end_command` · `response_timeout_sec` · `handover_sec` |
| `event.update_sec` | 1.0 | TRACKING 동안 관제 사건 UPDATE 간격 |
| `chase.*` | true · 6 · 1.0 | 추적 경로 — `enabled` · `ahead_links`(대상 링크 뒤로 더 이어 둘 링크 수) · `retry_sec`(같은 대상 링크를 다시 찾아보는 간격) |

## 구조

| 파일 | 내용 |
|---|---|
| `patrol_fsm.py` | 상태 머신. ROS 없이 돈다 — `Observation` → `Decision(state, mode, 이유)` |
| `risk.py` | 위험도. ROS 없이 돈다 — 트랙별 표본(위치 · 속도 · 차로 후보) → 사건 · 누적 · 차로 변경 수 · 번호 옮기기 |
| `target.py` | 추종 대상 — 경로 앞 추종 범위 · 번호 다시 잇기. ROS 없이 돈다 |
| `fusion.py` | AI 점수 결합 — α · 끊김 폴백 · 근거 코드 합치기. ROS 없이 돈다 |
| `event.py` | 관제 사건 내용 — 위경도 · 방향 · 속력 · 근거 · 사건 번호. ROS 없이 돈다 |
| `command.py` | 관제 명령 해석 — command.request data · track_id 형식 · 같은 명령 한 번만. ROS 없이 돈다 |
| `scripts/comm_command.py` | 관제 명령 시험 도구 — JSON 한 건을 `/comm/command` 로(`--raw` 는 글 그대로) |
| `decision_node.py` | ROS 2 배선 · 경로 · 이탈 계산 · 트랙 → 위험도 표본 · 발행 · 로그 |
| `scripts/decision.sh` | 환경 · 사전 점검 · 실행 |
| `test/test_patrol_fsm.py` | 전이(geofence · 이탈 · 과속) · ABORT → RETURN(정지 대기 · 복귀 불가) · 합류(이탈 · 방향 · 지속) · 복귀 중 ABORT · 시간 초과 · 시도 초과 · HOLD · OBSERVE · REPORT 전이 경계 · SAFE-02 · 05 · 06 · 대상 번호 바꾸기 · 코드값이 메시지 상수와 같은지 |
| `test/test_command.py` | 명령 data · 봉투 · track_id 형식 · 잘못된 글 · 같은 명령 번호 |
| `test/test_target.py` · `test/test_fusion.py` · `test/test_event.py` | 추종 범위(갭 · 옆 거리 · 방향 · 순환 경로) · 번호 다시 잇기 · α 결합 · 폴백 · 트랙별 점수 · 코드 · 근거 값 합치기 · 사건 위경도 · 방향 · 속력 · 번호 · 메시지 상수 |
| `test/test_risk.py` | 사건별 판정(닿음 · 넘음 · 차로 변경 · 반전 · 지그재그 · 급감속 · 급가속 · 흐름 · 제한속도) · 오탐 막기(흔들림 · 서 있음 · 속도 모름 · 차로 밖) · 차선 모르는 곳 · 감쇠 · 창 · 상한 · 가장 높은 트랙 |

## 상태

| 항목 | 상태 |
|---|---|
| 단위 테스트 | 86 통과 — 상태 머신 39 · 위험도 23 · 대상 5 · AI 결합 6 · 사건 4 · 명령 9 (2026-09-15) |
| 관제 명령 실측 (S15P21A205-103) | K-City 순찰 중 `STOP_PATROLLING` → `PATROL·HOLD (관제 순찰 정지)` · 5.58 m/s 에서 3 s 안에 정지 · 같은 command_id 무시 · 깨진 JSON 경고 · 모르는 명령 무시 · 선 채로 받은 `RETURN_TO_PATROL` 영향 없음 · `START_PATROL` 로 재출발(13 s 뒤 6.98 m/s) · 트레이스백 0 (2026-09-15). 추적 · 인계 실주행은 시험 차량 뒤 |
| K-City 순찰 중 위험도 (S15P21A205-101) | 제어 557 s 순찰(상태 줄 전부 판단 PATROL) 동안 `/decision/state` 5,685건 risk_score 모두 0 · 위험 사건 0 · 트레이스백 0. 인지 트랙 12,001건에서 2 m/s 넘게 보인 번호 79개 — 움직임 조건을 지난 트랙 상태 줄 최대 2 · 차로 안쪽에 붙은 트랙 0 (2026-09-15). 정상 · 이상 주행 차량 대상은 시험 차량 뒤 |
| K-City 순찰 중 관찰 전이 연결 (S15P21A205-102) | 제어 상태 줄 250(전부 판단 PATROL · 1 m/s 넘게 달린 줄 162 · 최고 9.64 m/s) 동안 `/decision/state` 2,613건 전부 PATROL · risk_score 0 — OBSERVE 진입 0 · ABORT 0 · 차선 변경 요청 0 · 트레이스백 0 (2026-09-15). 이상주행 앞차 전이는 시험 차량 뒤 |
| AI 점수 끊김 폴백 (S15P21A205-102) | 판단 노드만 α 0.5 로 띄우고 가짜 `/ai/anomaly`(트랙 999 · 5 Hz)를 6 s 보낸 뒤 멈춤 — `AI 점수 들어옴 — α 0.5` → 멈춘 뒤 1 s 에 `AI 점수 1 s 넘게 끊김 — α 1.0 으로 폴백` · `/decision/event` 발행자 1 · 맵 원점 37.229324, 126.773298 · 트레이스백 0 (2026-09-15). 첫 판은 한 줄에서 info · warn 을 번갈아 불러 rclpy ValueError 로 노드가 죽었다 — 줄을 나눠 고침 |
| 기동 · 경로 | K-City 현재 위치에서 코스 생성 — 순환 78링크 · 3893 m (제어 노드 회귀 코스와 같음) |
| 발행 주기 | `/decision/state` 10.00 Hz(101건) · `/decision/target` 10.00 Hz(100건) — 10 초 측정, 최대 간격 113 ms (2026-09-13) |
| 종료 | Ctrl+C 에 트레이스백 없이 끝남 |
| K-City 1바퀴 동안 PATROL 유지 | 확인 — 첫 바퀴 624 s 동안 state 6244건 · mode 6244건 전부 0, 둘 다 10.00 Hz · 최대 간격 133 ms. 제어 상태 줄 587/587 `판단 PATROL` (2026-09-13) |
| 강제 ABORT → 정지 (과속) | 확인 — `abort.speed_mps:=8.0` 으로 다시 띄워 `과속 8.01 m/s > 8.00 m/s` 로 state 6 · 0.13 s 뒤 제동 · 8.10 m/s 에서 1.18 s 뒤 정지(참값) · 뒤이은 state 80건 전부 6 |
| 강제 ABORT → 정지 (경로 이탈) | 확인 — `abort.path_offset_m:=0.25` 로 다시 띄워 출발 직후 `경로 이탈 0.27 m > 0.25 m` 로 state 6 · 0.14 s 뒤 제동 · 0.79 m/s 에서 0.43 s 뒤 정지 · 뒤이은 state 107건 전부 6 |
| 판단 노드 종료 → 제어 노드 제동 | 확인 — 8.81 m/s 주행 중 SIGKILL, 0.97 s 뒤 제동 명령 · 2.11 s 뒤 정지(참값). 같은 `start_link` 로 다시 띄우자 PATROL 로 돌아가 주행 재개 |
| 경로 복귀 — 경로 이탈 (S15P21A205-99) | 확인 — 코스 출발점 왼쪽 3 m 에 배치 · `abort.path_offset_m:=2.0` → `경로 이탈 2.95 m > 2.00 m` ABORT → 선 채로 3.1 s 뒤 RETURN → 3 m/s 이하로 붙어 20.1 s 뒤 합류(그중 약 10 s 는 시험 순서상 제어 노드 기동 대기) · 합류 뒤 60 s 참값 횡오차 최대 0.191 · 평균 0.098 m, 0.5 m 초과 0 (2026-09-14) |
| 경로 복귀 — geofence 모의 (S15P21A205-99) | 확인 — 같은 배치 · `abort.geofence_m:=2.5` → `geofence 이탈 3.0 m > 2.5 m` ABORT → 3.1 s 뒤 RETURN → 20.3 s 뒤 합류 · 합류 뒤 60 s 최대 0.160 · 평균 0.099 m (2026-09-14) |

## 남은 작업

| 항목 | 명세 |
|---|---|
| 추적 시작 트리거 확정 | 백엔드가 정해지면 `tracking.start` · `start_command` 만 바꾼다 — S15P21A205-103 결정 |
| 관제 연동 노드(comm) · 명령 결과 보고 | 명세 09 §3.9 — 시뮬 C |
| 이상주행 앞차 위험도 · 전이 실측 | 시험 차량(S15P21A205-70) 뒤 — 지금은 가짜 트랙 단위 테스트 |
