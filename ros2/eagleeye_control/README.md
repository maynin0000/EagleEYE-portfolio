# eagleeye_control — 순찰차 제어

인지 결과(`/perception/*`)와 HD맵(MGeo)으로 경로를 만들어 차를 주행시킨다. 주행 명령은 `/control/cmd` 로 내고, 시뮬레이터 전송은 [`eagleeye_morai_io`](../eagleeye_morai_io/README.md) 가 한다 — 이 패키지는 MORAI 를 모른다.
센서 수신·측위·인지는 보지 않는다 — [`eagleeye_perception`](../eagleeye_perception/) 몫이다.
Story `S15P21A205-50`(Epic `S15P21A205-48`) · 실행 머신 PC-B.

## 노드·토픽

노드는 `control_node` 하나다. 이름·타입이 글자 그대로 맞아야 하고, 어긋나면 증상은 "데이터 0건" 뿐이다.

| 방향 | 토픽 | 타입 | 상대 | QoS |
|---|---|---|---|---|
| 구독 | `/perception/pose` | `nav_msgs/Odometry` | perception_node | SensorData (BEST_EFFORT) |
| 구독 | `/perception/tracks` | `eagleeye_msgs/TrackedObjectArray` | perception_node | SensorData (BEST_EFFORT) |
| 구독 | `/decision/target` | `eagleeye_msgs/FollowTarget` | decision_node (주행 여부) | RELIABLE · VOLATILE · 1 |
| 구독 | `/decision/state` | `eagleeye_msgs/PatrolState` | decision_node (로그용) | RELIABLE · TRANSIENT_LOCAL · 10 |
| 구독 | `/decision/route` | `std_msgs/String` (JSON) | decision_node (따라갈 경로 · 링크 목록) | RELIABLE · TRANSIENT_LOCAL · 1 |
| 발행 | `/control/cmd` | `eagleeye_msgs/ControlCmd` | morai_io_node (30 Hz) | RELIABLE · VOLATILE · 1 |
| 구독 (`use_gt`) | `/ground_truth/ego` · `/ground_truth/objects` | `nav_msgs/Odometry` · `eagleeye_msgs/TrackedObjectArray` | morai_io_node (참값) | SensorData (BEST_EFFORT) |
| 구독 (`traffic_light.enabled`) | `/ground_truth/traffic_lights` | `eagleeye_msgs/TrafficLightArray` | morai_io_node (시뮬 신호 상태) | SensorData (BEST_EFFORT) |

- QoS — 인지는 발행 쪽이 BEST_EFFORT 라 RELIABLE 로 구독하면 매칭이 안 된다. `/control/cmd` 는 ICD §(4) 제어 지령 프로파일이라 지난 명령이 늦게 뜬 morai_io_node 에 배달되지 않는다.
- `/perception/pose` 에서 읽는 것 — `pose.pose.position`(x, y) · `pose.pose.orientation`(yaw) · `twist.twist.linear.x`(m/s). frame `map`/`base_link`. 필드 정의는 [`eagleeye_perception`](../eagleeye_perception/README.md) 가 주인이다.
- 참값 — 기본으로 구독하지 않는다(`use_gt: false`, 명세 07). 켜면 인지가 2 초 넘게 없을 때(`PERCEPTION_STALE_SEC`) 참값으로 물러서고 상태 줄에 측위 오차를 찍는다. 인지가 살아 있으면 객체 목록이 비어도 참값으로 메우지 않는다. 판단 노드는 인지 pose 만 보므로, 인지가 1 초 넘게 끊기면 판단이 HOLD 를 내고 이 노드는 참값이 있어도 제동한다.
- 신호 상태 — 운영 경로에서 구독하는 유일한 참값이다. 카메라 신호 인지가 없어 시뮬레이터 신호 상태를 쓴다(S15P21A205-100). 카메라 인지가 신호를 내면 `traffic_light.topic` 을 `/perception/traffic_lights` 로 바꾼다.
- 끝날 때 — 제동 한 번만 낸다. 기어 P · 제어권 반납은 morai_io_node 몫이고, 이 노드가 죽으면 morai_io_node 가 `/control/cmd` 끊김(0.5 s)으로 제동한다.

## 실행

브리지가 9090 을 열고 MORAI 가 붙어야 센서가 흐르고, 그 다음에야 인지가 볼 것이 생긴다. 제어 노드는 9090 을 열지 않는다(센서 소켓은 브리지 몫). morai_io_node 가 없으면 명령만 내고 차는 움직이지 않으며, 판단 노드가 없으면 제동한 채 서 있다.

```bash
# 1) 브리지·인지 — 띄운 뒤 MORAI Sensor Settings 에서 센서 5개를 Disconnect → Connect
bash ../eagleeye_perception/scripts/perception.sh
# 2) MORAI 경계 — 제어권 인수(AUTO · 기어 D). 차를 옮길 거면 그 전에 place_on_route.py --go
bash ../eagleeye_morai_io/scripts/morai_io.sh
# 3) 판단 — 순찰 경로 인자(map_name · start_link)는 4) 와 같게 준다
bash ../eagleeye_decision/scripts/decision.sh -p map_name:=R_KR_PG_K-City
# 4) 제어 — 판단 노드가 PATROL 을 내기 전까지 제동한 채 서 있다. 앞의 노드는 건드리지 않는다
bash scripts/control.sh -p map_name:=R_KR_PG_K-City
ros2 launch eagleeye_control control.launch.py map_name:=R_KR_PG_K-City   # 파라미터 파일째로. 이 패키지만 띄운다
```

## 구조

```
MORAI ─rosbridge:9090→ sensor_bridge ─/eagleeye/*→ perception_node ─/perception/pose·tracks┐
       [eagleeye_perception]                        [eagleeye_msgs 타입]                    ▼
perception_node ─/perception/pose→ decision_node ─/decision/target·state───────────→ control_node
                                   [eagleeye_decision]                                      │
MORAI ←gRPC :7789 (80 Hz)─ morai_io_node ←──────────────/control/cmd (30 Hz)────────────────┘
                           [eagleeye_morai_io]
```

| 파일·폴더 | 내용 |
|---|---|
| `control_node.py` | ROS 2 배선 · 경로 · 판단 지령 게이트 · 제어 루프 · `/control/cmd` 발행 |
| `decision_gate.py` | 판단 지령 게이트 — mode 가 PATROL · RETURN · FOLLOW 이고 최신일 때만 주행 · FOLLOW 대상 번호 · 차간거리 · 속도. ROS 없이 돈다 |
| `driving/signal_gate.py` | 신호 교차로 정지 판정 — 정지선 앞 정지 · 출발 · 입력 끊김 · 황색 딜레마 · 비보호 우회전 일시정지 → 목표 속도 상한. ROS 없이 돈다 |
| `driving/aggressiveness.py` | 주행 공격성 1~5 기준치 표 — 추월 · 회피 · 차선 변경 · 추종. ROS 없이 돈다 |
| `driving/lane_change.py` | 차선 변경 기동 — 요청 → 방향지시등 · 옆 차로 확인 → 옮김 → 옆 차로 유지 → 복귀 · 되돌림 · 구간 끝 강제 복귀 · SAFE-06. ROS 없이 돈다 |
| `driving/lane_occupancy.py` | 옆 차로 점유 판정 — 인지 트랙으로 앞 빈 거리 · 옆 · 뒤차 TTC. 추월 · 회피도 쓴다. ROS 없이 돈다 |
| `driving/lane_shift.py` · `driving/path_frame.py` | 옮기는 모양(코사인 램프 · 옮기는 길이) · 경로 좌표(맵 점 → 경로 앞뒤 · 옆 거리, 옆으로 민 점) |
| `driving/overtake.py` | 느린 앞차 추월 판정 — 앞차 찾기 · 단계 속도차 · 지속 시간 · 시작 조건(정지선 · 교차로 · SAFE-03 · 추월 거리) · 앞지른 뒤 복귀 요청. ROS 없이 돈다 |
| `driving/avoidance.py` | 정지 장애물 회피 판정 — 막힘 · 차로 안 비껴가기(옆 거리 · 속도 상한) · 차선 변경 요청 · 서서 기다리기. ROS 없이 돈다 |
| `driving/follow.py` | 대상 차량 추종(FOLLOW) 갭 제어 — 목표 차간거리 · 목표 속도 상한 · SAFE-02 위반 시간 · SAFE-03 · 대상 소실. ROS 없이 돈다 |
| `driving/driver.py` · `driving/pid.py` | AD 모듈 조립(Pure Pursuit · PID · ACC) · 경로 위 최근접점 · 속도 프로파일 |
| `vendor/` · `config/` · `launch/` | MORAI AD 모듈(원본) · 파라미터·DDS · 단독 launch |
| [`eagleeye_common`](../eagleeye_common/README.md) | 순찰 경로(`route.plan_route` — 판단 노드 · 기록기 공용) · 방향지시 구간(`turn_signal`) · 차선 변경 구간(`lane_spans`) · `Odometry` → 평면 pose(`odometry`) · ParticipantIndex 번호표(`dds_env`). 예전엔 이 패키지 안에 있었다(S15P21A205-112) |

### 경로 생성과 판단 지령

| 항목 | 동작 |
|---|---|
| 시작 링크 | `start_link` 파라미터 → 비우면 첫 pose 에서 진행 방향이 맞는 링크(`pick_start_link`). 없으면 경로를 만들지 않고 다음 pose 를 기다린다 |
| 코스 | 시작 링크로 돌아오는 순환 중 가장 긴 것(`LinkMap.find_loop`, DFS · 링크 4~80개). 고정 CSV 를 쓰면 차량 위치·방향이 경로와 어긋나 Pure Pursuit 조향이 처음부터 ±1 로 포화된다 |
| 경로 규칙을 바꿀 때 | `route.plan_route` 한 곳만 고친다 — 제어 · 판단 · 기록기가 같은 함수로 경로를 만든다 |
| 판단 노드가 준 경로 | `/decision/route` 로 **MGeo 링크 번호 목록(chain)** 이 오면 그 목록으로 경로를 다시 만든다(`route.build_chain`) — 주행기 · 정지선 · 방향지시등 · 차선 변경 구간 · 회피를 전부 새로 만든다. 받은 뒤로는 스스로 코스를 만들지 않는다. 좌표가 아니라 링크 목록이라야 양쪽이 같은 경로를 보고, 이쪽에서 부가 정보를 다시 만들 수 있다 (S15P21A205-163) |
| 추적 경로 | 대상이 코스를 벗어나면 판단 노드가 대상 링크까지 길을 내 보낸다. 추적이 끝나면 코스 chain 이 다시 온다 ([`eagleeye_decision`](../eagleeye_decision/README.md) 「추적 경로」) |
| 맵 데이터 | 리포의 `morai/MGeoData/`(7개 맵 · git 추적). 찾는 순서 `mgeo_dir` 파라미터 → `EAGLEEYE_MGEO_DIR` → 조상 디렉터리의 `data/MgeoData`(로컬 · `.gitignore`) → `morai/MGeoData` ([`eagleeye_common`](../eagleeye_common/README.md)) |
| ABORT · RETURN | 판단 노드가 판정한다 — geofence 500 m · 경로 이탈 6.0 m · 과속 30.0 m/s, 선 채로 3 s 뒤 RETURN ([`eagleeye_decision`](../eagleeye_decision/README.md)) |
| 판단 지령 게이트 | `/decision/target` 의 mode 가 PATROL · RETURN · FOLLOW 이고 `decision.timeout_sec`(1.0 s) 안에 받았을 때만 주행. RETURN 이면 `return.max_speed_mps` 3 m/s 이하 · Pure Pursuit 앞보기 하한 `return.min_lookahead_m` 8 m 로 경로에 다시 붙는다(합류 판정은 판단 노드). 지령 없음 · 끊김 · HOLD 면 제동 |
| 방향지시등 | 경로 위 거리(`path_hint` × 0.5 m)로 구간을 찾아 모든 `/control/cmd`(제동 포함)에 `turn_signal` 을 싣는다. 교차로는 MGeo `related_signal` left · right 링크, 차선 변경은 50 m 창에서 곧은 두 끝 · 방향 변화 10° 미만 · 창 안 12° 이내 · 옆 3~8 m. 판단 상태가 ABORT 면 비상. 전환은 상태 줄 스레드가 `방향지시등 소등 → 좌 — 교차로 좌회전 …` 으로 찍는다 (S15P21A205-94) |
| 신호 정지선 | 경로를 만들 때 MGeo `traffic_light_set.json` 의 차량 신호가 물린 링크의 시작점을 정지선으로 구한다(`route` `info['stop_lines']`). K-City 차량 신호 40개 모두 그 링크가 정지선 노드에서 시작한다 |
| 신호 정지 | 경로 위 거리로 앞범퍼 앞 80 m · 뒤 5 m 안의 정지선을 본다. 넘으면 안 되는 신호면 앞범퍼(pose + 3.7 m)가 정지선 1.5 m 앞에 서도록 목표 속도 상한 √(2 · 2 m/s² · (남은 거리 − 1.5 − 속도 × 0.5 s))을 건다(S15P21A205-100) |
| 넘어도 되는 신호 | 링크 진행 방향으로 정한다 — 좌회전은 좌회전 녹색(32), 비보호 좌회전은 좌회전 또는 직진 녹색, 그 밖은 직진 녹색(16). 황색이 같이 켜져도 그 방향 녹색이면 넘는다(좌회전 녹색이 끝날 때 20) |
| 끊김 · 딜레마 | 신호 상태가 1 s 넘게 없으면 넘으면 안 되는 색으로 본다. 넘어도 되던 신호가 바뀐 틱에 4 m/s² 로도 못 서면 지나간다. 넘어도 될 때 정지선에 닿으면 교차로 안에서 신호가 바뀌어도 서지 않는다 |
| 비보호 우회전 | 넘으면 안 되는 색이면 앞범퍼가 정지선 5 m 안에서 1 s 섰다가 진행한다 — 적색 신호 우회전 일시정지 |
| vendor ACC 신호 입력을 안 쓰는 이유 | 진행 신호를 16 · 48 두 값으로만 봐서 황 + 직진 녹(20)에 서고, 진행 방향 · 끊김 · 딜레마를 모른다 |
| 장애물 판정 (ACC) | 참값 객체(`use_gt`)는 vendor 거리(경로 중심선에서 차량 2.5 m · 사람 4.35 m). 인지 객체는 차체 폭 통로 `acc.sensor_corridor_m` 1.6 m(반폭 1.08 + 여유 0.5) 안의 것만 넘긴다. 클러스터 중심만 보므로 폭 넓은 물체가 걸쳐도 중심이 밖이면 놓친다 |
| 인지 객체에 2.5 m 를 쓰면 | 길가 구조물이 장애물이 된다 — K-City 838 m, 중심선 2.41 m 밖 LiDAR 객체 앞에서 목표 0 으로 섰다(시뮬 액터는 자차뿐) |
| 긴급제동(AEB) | 위 항목은 전부 **목표 속도 상한**이라 속도 PID 를 지나느라 급할 때는 늦다. AEB 는 페달을 바로 덮는다 — 제동 1.0, 조향은 유지. 충돌까지 1.2 s 아래이거나 그 거리에서 서는 데 6 m/s² 넘게 필요하면 건다. **경로가 아니라 차가 갈 길**(반폭 1.3 m)을 본다 — 끼어드는 차는 경로 위에 없다. 옆 거리는 **지금 조향으로 그린 호**를 따라 잰다. 곧게 뻗은 상자로 보면 곡선에서 길가 물체에 걸린다(2026-09-16 K-City 실측 오작동 1회). 속도를 모르는 트랙은 8 m 안일 때만 정지 물체로 보고, 자차가 1 m/s 아래면 걸지 않는다(크리핑에서 못 나간다) (S15P21A205-166) |
| 횡단보도 | 경로를 만들 때 MGeo 횡단보도 폴리곤과 경로가 만나는 구간을 구한다(`route` `info['crosswalks']`, K-City 코스 27곳). **보이는 사람이 없으면 늦추지 않는다** — 27곳을 다 줄이면 평균 속도 목표가 무너진다(S15P21A205-160). 보행자로 분류된 트랙이 횡단보도 위(변에서 1.5 m 안)면 정지선 1.5 m 앞에 서고, 둘레 6 m 안이면 30 km/h 로 묶는다. 신호 정지와 겹치면 낮은 쪽 (S15P21A205-165) |
| 차선 변경 | 경로를 만들 때 MGeo 옆 차로 · 흰색 점선 · 옆 차로 중심 2.5~4.5 m 인 구간을 구한다(`route` `info['lane_spans']`, K-City 코스 왼쪽 4곳 260 m · 오른쪽 5곳 274 m). 요청이 오면 방향지시등 → 인지 트랙으로 옆 차로 확인 → 지역 경로를 옆 차로 중심으로 민다(아래 「차선 변경」) |

## 파라미터 (`config/control.yaml`)

| 키 | 값 | 뜻 |
|---|---|---|
| `control.rate_hz` | 30.0 | 경로 추종 계산 · `/control/cmd` 발행 주기 (ICD §(3)) |
| `map_name` · `mgeo_dir` · `start_link` | — | 순찰 경로. 판단 노드 · 기록기와 같게 |
| `max_velocity_kmh` | 40.0 | 속도 상한 |
| `vehicle.wheelbase_m` · `vehicle.max_steering_deg` · `vehicle.length_m` | 2.845 · 35.58 · 4.667 | 순찰차(GV70) `GetVehicleSpec` 실측. 차종을 바꾸면 morai_io_node 기동 로그의 '차량 제원' 줄과 맞춘다 |
| `steer.lookahead_gain` · `steer.min_lookahead_m` · `steer.max_lookahead_m` | 0.65 · 4.0 · 30.0 | Pure Pursuit 앞보기 = gain × 속도(하한 · 상한 사이). 목표점은 경로점 사이에서 보간한다(`driving/pure_pursuit.py`). 하한 2 m 는 저속(3 m/s 아래)에서 사행해 4 m 로 올렸다 (S15P21A205-252) |
| `steer.hold_speed_mps` | 0.5 | 이보다 느리면 조향을 새로 내지 않고 직전 값을 든다 — 선 채로 감긴 뒤 출발하며 옆으로 튀던 것. 0 이면 끈다 |
| `use_gt` | false | 참값 구독 (위 노드·토픽) |
| `decision.timeout_sec` | 1.0 | 판단 지령 끊김 → 제동 |
| `acc.sensor_corridor_m` | 1.6 | 인지 객체를 경로 위로 볼 중심선 거리 |
| `localization.latency_sec` | 0.05 | 인지 pose 지연 보상 |
| `return.max_speed_mps` · `return.min_lookahead_m` | 3.0 · 8.0 | 경로 복귀 주행 — 목표 속도 상한 · 앞보기 하한. 앞보기가 짧으면(저속 하한 4 m) 최대 조향으로 꺾어 들어가 넘어선다 |
| `traffic_light.enabled` · `traffic_light.topic` | true · `/ground_truth/traffic_lights` | 신호 정지 · 신호 상태 토픽 |
| `traffic_light.horizon_m` · `stale_sec` | 80.0 · 1.0 | 볼 정지선 거리 · 신호 끊김 판정 |
| `traffic_light.decel` · `lead_sec` · `hard_decel` | 2.0 · 0.5 · 4.0 | 정지 감속도 · 상한 앞당김 · 딜레마 감속도 |
| `traffic_light.margin_m` · `front_m` · `pass_m` | 1.5 · 3.7 · 5.0 | 정지선 앞 여유 · pose → 앞범퍼 · 지난 정지선을 볼 거리 |
| `traffic_light.stop_speed_mps` · `stop_zone_m` · `hold_sec` | 0.3 · 5.0 · 1.0 | 선 것 판정 · 비보호 우회전 일시정지 구역 · 시간 |
| `driving.aggressiveness` | 3 | 주행 공격성 1(매우 보수) ~ 5(매우 공격) — 주행 중 `ros2 param set` 으로 바꾼다. 기준치는 아래 「주행 공격성」 |
| `lane_change.enabled` · `request_topic` · `velocity_known_sec` | true · `/control/lane_change_request` · 0.5 | 차선 변경 · 시험용 요청 토픽 · 트랙 속도를 믿기까지 번호 나이 (s) |
| `lane_change.approach_m` · `lead_m` · `lead_sec` | 150.0 · 30.0 · 5.0 | 요청 때 기다릴 앞 구간 거리 · 방향지시등 거리 · 또는 시간 |
| `lane_change.keep_min_m` · `end_margin_m` · `signal_timeout_sec` · `stop_decel` | 10.0 · 2.0 · 20.0 · 2.0 | 옆 차로 최소 머묾 · 구간 끝 여유 · 기다림 한도 · 강제 복귀가 막혀 설 때 감속도 |
| `lane_change.occupancy.band_m` · `side_margin_m` · `rear_range_m` · `unknown_rear_m` | 1.6 · 3.0 · 40.0 · 20.0 | 목표 차로 폭 · 옆 여유 · 뒤로 볼 거리 · 속도 모르는 뒤 물체 거리 |
| `overtake.enabled` · `look_ahead_m` · `band_m` | true · 60.0 · 1.6 | 추월(차선 변경이 켜져 있어야 돈다) · 앞차를 찾는 거리 · 같은 차로 폭 |
| `overtake.no_start_m` · `lead_length_m` · `return_gap_m` · `lost_sec` · `min_closing_mps` | 80.0 · 4.7 · 8.0 · 2.0 · 1.0 | 정지선 · 교차로 앞 시작 금지 거리 · 앞차 길이 · 복귀 간격 · 앞차 소실 · 추월 거리용 속도차 하한 |
| `avoidance.enabled` · `look_ahead_m` · `lane_half_width_m` · `obstacle_half_width_m` · `ego_half_width_m` | true · 40.0 · 1.75 · 0.9 · 0.95 | 회피(차선 변경이 켜져 있어야 돈다) · 볼 거리 · 차로 반폭 · 물체 반폭 · 자차 반폭 |
| `avoidance.still_move_m` · `still_sec` · `queue_zone_m` · `approach_m` · `pass_m` · `min_nudge_m` · `retry_sec` · `lost_sec` | 2.0 · 3.0 · 30.0 · 3.0 · 3.0 · 6.0 · 3.0 · 1.5 | 선 것(**이동량**으로 가른다 — 세워 둔 차도 인지 속도가 중앙 0.72 m/s 로 흔들려 속도 문턱으로는 못 가른다, 2026-09-22 실측) · 막힘 시간 · 신호 대기 줄 · 다 옮길 자리 · 되돌릴 간격 · 옮기는 길이 하한 · 다시 볼 간격 · 놓침 |
| `follow.min_gap_m` · `speed_margin_mps` · `gap_gain` | 28.0 · 1.0 · 0.3 | 목표 차간거리 하한 · 앞차보다 빨리 붙는 한도 · 갭 오차 1 m 당 속도 (목표 차두시간은 공격성 단계) |
| `follow.safe_gap_m` · `safe_thw_sec` · `safe_decel_mps` · `stop_gap_m` · `lost_sec` · `ego_front_m` | 25.0 · 1.5 · 2.0 · 8.0 · 0.5 · 3.7 | SAFE-02 경계 · 위반 동안 감속 · SAFE-03 목표 0 거리 · 대상 소실 · 앞범퍼 |

전송 경로(`control.transport` · `control.grpc_hz`)와 `vehicle_id` 는 [`eagleeye_morai_io`](../eagleeye_morai_io/README.md) 파라미터다.

### 주행 공격성 (S15P21A205-128)

`driving.aggressiveness` 로 고른다. 1 · 3 · 5 는 기준치 표(`driving/aggressiveness.py` `ANCHORS`)이고 2 · 4 는 양옆 단계의 가운데 값이다. 숫자는 초안이라 실측으로 고친다.

| 기준 | 1 매우 보수 | 2 보수 | 3 보통 | 4 공격 | 5 매우 공격 | 쓰는 곳 |
|---|---|---|---|---|---|---|
| 추월 시작 속도차 (m/s) · 지속 (s) | 5.0 · 8 | 4.0 · 6 | 3.0 · 4 | 2.25 · 3 | 1.5 · 2 | 추월 (130) |
| 옆 차로 앞 빈 거리 (m) | 50 | 40 | 30 | 25 | 20 | 차선 변경 (129) |
| 옆 차로 뒤차 TTC (s) | 6.0 | 5.0 | 4.0 | 3.25 | 2.5 | 차선 변경 (129) |
| 차선 변경 시간 (s) · 최대 횡가속 (m/s²) | 5.0 · 1.0 | 4.5 · 1.5 | 4.0 · 2.0 | 3.5 · 2.5 | 3.0 · 3.0 | 차선 변경 (129) |
| 회피 측면 여유 (m) | 1.5 | 1.25 | 1.0 | 0.8 | 0.6 | 회피 (131) |

추종 차간은 이 표에 없다 — 2026-09-22 부터 판단 상태가 정한다(아래 「모드별 차간」).

| 항목 | 내용 |
|---|---|
| **추적 중에는 가장 공격적으로** | `driving.tracking_level`(기본 5). 판단 상태가 TRACKING · HANDOVER 인 동안만 이 단계를 쓰고 벗어나면 `driving.aggressiveness` 로 돌아온다 — 관찰 · 보고는 순찰 쪽이다(2026-09-22). **설정 단계보다 낮추지는 않는다** · 0 이면 끈다 (S15P21A205-204) |
| 왜 올리나 | 1 단계로 쫓으면 대상이 차로를 바꿀 때 옆 차로 앞 50 m · 뒤차 TTC 6 s 를 요구해 **SAFE-06 의 1 회 기회를 못 쓰고**, 추월도 속도차 5 m/s 가 8 s 이어져야 시작한다 |
| 주행 중 바꾸기 | `ros2 param set /control_node driving.aggressiveness 5` — 범위 밖 · 정수 아닌 값은 거부한다. 바뀌면 `주행 공격성 3 → 5(매우 공격) — …` 한 줄 · 상태 줄 끝 `공격성 5` |
| 안전 하한 | 모든 단계 도로 제한속도(SAFE-01) · SAFE-02 는 모드가 정한다(순찰 8 m · 0.8 s, 추적 2 m · 0.2 s) · OBSERVE 이상에서 대상 추월 금지(SAFE-03) · 차로 변경 1회(SAFE-06) |
| 관제에서 바꾸기 | `/comm/command` → 판단 노드 → 이 파라미터 (S15P21A205-103) |

### 차선 변경 (S15P21A205-129)

시험: `ros2 topic pub --once /control/lane_change_request std_msgs/String "data: left"` (`right` · `return` · `cancel`). 추월 · 회피(130 · 131)는 노드 안에서 같은 기동을 부른다.

| 상태 | 하는 일 | 다음 |
|---|---|---|
| 지시등 · 옆 차로 확인 | 구간 시작 30 m 앞부터 방향지시등. 구간 안에서 30 m(서 있거나 6 m/s 아래면 5 s) 켠 뒤 옆 차로가 비기를 기다린다 | 비었다 → 옮김 · 구간 모자람 · 20 s 기다림 · 취소 → 경로 차로 |
| 옮기는 중 | 코사인 램프로 옆 차로 중심까지. 길이 = 속도 × 단계 차선 변경 시간을 단계 최대 횡가속(L ≥ π v √(Δd/2a)) · 하한 12 m 로 늘림 | 다 옮김 → 옆 차로 · 절반 전에 목표 차로 점유 → 되돌림 |
| 옆 차로 | 옆 차로 중심(웨이포인트마다 잰 거리)을 따라간다 | 복귀 요청 · 구간 끝이 다가옴 → 복귀 확인 |
| 복귀 지시등 · 경로 차로 확인 | 경로 쪽 방향지시등 · 경로 차로가 비기를 기다린다. 구간 끝 강제 복귀가 막히면 구간 끝 14 m 앞에 서도록 속도를 묶는다. **설 자리가 이미 지났으면 묶기를 푼다** — 상한 0 을 유지하면 차가 서고, 서면 경로 위 거리가 안 늘어 램프가 영영 안 끝나는 교착이 된다(2026-09-24 실측 — 56 초 넘게 멈춰 있었다) | 비었다 → 복귀 |
| 복귀 중 | 경로 차로로 옮긴다 | 다 옮김 → 경로 차로 · 절반 전에 경로 차로 점유 → 옆 차로로 되돌림 |

| 항목 | 내용 |
|---|---|
| 넘는 차선 | MGeo `can_move_*_lane` · `*_lane_change_dst_link_idx` 와 경계(`lane_boundary_set`) 흰색 점선이 둘 다 맞을 때만. 실선 · 황색 · 청색 · 복선은 넘지 않는다 |
| 옆 차로 중심 | 옆 차로 링크가 갈라지거나 합쳐져 한 링크 안에서도 0~4.3 m 로 흔들린다 — 웨이포인트마다 수직 거리를 재 2.5~4.5 m 인 곳만 구간으로 쓴다. 상한은 판단 경로 이탈 ABORT 6 m 여유 |
| 점유 판정 | 인지 트랙만(`/perception/tracks`). 목표 차로 중심 ± 1.6 m 안에서 앞 빈 거리(단계) · 앞뒤 범퍼 3 m 안 옆 · 뒤차 TTC(단계, 뒤 40 m 까지). 번호 나이 0.5 s 미만(속도 모름)은 뒤 20 m 안이면 막힘 |
| 조향 · 장애물 | 지역 경로를 옆으로 밀어 넘긴다(`Driver.execute` `lateral_offset`) — Pure Pursuit 와 센서 객체 통로가 모두 민 경로를 본다 |
| 방향지시등 | 판단 ABORT 비상등 > 차선 변경 방향 > 경로 구간(교차로 · 경로 모양 차선 변경) |
| 그만두는 경우 | 판단 ABORT · 경로 복귀(RETURN) · 인지 트랙 끊김(참값 폴백)이면 바로 경로 차로로 — 합류는 판단 RETURN 몫 |
| SAFE-06 | **관찰(OBSERVE · REPORT)에서** 시작한 차로 변경(가기 · 복귀)을 세고 1회 넘는 요청은 거절. 구간 끝 강제 복귀는 예외. **추적(TRACKING · HANDOVER)에서는 세지 않는다**(`LANE_LIMIT_STATES`) — 달아나는 대상을 따라가야 한다. 추월이 「대상은 추월하지 않는다」를 판정하는 `OBSERVE_STATES` 는 추적을 포함한 채 그대로다 |
| 로그 | `차선 변경 요청 left — 구간 35~143 m` · `차선 변경 왼쪽 차로로 옮긴다 — 28 m` · `차선 변경 막힘 — 뒤 lidar#12 18.0 m · TTC 3.0 s` · 상태 줄 `차선 옆 차로 +3.4 m` |

### 추월 (S15P21A205-130)

| 항목 | 내용 |
|---|---|
| 앞차 | 경로 차로(차로 중심 ± 1.6 m) 앞 60 m 안 가장 가까운 인지 트랙 — 번호 나이 0.5 s 넘어 속도를 믿는 것만. 속도는 경로 방향 성분 |
| 시작 | 목표 속도(주행기 ACC 전 속도) − 앞차 속도 ≥ 단계 속도차가 단계 지속 시간 이어지면 차선 변경에 `left` 요청 — 앞차의 왼쪽으로만(도로교통법) |
| 시작 안 함 | OBSERVE 이상에서 앞차가 `FollowTarget.target_id`(SAFE-03) · 앞 80 m 안 신호 정지선 · 교차로 회전 링크 · 급곡선(20 m 안에서 20° 넘게 꺾임) · 왼쪽 구간 없음 · 추월 거리 부족 — `추월 보류 — …` 한 줄 |
| 추월 거리 | 2 × (방향지시등 + 옮기는 길이) + 목표 속도 × (간격 + 두 차 길이 + 8 m) / 속도차 + 2 m. K-City 코스 왼쪽 구간은 가장 길어야 108 m 라 25 km/h 에서 느린 앞차 추월은 대개 보류된다 |
| 앞지르기 · 복귀 | 옆 차로에서 앞차가 자차 뒤로 차 길이 + 8 m 멀어지면 `return` — 경로 차로 확인 · 구간 끝 강제 복귀는 차선 변경 기동이 한다 |
| 그만두기 | 옮기기 전 앞차가 빨라지거나(속도차 절반 아래) 2 s 안 보이면 `cancel` · 옆 차로에서 앞차를 2 s 놓치거나 앞차가 빨라지면 `return` |
| 로그 · 상태 줄 | `추월 앞차 #12 3.0 m/s (목표 6.9) — 왼쪽으로 추월 요청` · `추월 보류 — 추월 거리 부족 — 필요 183 m > 구간 108 m` · 상태 줄 `앞지르는 중` |

### 회피 (S15P21A205-131)

| 항목 | 내용 |
|---|---|
| 막힘 | 중심이 경로 차로 안(반폭 1.75 m)인 앞 40 m 안 트랙이 0.5 m/s 아래로 3 s 서 있음 — 차로 밖 연석 · 가드레일 · 가로수는 뺀다 |
| 피하지 않는 것 | 신호 정지선 앞 30 m 안(신호 대기 줄 — 신호 색은 보지 않는다) · 보행자 분류(카메라 인지가 붙은 뒤) · 이미 비껴 서 있어 그대로 지나갈 수 있는 물체 |
| 차로 안 비껴가기 | 물체 반폭 0.9 + 단계 측면 여유 + 자차 반폭 0.95 m 만큼 반대쪽으로 옮겨도 차로 안이면 — 코사인 램프를 물체 3 m 앞에서 끝내고(하한 6 m) 그 길이에서 단계 최대 횡가속 안 속도로 묶는다. 지나거나 1.5 s 놓치면 가운데로 |
| 차선 변경 | 차로 안에서 안 되면 `left`(없으면 `right`) 요청 · 옆 차로에서 지나면 `return` 한 번. 옮기기 전에 못 했으면 3 s 서서 기다렸다 다시 본다 |
| 서기 | 비껴갈 곳이 없으면 ACC 가 물체 앞에 서고 3 s 마다 다시 본다 |
| 추월과 나눔 | 선 물체는 회피가 맡는다 — 회피가 움직이는 동안 추월을 보지 않고, 0.5 m/s 아래 앞차는 추월 앞차에서 뺀다. 차로 안 옆 거리는 차선 변경 옆 거리에 더한다 |
| 한계 | 인지 트랙에 크기가 없어 물체 반폭은 승용차로 둔다 · 진행 신호인데 안 움직이는 신호 대기 줄의 고장차는 뒤에 서 있게 된다 |
| 로그 · 상태 줄 | `회피 #7 18 m 앞 정지 — 차로 안에서 -0.45 m 비껴간다(20 m)` · `회피 물체를 지났다 — 차로 가운데로 돌아간다` · 상태 줄 `차로 안 비껴가기` |

### 대상 차량 추종 (S15P21A205-98)

| 항목 | 내용 |
|---|---|
| 들어가는 조건 | 판단 지령 `FollowTarget.mode` FOLLOW · `target_id`. 판단 노드가 FOLLOW 를 내는 것은 OBSERVE · REPORT(S15P21A205-102) 뒤 — 그 전에는 시험용 지령 |
| 대상 | 인지 트랙을 번호로 찾아 경로 좌표로 옮긴다 — 갭은 경로를 따라 잰 앞 거리 − 앞범퍼 3.7 m, 속도는 경로 방향 성분 |
| 목표 차간거리 | **모드가 정한다**(아래 「모드별 차간」). max(모드 하한, 모드 THW × 자차 속도, 판단 `desired_gap`) |
| 목표 속도 상한 | min(앞차 속도 + 여유, 앞차 속도 + 0.3 × (갭 − 목표 차간거리), 판단 `desired_speed`) — 도로 제한속도 · 곡선 · 신호 정지와 겹치면 낮은 쪽 |
| 여유 속도 | 관찰 · 보고는 +1 m/s(뒤에서 천천히 붙는다), **추적은 +8 m/s**(`follow.chase_margin_mps`, S15P21A205-164). +1 로는 벌어진 50 m 를 좁히는 데 50 s 가 걸려 달아나는 차를 못 따라붙고, +4 도 100 m 에 25 s 넘게 걸렸다(2026-09-22 KIAPI 실측). 목표 갭 부근에서는 갭 오차 항이 그대로 깎으므로 붙는 구간은 부드럽다 |
| 갭 유지 | 목표 ± 2 m(`gap_band_m`) 안에서는 갭을 맞추려 들지 않고 앞차 속도만 따라간다. 벗어나 좁히던 중에는 목표 ± 0.5 m(`gap_settle_m`)에 들어야 손을 뗀다 — 톱니 방지 |
| SAFE-02 | 순찰은 갭 < 8 m 또는 THW < 0.8 s, 추적은 < 2 m 또는 < 0.2 s 면 상한 ≤ 앞차 속도 − 2 m/s. 위반이 이어진 시간을 상태 줄에 찍는다 — 3 s ABORT 는 판단 노드 몫 |
| SAFE-03 | 대상이 자차 앞에 없거나(갭 ≤ 0) 모드 정지 갭(순찰 4 m · 추적 2 m) 안으로 붙으면 목표 0. 추월은 FOLLOW 동안 아예 보지 않고, 본다 해도 대상 번호는 거른다(`driving/overtake.py`). **대상을 지나쳤을 때도 여기서 받는다** — 경로 투영 뒤 창이 60 m 라 뒤로 간 대상이 갭 음수로 잡힌다(10 m 였을 때는 '소실' 로 잡혀 5 s 뒤 SAFE-05 ABORT 가 났다). 음수 갭은 SAFE-02 위반으로 세지 않는다 |
| 대상 소실 | **마지막 상한을 그대로 들고 달리며 다시 찾는다** — 서지도, 순찰 최고 속도로 튀어 나가지도 않는다(2026-09-22). 제동해 세우면 앞차가 달아나 다시 잡을 길이 없어지고(실측: 소실 → 정지 → SAFE-05 ABORT → 복귀를 되풀이), 상한을 통째로 놓으면 22.2 m/s 로 가속해 **대상을 지나쳐 버린다**(실측: 대상이 31 m 뒤로 갔고 뒤는 인지가 못 봐 그대로 소실). 5 s ABORT(SAFE-05)는 판단 노드 몫이고, 그때 비로소 선다. 소실 동안 상태 줄에 `대상 #N 소실` 을 찍는다. `lost_sec` 이 0.5 s 면 두세 프레임 놓칠 때마다 상한이 튀어 톱니가 났다 |
| 횡방향 | 순찰 경로 그대로 — FOLLOW 동안 추월 · 회피를 새로 시작하지 않고, 진행 중인 차선 변경만 마무리한다 |
| 상태 줄 | `추종 #7 갭  31.2/15.0 m THW 3.9 s 앞차 8.00 m/s` · 위반이면 `SAFE-02 위반 1.2 s` |

#### 모드별 차간 (2026-09-22 결정)

차간을 정하는 것은 **판단 상태**다. 공격성 단계는 추월 · 차선 변경 · 회피 여유만 정한다
(`ManeuverProfile.follow_thw_sec` 는 이날부터 쓰이지 않는다).

| | 순찰 — PATROL · OBSERVE · REPORT · RETURN | 추적 — TRACKING · HANDOVER |
|---|---|---|
| 왜 이 값인가 | 앞차가 LiDAR 시야를 가리면 이상 차량을 못 찾는다 | 대상을 놓치지 않는 것이 먼저다. AI 점수가 매겨진 뒤라 이미 대상이 정해져 있다 |
| 목표 차간 하한 | 15 m (`follow.min_gap_m`) | 5 m (`chase_min_gap_m`) — 3~7 m 를 오간다 |
| 목표 차두시간 | 1.2 s (`thw_sec`) — 70 km/h 면 23 m | 0.45 s (`chase_thw_sec`) — 40 km/h 에서 5 m |
| SAFE-02 문턱 | 8 m · 0.8 s | 2 m · 0.2 s |
| 정지 갭 | 4 m (`stop_gap_m`) | 2 m (`chase_stop_gap_m`) |
| 접근 여유 속도 | +1 m/s | +8 m/s |
| 벤더 ACC 차두시간 | 0.8 s (`acc.time_gap_sec`) | 0.45 s (`acc.chase_time_gap_sec`) |
| 벤더 ACC 대상 | 대상도 본다 | **대상을 뺀다** — 아래 |
| 공격성 단계 | `driving.aggressiveness`(3) | `driving.tracking_level`(5), 설정 단계보다 낮추지는 않는다 |

명세 SAFE-02 는 25 m · THW 1.5 s 인데 위 값은 전부 그 아래다 — 추적 5 m 를 사용자가 정했고
(2026-09-22), 순찰도 그에 맞춰 눈금을 내렸다. 최후 방어선은 AEB(TTC 1.2 s)다.

벤더 ACC 차두시간이 순찰 THW(1.2 s)보다 짧은 것은 벤더 안전거리가 `자차 속도 × time_gap + 5 m` 라서다.
같은 1.2 를 주면 +5 m 때문에 5 m/s 를 넘는 모든 속도에서 ACC 가 추종보다 먼저 걸려, 위 표의 15 m 규칙과
부드러운 갭 제어가 한 번도 작동하지 않는다. 0.8 이면 12.5 m/s 부근 1 m 를 빼고 늘 추종이 잡는다.

**추적 중에는 대상을 벤더 ACC 목록에서 뺀다**(`control_node._acc_tick`). 벤더 ACC 는 차량과
`자차 속도 × time_gap + 5 m` 를 두고 **5 m 안이면 목표 속도를 0** 으로 내린다
(`vendor/admodule/adaptive_cruise_control.py`). 추적 목표가 5 m 라 대상이 ACC 에 걸리면 목표 갭에
닿는 순간 급제동해 영영 붙지 못한다 — 대상은 추종 제어가 맡고, 나머지 물체는 추적 중에도 ACC 가 본다.

## 시뮬레이터 전송 — [`eagleeye_morai_io`](../eagleeye_morai_io/README.md)

이 노드는 `/control/cmd` 까지만 책임진다.

| 하는 일 | 주인 |
|---|---|
| 스로틀 · 브레이크 · 조향각(rad, 좌측 +) 계산 · `/control/cmd` 30 Hz | control_node |
| 경로 생성 전 · pose 나 객체 출처 없음 · 판단 지령 없음 · 끊김 · HOLD 동안 제동 명령 | control_node |
| 제어권 인수(AUTO · 기어 D · Start) · 반납(기어 P · KEYBOARD) | morai_io_node |
| gRPC `ControlVehicle` 80 Hz 송신 · ROS 2 조향 규약(정규화 · 부호) | morai_io_node |
| `/control/cmd` 0.5 s 끊김 → 제동 · NaN · inf 명령 → 제동 | morai_io_node |
| 차량 제원(`GetVehicleSpec`) | morai_io_node 가 기동 로그에 찍고, control_node 는 `vehicle.*` 파라미터로 받는다 |

gRPC 규약 · 송신 주기 실측 · MORAI Network Settings · 메시지 단위 실측은 [`eagleeye_morai_io` README](../eagleeye_morai_io/README.md) 에 있다.

### 차가 안 움직일 때

| 증상 | 볼 것 |
|---|---|
| 상태 줄에 `thr` 가 나가는데 차가 서 있음 | morai_io_node 상태 줄 `제어 명령 N Hz · gRPC 송신 N Hz` — [`eagleeye_morai_io`](../eagleeye_morai_io/README.md) 「차가 안 움직일 때」 |
| 상태 줄에 `판단 지령 없음` · `판단 HOLD` · `판단 지령 끊김` | 판단 노드(`decision.sh`)가 떴는지, 판단 로그의 HOLD 이유(경로 없음 · 인지 pose 끊김)와 ABORT 줄 |
| `자차 위치 없음` · `객체 정보 없음` | 인지(`perception.sh`) — `/perception/pose` · `/perception/tracks` 가 안 온다 |
| 상태 줄 끝에 `신호 적 1.6 m` 을 달고 섬 | 신호 교차로 정지선 앞에서 기다린다 — 로그 `신호 … 정지선 앞 정지`. 녹색이 켜지면 출발한다 |
| `신호 상태 미수신` 경고 · 신호 교차로마다 섬 | morai_io_node 상태 줄 `신호 조회 N Hz` — 0 이면 gRPC 신호 조회 실패 · `traffic_light.enabled` · MGeo 교차로 제어기 파일 |
| 경로에서 벗어난 채 출발해 스로틀에도 섬 | 이탈 4.2 m 에서 최대 조향 → 스로틀 0.86 에도 섰다(실측). 배치 후 출발 |

## WSL2 ↔ MORAI DDS (`config/cyclonedds.xml`)

DDS 설정 파일은 이 패키지에 하나만 두고 모든 패키지가 같이 쓴다. **설정 하나하나의 근거는
[센서연동-구현.md §3-2](../eagleeye_perception/센서연동-구현.md) 가 주인이다.** 여기에는 이 패키지에만 걸리는 두 가지를 적는다.

- `setup.py` 는 이 파일을 **일부러 설치하지 않는다.** `CYCLONEDDS_URI` 로 읽히고, 경로에 한글이 있으면 CycloneDDS 가 조용히 무시하므로 `~/.config/eagleeye/cyclonedds.xml` 로 복사해 쓴다.
- 파일이 박아 둔 ParticipantIndex 는 하나뿐이라 그대로 두면 노드 하나만 뜬다. 프로세스별 번호는 `dds_env.py` 가 기동 때 덮어쓴다.

## 실주행 검증 — K-City 순환 1바퀴 (S15P21A205-76)

인지 pose · tracks 만으로 달린 결과다. 참값은 `lap_recorder` 채점에만 썼다.

| 항목 | 값 |
|---|---|
| 코스 | `R_KR_PG_K-City` 순환 · 시작 링크 `A219BS010323` · 78 링크 · 3893 m |
| 완주 | 599.4 s · 3888 m · 사람 개입 없음 · ABORT 0 |
| 경로 횡오차 (참값 기준 · 첫 바퀴 11908 표본) | 평균 0.091 · 95% 0.142 · 99% 0.169 · **최대 0.275 m** (0.3 m 초과 0) |
| 제어 입력 출처 | 상태 줄 590/590 `위치 인지·객체 인지` |
| gRPC 송신 | 75~81 Hz · 실패 0 · 감시 제동 0 |
| 속도 | 평균 6.57 · 최대 9.51 m/s (제한 40 km/h) |
| 인지 측위 오차 (참값 나이 ≤ 0.05 s 표본 4106) | 평균 0.39 · 95% 1.00 m — 거의 진행 방향 지연이다. 제어는 지연 보상한 pose 를 쓴다 |

실주행에서 드러나 고친 것 (순서대로):

| 증상 | 원인 | 조치 | 커밋 |
|---|---|---|---|
| 경로 반대쪽으로 꺾음 | gRPC `steer` 에 ROS 2 규약(정규화 · 부호 반대) 값 | 주행 로직은 rad 좌측 +, 규약은 전송 경계에서 | 5c07552 |
| 배치 뒤 83 m 굴러감 | 명령이 없으면 기어 D 크리핑 | 배치 후 기어 P · 제어 공백 중 제동 | 1a641ff |
| 조향 · 가속이 지령의 20% | ControlVehicle 한 번은 잠깐만 반영 | 80 Hz 송신 펌프 | 048e564 |
| 길가 구조물 앞에서 정지 | 인지 클러스터에 vendor 차량 기준 2.5 m | 차체 폭 통로 1.6 m | f615660 |
| 급곡선 횡오차 0.64 m | 곡선 입구 과속 — 목표가 급락하고 지금 점 목표만 봄 | 감속도 2 m/s² 프로파일 · 1 s 미리보기 | f52bf74 |
| 인지 pose 지연 80 ms (측위 오차 평균 0.57 m) | 인지 파이프라인 지연 | 진행 방향 지연 보상. yaw 는 안 당긴다 — 요레이트를 넣으면 직선에서 0.70 m 벗어났다 | f2dd298 |

패키지 이름을 `eagleeye_control` 로 바꾼 뒤 같은 코스로 다시 돌린 회귀 (S15P21A205-89):

| 항목 | 76 검증 | 89 회귀 |
|---|---|---|
| 완주 | 599.4 s | 602.8 s |
| 경로 횡오차 최대 · 95% | 0.275 · 0.142 m | 0.234 · 0.136 m |
| 제어 입력 출처 | 590/590 인지 | 588/588 인지 |
| gRPC 송신 · ABORT | 75~81 Hz · 0 | 75~81 Hz · 0 |

## 판단 노드 연동 검증 — K-City (S15P21A205-90)

경로 이탈 · 과속 판정을 판단 노드로 옮기고 이 노드는 판단 지령만 따르게 바꾼 뒤 같은 코스로 돌렸다.

| 항목 | 값 |
|---|---|
| 코스 | 기록기 · 판단 · 제어 세 노드가 서 있는 차의 위치에서 같은 코스를 고름 — `A219BS010323` · 78 링크 · 3893 m |
| 첫 바퀴 | 출발부터 587.0 s · 3888 m · 사람 개입 없음 · ABORT 0 |
| 경로 횡오차 (참값 · 11724 표본) | 평균 0.095 · 95% 0.146 · 99% 0.175 · **최대 0.215 m** (0.3 m 초과 0) — 76 · 89 최대 0.275 · 0.234 m |
| 판단 지령 · 상태 (624 s) | 각 6244건 · 10.00 Hz · 최대 간격 133 ms · 전부 PATROL |
| 제어 상태 줄 | 587/587 `위치 인지·객체 인지·판단 PATROL` · gRPC 송신 77~81 Hz · 실패 0 |
| 속도 | 평균 6.67 · 최대 10.21 m/s |

| 시험 | 방법 | 결과 |
|---|---|---|
| 판단 노드 종료 | 8.81 m/s 주행 중 `decision_node` SIGKILL | 0.97 s 뒤 제동 명령(마지막 지령 뒤 1.05 s) · 2.11 s 뒤 정지. 다시 띄우자 PATROL 로 돌아가 주행 재개 |
| 강제 ABORT (과속) | `abort.speed_mps:=8.0` 으로 판단 노드 재기동 | `과속 8.01 m/s > 8.00 m/s` 로 state 6 · 0.13 s 뒤 제동 · 8.10 m/s 에서 1.18 s 뒤 정지 · 뒤이은 state 전부 6 |
| 강제 ABORT (경로 이탈) | `abort.path_offset_m:=0.25` 로 판단 노드 재기동 | 출발 직후 `경로 이탈 0.27 m > 0.25 m` 로 state 6 · 0.14 s 뒤 제동 · 0.79 m/s 에서 0.43 s 뒤 정지 · 뒤이은 state 전부 6 |
| 정리 | 제어 노드 Ctrl+C | 제동 → 기어 P · KEYBOARD 반납 — 차 0.0 km/h (그때는 제어 노드가 반납했다. 지금은 morai_io_node 몫) |

| 관찰 | 내용 |
|---|---|
| ACC 로 한 번 거의 섬 | (114, 1188) 곡선에서 인지 객체 1개가 차체 폭 통로 안으로 잡혀 참값 0.02 m/s 까지 감속한 뒤 재출발. 판단 지령은 계속 PATROL. 원인은 인지 노드가 LiDAR 프레임을 도착 순간의 pose 로 맵에 옮긴 것 — S15P21A205-92 에서 헤더 시각 pose 로 고쳐 1바퀴 ACC 상태 줄 17 → 0 |

## MORAI 경계 분리 검증 — K-City (S15P21A205-91)

제어 노드가 `/control/cmd` 만 내고 `eagleeye_morai_io` 가 시뮬레이터로 보내는 구조로 같은 코스를 돌렸다. 시험 · 관찰 전체는 [`eagleeye_morai_io` README](../eagleeye_morai_io/README.md) 가 주인이다.

| 항목 | 76 검증 | 90 판단 연동 | 91 수정본 |
|---|---|---|---|
| 첫 바퀴 | 599.4 s | 587.0 s | 557.5 s |
| 경로 횡오차 최대 · 95% (참값) | 0.275 · 0.142 m | 0.215 · 0.146 m | 0.284 · 0.147 m |
| 제어 주기 | 10 Hz | 10 Hz | 30 Hz — `/control/cmd` 수신 중앙 30.0 Hz |
| 제어 상태 줄 | 590/590 인지 | 587/587 인지 · PATROL | 565/565 인지 · PATROL |
| ABORT · 사람 개입 | 0 · 0 | 0 · 0 | 0 · 0 |

| 관찰 | 내용 |
|---|---|
| 상태 줄이 제어 틱을 막음 | 리포가 /mnt/c(WSL 9P)라 rclpy 로그 한 줄이 92 ms — 1 s 상태 줄 때문에 첫 바퀴 `/control/cmd` 가 28.4 Hz 였다. 상태 줄을 별도 콜백 그룹 · 스레드 2 로 떼어 30.0 Hz (모듈 주석 끝 문단) |
| 끊김 제동 | 8.08 m/s 주행 중 이 노드를 SIGKILL — morai_io_node 가 0.60 s 뒤 제동, 1.44 s 뒤 정지. 다시 띄우자 기어를 다시 걸지 않고 주행 재개 |

## 방향지시등 검증 — K-City (S15P21A205-94)

같은 코스(78 링크 · 3893 m)에 방향지시 구간이 교차로 8 · 차선 변경 2 다. 판정은 제어 로그의 전환 줄(경로 위 거리)과 경계 로그의 전환 줄(전달 시각)로 했다.

| 항목 | 첫 바퀴 | 붙들기 수정 뒤 |
|---|---|---|
| 구간 판정 (켤 곳 ±3 m · 경계 1 s 안 전달) | 10/10 | 10/10 |
| 행위 지점 앞 거리 | 29.3~30.2 m | 28.5~30.2 m |
| 계획 밖 점등 | 0 | 0 |
| 전환 수 · 0.1 s 안 재전환 | 23 · 교차로 2곳 | 19 · 0 |
| 경계 전달 지연 | 0~40 ms | 10~30 ms |
| 첫 바퀴 · 최대 횡오차 · ACC · ABORT | 573.5 s · 0.253 m · 0 · 0 | 577.0 s · 0.301 m · 0 · 0 |
| `/control/cmd` · gRPC 송신 | 29.6~30.1 Hz · 76~80 Hz | 29.0~30.1 Hz · 76~80 Hz · 실패 0 |

| 관찰 | 내용 |
|---|---|
| 좌회전 직후 우회전 | A219BS010680 좌회전 끝 18 m 뒤에 A219BS010649 우회전이 온다. 30 m 전은 앞 교차로 안이라 좌회전이 끝나는 1298 m 에서 우로 바꾼다 — 행위 지점 15.6~17.6 m 앞 |
| 켜짐 → 꺼짐 → 켜짐 | 위치가 가장 가까운 웨이포인트(0.5 m)라 구간 경계에서 한 칸씩 흔들렸다. 켠 구간 앞뒤 2 m 안이면 붙든다(`turn_signal.HOLD_MARGIN_M`) |
| 차선 변경 판정 | 경로 427~520 m(우 3.8 m) · 1951~2032 m(우 3.0 m) 두 곳. 실제 차선 변경인지는 MORAI 화면으로 봐야 한다 |

## 신호 정지 검증 — K-City (S15P21A205-100)

같은 코스(78 링크 · 3893 m)에 신호 정지선이 14곳이다(직진 10 · 비보호 우회전 3 · 좌회전 1). 채점은 기록기 참값 위치로 앞범퍼(+3.7 m)를 정지선에 대 봤고, 신호 색은 `/ground_truth/traffic_lights` 를 따로 받아 기록했다.

| 항목 | 한 바퀴 | 신호 입력 없음 (`morai_io` `traffic_light.enabled:=false`) |
|---|---|---|
| 주행 | 898.4 s · 3888 m 완주 · 사람 개입 없음 · 판단 PATROL · 트레이스백 0 | 출발부터 첫 신호 교차로까지 |
| 위반 (진행 신호 아닌데 넘음 · 정지선 넘어 섬) | 0 / 14 | 0 |
| 적색 정지 | 직진 5곳 — 정지선 1.07~1.55 m 앞 · 15.3~81.9 s 대기 · 녹 또는 녹+좌에 출발 | 701.9 m 정지선 1.18 m 앞에 서서 28.8 s 동안 넘지 않음 |
| 비보호 우회전 | 적색 1곳 — 1.69 m 앞 2.7 s 일시정지 뒤 진행 · 녹색 2곳 통과 | — |
| 녹색 통과 | 8곳 5.9~8.9 m/s (좌회전은 녹+좌) | — |
| 신호 상태 | 10.0 Hz · 최대 간격 0.224 s · 신호 43(id 조회 3) | 발행 없음 — 제어 노드 `신호 상태 미수신` 경고 |
| `/control/cmd` · gRPC 송신 | 30.0 Hz · 80 Hz | — |

| 관찰 | 내용 |
|---|---|
| 코스 신호 3개가 발행에서 빠짐 | 로컬 MGeo 의 K-City 제어기 `IntTL8` 을 시뮬레이터가 몰라 신호 0개가 왔다. 제어 노드는 입력 끊김으로 보고 1075 m 정지선 1.19 m 앞에서 231 s 섰다 — 끊김 정지는 설계대로였다. 경계 노드가 제어기 응답에 없는 신호를 id 로 읽게 고쳤다(08196ea · [TROUBLESHOOTING §3-10](../TROUBLESHOOTING.md)) |
| '정지선 앞 정지' 로그 거리 | 0.3 m/s 에서 찍혀 다 선 뒤보다 크게 남았다(2.68 → 1.2 m). 정지선 5 m 안 · 0.1 m/s 이하에서 찍게 바꿨다(2abfcb5) — 한 바퀴 인지 기준 1.55~1.92 m 로 참값 최소 거리와 0.0~0.5 m 차 |
| 시뮬 시간 멈춤 | 첫 시도에서 스로틀 1.0 에도 차가 안 움직였다 — 신호 색 20 분 변화 0. gRPC `Resume` · 화면 재생으로 안 풀리고 MORAI 재시작으로 풀렸다([TROUBLESHOOTING §3-9](../TROUBLESHOOTING.md)) |

## 차선 변경 검증 — K-City (S15P21A205-129)

같은 코스의 왼쪽 구간 3791.5~3892.5 m(옆 차로 중심 3.41~3.77 m)에서 두 판을 했다. `place_on_route.py --at-m 3700`(직선 · 앞뒤 20 m 방향 변화 0.1°)에 두고 출발 직후 `left` 를 요청했다 — 25 km/h · 공격성 3. 옆 거리는 인지 pose 로 잰 값이다(참값 자차 `/ground_truth/ego` 는 이 환경에서 0 Hz).

| 항목 | A 복귀 요청 | B 구간 끝 강제 복귀 |
|---|---|---|
| 요청 → 좌 지시등 | 3700.6 m 요청(구간 91 m 앞) → 3762 m 점등 | 3700.8 m 요청 → 3762 m 점등 |
| 옮김 | 지시등 35.0 m 뒤 시작 · 21 m 에 옆 +3.4 m 로(3812 m) | 지시등 35.3 m 뒤 시작 · 21 m 에 +3.4 m 로(3812 m) |
| 옆 차로 주행 | 차로 중심 오차 평균 0.19 · 최대 0.91 m(옮기는 중 포함) | 평균 0.16 · 최대 0.92 m |
| 복귀 | 3814 m 요청 → 우 지시등 3815 m → 30 m 뒤 19 m 에 복귀 → 3858 m | 구간 끝 52 m 앞(3841 m)에서 우 지시등 → 30 m 뒤 21 m 에 복귀 → 3887 m(끝 5.5 m 앞) |
| 구간 밖에서 0.5 m 넘게 벗어남 | 0 | 0 |
| 판단 · 트레이스백 | PATROL 유지 · 0 | PATROL 유지 · 0 |

| 관찰 | 내용 |
|---|---|
| 첫 두 판 실패 | 제어 노드가 로그 · 명령 없이 spin 만 했다 — 노드 패치가 메서드를 `__init__` 중간에 넣어 발행 · 구독 · 타이머가 만들어지지 않았다. 스레드 스택으로 찾았다(00e6933 · `test_control_node_structure.py`) |
| 출발 지점 | `place_on_route.py` 기본 출발점이 경로 88 m 라 구간(35~143 m)이 모자라 포기했다 — `--at-m` 을 넣었다(f67ac09) |
| 강제 복귀 속도 상한 | 복귀 램프 중에도 걸려 구간 끝 가까이서 0 이 되는 것을 실측 전에 찾아 고쳤다(7034b6e) — B 는 끝 5.5 m 앞에서 복귀를 마쳤다 |
| 옆 차로에 차가 있을 때 | 단위 테스트(가짜 트랙)로만 확인 — 실차는 시험 차량(S15P21A205-70 · 74) 준비 뒤 |

## 상태

| 항목 | 상태 |
|---|---|
| 빌드 | 성공 — 제어 · 판단 · MORAI 경계 세 패키지 2 min 1 s (2026-09-14) · 공용 · 제어 · MORAI 경계 1 min 29 s (2026-09-15) |
| `eagleeye_msgs` 빌드 | 이 리포 경로(한글)에서 **실패**, ASCII 경로에서 성공 → [`eagleeye_msgs`](../eagleeye_msgs/README.md) |
| `control_node` 실행 | 확인 — 인지(pose·tracks)만으로 K-City 순환 1바퀴 완주 (2026-09-13, 위 실주행 검증) |
| `/perception/*` 구독 전환 | 확인 — 1바퀴 동안 상태 줄 579/579 가 `위치 인지·객체 인지` |
| 판단 노드 연동 | 확인 — K-City 1바퀴 판단 PATROL 유지 · 판단 노드 종료 시 제동 · 강제 ABORT 정지 (2026-09-13, 위 검증) |
| `/control/cmd` 전환 · MORAI 의존 제거 (S15P21A205-91) | 확인 — 제어 · 판단 패키지의 MORAI 메시지 · gRPC import 0건 · 단위 테스트 51 통과 · K-City 1바퀴(최대 횡오차 0.284 m · `/control/cmd` 30.0 Hz · 끊김 제동) (2026-09-14, 위 검증) |
| 방향지시등 (S15P21A205-94) | 확인 — 단위 테스트 39 통과 · K-City 1바퀴 구간 10/10 · 계획 밖 점등 0 · 재전환 0 (2026-09-14, 위 검증) |
| 경로 복귀 주행 (S15P21A205-99) | 확인 — 경로 옆 3 m 에서 RETURN 지령으로 3 m/s 이하 · 앞보기 8 m 로 붙어 약 10 s 주행에 합류 · 합류 뒤 참값 횡오차 최대 0.191 m ([판단 README](../eagleeye_decision/README.md) 상태, 2026-09-14) |
| 신호 교차로 정지 (S15P21A205-100) | 확인 — 단위 테스트 52(신호 판정 34) · K-City 1바퀴 정지선 14곳 위반 0 · 적색 정지선 1.07~1.55 m 앞 · 신호 입력 없음이면 첫 교차로 1.18 m 앞에 서서 넘지 않음 (2026-09-15, 위 검증) |
| 차선 변경 (S15P21A205-129) | 확인 — 단위 테스트 제어 106 · 공용 44 · K-City 왼쪽 구간에서 요청 변경 · 복귀와 구간 끝 강제 복귀 두 판 모두 지시등 30 m 뒤 옮김 · 구간 밖 이탈 0 · 옆 차로에 차가 있을 때는 시험 차량 뒤 (2026-09-15, 위 검증) |
| 추월 (S15P21A205-130) | 판정 확인 — 단위 테스트 추월 15 · 급곡선 1 · 제어 122 · K-City 앞차 없는 순찰 90 s(공격성 5 · 3700 m 출발 · 차선 변경 구간 지남) 추월 · 차선 변경 사건 0 · 트레이스백 0. 느린 앞차 실차 추월은 시험 차량(70 · 74) 뒤 — 코스 구간이 108 m 라 대개 추월 거리 부족으로 보류 (2026-09-15) |
| 회피 (S15P21A205-131) | 판정 확인 — 단위 테스트 회피 19 · 제어 141 · K-City 앞차 · 정지 차량 없는 순찰 180 s(3700 m 출발 · 차선 변경 구간 · 코스 시작 · 첫 신호 교차로 696 m 적색에 정지선 1.68 m 앞 정지) 회피 · 추월 · 차선 변경 사건 0 · ACC 0 · 트레이스백 0. 정지 차량 회피 실주행은 MORAI 정지 차량 배치 또는 시험 차량 뒤 (2026-09-15) |
| 대상 차량 추종 (S15P21A205-98) | 확인 — 단위 테스트 추종 20 · 게이트 8 · 제어 162 · K-City 판단 노드와 순찰 60 s 추종 표시 · 기동 사건 0 · 시험용 지령으로 없는 대상 FOLLOW 에 1 s 안 제동(4.82 → 0.24 m/s)해 선 채로 10 s · PATROL 로 돌아오자 8 s 에 5 m/s · 트레이스백 0. 앞차 추종 3 분(SAFE-02 위반 0)은 시험 차량(70 · 74) 뒤 (2026-09-15) |

### 남은 작업

- [x] 분리 후 통합 실행 확인 — 브리지 · 인지 · 주행 세 노드 기동, gRPC 로 명령이 나가는 것까지 (2026-09-13)
- [ ] 인지 · 판단 · 제어 통합 launch (`eagleeye_bringup`) — S15P21A205-96
- [x] 인지 노드 상태 줄 로그 멈춤(`/perception/pose` 1 s 마다 최대 123 ms) — 상태 줄 스레드 분리 (S15P21A205-95)
- [x] 방향지시등 — 교차로 좌·우회전 · 차선 변경 30 m 전 점등 · ABORT 비상등 (S15P21A205-94)
- [x] `config/control.yaml` 죽은 키 정리 — 센서 키는 주석으로만 남았다
- [x] 차량을 링크 진행 방향에 맞춰 배치 — `eagleeye_morai_io/scripts/place_on_route.py --go` (옮긴 뒤 기어 P)
- [x] 측위 정확도 수치화 — `lap_recorder` 한 바퀴 기록 (위 실주행 검증)
- [ ] 인지 yaw 흔들림(참값 대비 ±3°) 줄이기 · 요레이트(IMU 각속도)를 pose 에 싣기 — 지연 보상에서 yaw 를 못 당기는 이유
- [ ] 인지 객체에 크기 싣기 — 차체 폭 통로 판정이 클러스터 중심만 본다
- [x] 곡선에서 인지 객체가 차체 폭 통로 안으로 잡혀 ACC 가 서는 경우 — 인지 LiDAR 시각 정합으로 해결 (S15P21A205-92)
- [x] 제어 명령을 내부 타입으로 내고 MORAI 송신을 경계 패키지로 분리 — `/control/cmd` · `eagleeye_morai_io` (S15P21A205-91)
- [x] 신호 교차로 정지선 정지 · 출발 · 입력 끊김 정지 · 비보호 우회전 일시정지 (S15P21A205-100)
- [ ] 신호 상태를 카메라 인지로 — 같은 타입을 `/perception/traffic_lights` 로 내면 `traffic_light.topic` 만 바꾼다

## 더 읽을 것

- [`eagleeye_morai_io`](../eagleeye_morai_io/README.md) — `/control/cmd` → MORAI 송신 · 제어권 · gRPC 규약 · MORAI 단위 실측
- [`eagleeye_decision`](../eagleeye_decision/README.md) — 순찰 상태 · ABORT 판정 · 판단 지령
- [`eagleeye_perception`](../eagleeye_perception/) — 센서 수신 · 측위 · LiDAR/레이더 인지 구현과 검증 결과
- [센서 연동 — 구현](../eagleeye_perception/센서연동-구현.md) — rosbridge 연동 상세 · 센서별 포맷과 함정
- [`eagleeye_msgs`](../eagleeye_msgs/README.md) — `ControlCmd` · `TrackedObject` 필드 정의
- 명세 — [제어 §3.8](../../docs/spec/09-제어-관제연동.md) · [안전 §3.11](../../docs/spec/11-안전규칙-성능예산.md) · [ICD §3.4](../../docs/spec/06-토픽인터페이스ICD.md) · [패키지 구조 §3.3](../../docs/spec/05-ROS패키지구조.md)
