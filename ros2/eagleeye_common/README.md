# eagleeye_common — 공용 모듈

제어 · 판단 · MORAI 경계 · 인지가 같이 쓰는 순수 파이썬 모듈. ROS 노드가 없고 ROS 메시지 타입을 import 하지 않는다 — ROS 없이 `pytest` 가 돈다.
Story `S15P21A205-112`.

## 왜 있나

| 전 | 후 |
|---|---|
| 순찰 경로 · pose 변환 · DDS 번호가 `eagleeye_control` 안에 있어 판단 · 기록기 · MORAI 경계가 제어 패키지를 통째로 의존했다 | 네 패키지가 이 패키지만 의존한다. 제어를 고쳐도 다른 노드가 영향을 받지 않는다 |
| `dds_env.py` 가 제어 · 인지 · 계기판에 한 벌씩 있었고 내용이 서로 달랐다 | 한 벌 — 노드별 ParticipantIndex 표가 여기 하나뿐이다 |

## 모듈

| 파일 | 하는 일 | 쓰는 곳 |
|---|---|---|
| `crosswalk.py` | MGeo 횡단보도 폴리곤 → 경로 위 구간(`crosswalks`) · 점이 횡단보도 위인지(`inside` · `near`). `singlecrosswalk_set.json` 의 `link_id_list` 가 전부 비어 있어 링크가 아니라 기하로 경로와 만난다 (S15P21A205-165) | control |
| `route.py` | MGeo 링크 그래프 → 순찰 순환 코스(`plan_route`) · 링크 목록으로 만드는 경로(`build_chain`) · 링크 사이 최단 길(`LinkMap.path_to`) · **목표 여럿 중 먼저 닿는 곳까지(`LinkMap.path_to_any`)** · 경로 위 최근접점(`nearest_offset`) · 경로 한 줄 요약. **순찰 경로를 정하는 곳은 `plan_route` 하나이고, 노드끼리 경로를 주고받을 때는 좌표가 아니라 링크 목록(chain)을 넘겨 `build_chain` 으로 편다**(S15P21A205-163) | control · decision · lap_recorder · `place_on_route.py` |
| `turn_signal.py` | 순찰 경로의 방향지시 구간(교차로 좌·우회전 · 차선 변경 30 m 전) — `plan_route` 가 `info['signal_spans']` 로 싣는다 | control |
| `traffic_light.py` | MGeo 신호 파일 → 순찰 경로 위 신호 정지선(신호가 물린 링크의 시작점 · 진행 방향) — `plan_route` 가 `info['stop_lines']` 로 싣는다. 교차로 제어기 목록(`intersection_ids`) · 차량 신호 목록(`car_light_ids`) · 신호 색 비트 | control · morai_io |
| `lane_spans.py` | 순찰 경로의 차선 변경 가능 구간 — MGeo 옆 차로 · 흰색 점선 경계 · 웨이포인트마다 옆 차로 중심까지 거리(2.5~4.5 m 인 곳만). `plan_route` 가 `info['lane_spans']` 로 싣는다 | control |
| `lane_index.py` | 맵 위 한 점의 차로 — 같은 방향 차로 중심선까지 옆 거리 · 좌우 차선까지 반폭(링크에 적힌 차선 먼저, 없으면 둘레의 나란한 차선) · 흰 점선인지 · 제한속도 · 링크 이어짐. 모든 링크를 격자로 색인한다 | decision(위험도) |
| `geo.py` | 맵 좌표 ↔ WGS84 위경도 — MGeo `global_info.json` 의 UTM 대역 · 맵 원점, pyproj 없이 | decision(관제 사건) |
| `odometry.py` | `nav_msgs/Odometry` → 평면 pose(x · y · yaw · v). 타입을 import 하지 않고 필드만 본다 | control · decision · lap_recorder |
| `dds_env.py` | 프로세스마다 다른 ParticipantIndex 선언 — 브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 · 판단 10 · MORAI 경계 12 · 측정 도구 13~14 · 관리 패널 15(비워 둠) | 모든 노드 |

| 항목 | 값 |
|---|---|
| MGeo 맵 | 리포의 `morai/MGeoData/`(7개 맵 · git 추적)를 조상 디렉터리에서 찾는다. `ros2/data/MgeoData`(로컬 · `.gitignore`)가 있으면 그쪽이 먼저다. `EAGLEEYE_MGEO_DIR` 로 바꾼다 |
| 빌드 | `colcon build --packages-select eagleeye_common` — 노드 패키지보다 먼저. `--packages-up-to eagleeye_control` 이면 같이 된다 |
| 테스트 | `python3 -m pytest -q test` (ROS 불필요) |

## 더 읽을 것

- [`eagleeye_control`](../eagleeye_control/README.md) — 경로 생성 · 방향지시등 · 제어 검증
- [`eagleeye_decision`](../eagleeye_decision/README.md) · [`eagleeye_morai_io`](../eagleeye_morai_io/README.md) · [`eagleeye_perception`](../eagleeye_perception/README.md)
