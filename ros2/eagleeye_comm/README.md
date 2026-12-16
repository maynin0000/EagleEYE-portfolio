# eagleeye_comm — 관제 연동

관제 백엔드와의 연결을 여기 가둔다. `morai_io` 가 MORAI 를 가두는 것과 같은 자리다
(명세 05 `eagleeye_comm` · 09 §3.9). **Socket.IO · HTTP · 내부 토큰 · SQLite 를 아는 패키지는
여기뿐이고**, 판단 노드는 `/comm/command` 의 JSON 만 안다.

Story `S15P21A205-199`

## 노드·토픽

| 노드 | 구독 | 발행 | 밖 |
|---|---|---|---|
| `comm_node` | `/decision/state` · `/perception/pose` | `/comm/command` | Socket.IO `/ws/vehicle` |

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/decision/state` | `eagleeye_msgs/PatrolState` | 순찰 상태 · 대상 · 위험도 (RELIABLE · TRANSIENT_LOCAL · 10) |
| `/perception/pose` | `nav_msgs/Odometry` | 자차 위치 · 방향 · 속력 (SensorData) |
| `/comm/command` | `std_msgs/String` (JSON) | 관제 명령을 봉투째 — 판단 노드 `command.py` 가 읽는다 |

| 밖으로 (Socket.IO `send` = `emit('message', …)`) | 주기 |
|---|---|
| `vehicle.heartbeat` | 2 s (`heartbeat.sec`) |
| `vehicle.telemetry` | 5 Hz (`telemetry.hz`) |
| `vehicle.status_changed` | 상태가 바뀔 때만 |
| `target.risk_updated` | 5 Hz · 대상이 있을 때만 |

| 밖에서 | |
|---|---|
| `command.request` | → `/comm/command`. **같은 `command_id` 는 한 번만 넘긴다** |

## 백엔드 요구사항 대조 (2026-09-21)

| # | 요구 | 어디서 |
|---|---|---|
| 1 | 설정(URL · 토큰 · 차량코드) | `config/comm.yaml` · 토큰은 `EAGLEEYE_INTERNAL_TOKEN` |
| 2 | 전체 launch 에 자동 포함 | `ros2 launch eagleeye_bringup eagleeye.launch.py` — patrol 프로파일에 들어 있다 |
| 3 | **MORAI 상태 있을 때만 heartbeat** | `morai_status_timeout_sec` (아래) |
| 4 | Socket.IO `/ws/vehicle` · `X-Internal-Token` | `channel.py` |
| 5 | 재연결 1 → 2 → 4 … 최대 30 s | 〃 (지수 백오프) |
| 6 · 7 · 8 · 9 | heartbeat · telemetry · status_changed · risk_updated | `payload.py` |
| 10 | 명령 수신 → ROS 토픽 · 멱등 | `command_log.py` |
| 11 | **명령 결과 REST** | `command_result.py` · `rest.py` |
| 12 | `[Gateway]` 로그 | 모든 상태 줄 |
| 13 | Mock 과 동시 실행 금지 | 아래 「주의」 |

### MORAI 가 살아 있을 때만 보낸다 (요구 §3)

**heartbeat 가 곧 관제 화면의 ONLINE 이다.** 노드가 떠 있다는 이유로 보내면 시뮬레이터가
꺼져 있어도 차가 온라인으로 보이고, 관제는 명령을 보낼 수 있다고 믿는다.

| 근거로 쓰는 것 | 왜 |
|---|---|
| `/perception/pose` 수신 | 센서가 흐른다는 뜻이다. **`/ground_truth/ego` 는 이 환경에서 0 Hz** 라 쓸 수 없다(MORAI ROS 2 자차 상태 미수신) |
| `morai_status_timeout_sec` 3.0 | 이만큼 끊기면 OFFLINE 으로 본다 |

인지 노드가 죽어도 OFFLINE 이 되는데, 그것도 관제 입장에서 차를 믿을 수 없는 상태라 맞다.
전이될 때만 로그를 남긴다 — `MORAI Ego 상태 수신 시작` · `MORAI 상태 수신 중단`.

### 명령 결과는 실제 상태 변화를 보고 정한다 (요구 §11)

메시지를 받은 것만으로 `COMPLETED` 를 보내지 않는다. 판단 노드 상태가 기대한 대로 바뀌어야
성공이고, 제한 시간 안에 안 바뀌면 `FAILED` 다.

| 명령 | 기다리는 상태 | 제한 |
|---|---|---|
| `START_PATROL` | `PATROLLING` | 30 s |
| `RETURN_TO_PATROL` | `RETURNING` · `PATROLLING` | 90 s |
| `STOP_PATROLLING` | `IDLE` | 30 s |

`RETURN_TO_PATROL` 이 둘을 받는 이유 — 쫓다 복귀하면 RETURNING 을 거치지만 이미 경로 위면
곧장 PATROLLING 이다. 둘 다 명령이 먹었다는 뜻이다.

결과는 `POST /api/v1/internal/vehicle-commands/{command_id}/result` 로 간다. **한 번 실패하면
다시 시도하지 않는다** — 백엔드가 제한 시간 뒤 스스로 timeout 처리하고, 여기서 오래 붙들면
ROS 콜백이 막혀 주행이 상한다.

## 우리가 정해서 채운 값 — BE · FE 가 볼 표

백엔드 zod 스키마(`backend/src/realtime/contracts.ts`)가 계약이고, **그 안에서 무엇을 채울지는
우리가 정했다**(2026-09-18, 백엔드 · 프런트 코드를 읽고). 물어서 받은 값이 아니다 —
백엔드가 같은 자리를 다르게 채우기 시작하면 이 표부터 본다.

| 항목 | 정한 값 | 왜 |
|---|---|---|
| 좌표 `x` · `y` | `/perception/pose` **맵 좌표 그대로** | FE `MGeoMapCanvas.vue` 가 `/maps/k-city.json` 의 `bounds [-140.99, 955.72, 214.89, 1916.37]` 와 차량 x · y 를 직접 비교해 그린다 — 같은 MGeo 좌표계다 |
| 상태 | PATROL · OBSERVE · REPORT → `PATROLLING` / TRACKING · HANDOVER → `TRACKING` / RETURN → `RETURNING` / ABORT → `ERROR` / 판단 상태 없음 → `IDLE` | 관제 입장에서 OBSERVE · REPORT 는 아직 순찰 중이다. ABORT 를 `IDLE` 로 보내면 정상 종료로 읽힌다 |
| `risk_level` | 25 미만 `LOW` · 65 미만 `MEDIUM` · 그 위 `HIGH` | 판단 노드 OBSERVE(25) · REPORT(65) 임계값과 같은 수 — 화면 색과 상태 전이가 어긋나지 않는다 |
| `track_id` | `TRACK-%d` · 대상 없으면 `null` | 백엔드 예시 형식. 받는 쪽은 이미 양쪽을 읽는다(`decision/command.py`) |
| 속도 | m/s × 3.6 · **음수는 크기로** | 백엔드가 `nonnegative` 라 후진에 음수를 보내면 메시지 전체가 거절된다 |
| `reason` | 최근 5 s 안에 명령을 받았으면 `COMMAND` · ABORT 면 `SAFETY_STOP` · 스스로 쫓기 시작하면 `AUTO_TRACKING` · 쫓다가 복귀하면 `TARGET_LOST` | 우리 `PatrolState` 에는 이 축이 없다. 전이와 명령 시각으로 고른다 |
| `bbox` | 카메라 인지 전에는 안 싣는다 | |
| 측위 전 좌표 | `null` (0 이 아니다) | 0 을 보내면 관제 지도에서 차가 맵 밖으로 튄다 |

## 정해지지 않은 것

| 항목 | 지금 | |
|---|---|---|
| 여러 대의 위험도 | **대상 한 대만 싣는다** | 트랙별 위험도는 `decision/risk.py` 안에만 있고 토픽으로 안 나온다(`PatrolState` 는 대상 하나 · 점수 하나). 여러 대를 보이려면 판단 노드가 트랙별 위험도를 내야 한다 |
| `behavior` | 안 싣는다 | FE 는 문자열을 그대로 찍는다(테스트가 한글 `'차선 내 좌우 흔들림'`). 룰 근거 코드를 한글로 옮길지 정하지 않았다 |
| 사건 등록 REST | 없다 | S15P21A205-200 |
| 명령 결과 보고 | 모니터링 모드의 시작·종료 지원 | 자율주행 모드의 결과 보고는 별도 연동 필요 |
| `START_TRACKING` | 백엔드 `command_type` 에 없다 | 판단 노드 `tracking.start_command` 가 자동이라 지금은 막지 않는다 |

## 실행

### 영상·위험도 모니터링 세션

`decision_node risk_only:=true` 구성에서는 `comm_node`에
`-p patrol.monitoring_only:=true`를 지정한다. 관제의 `START_PATROL`과
`STOP_PATROLLING` 결과를 기존 내부 REST API에 보고하고, 서버가 완료를
확인하면 각각 `PATROLLING`과 `IDLE`을 보낸다. 판단 상태가 없다는 이유로
진행 중인 모니터링 세션을 끝내지 않는다. 차량 가감속·제동은 제어하지 않는다.

명령 결과·발생 시각·세션은 `patrol.state_path`의 SQLite에 보관한다.
네트워크 오류·서버 오류는 2초 뒤 재전송하고, 거절된 결과로 상태를 바꾸지 않는다.
같은 명령을 다시 받아도 이전 결과만 보고하며 상태 전이를 반복하지 않는다.
기본값은 `patrol.monitoring_only:=false`로, 기존 자율주행 명령 전달을 유지한다.

```bash
# 내부 토큰은 환경변수로 준다 — yaml 에 적지 않는다
export EAGLEEYE_INTERNAL_TOKEN='...'
ros2 run eagleeye_comm comm_node --ros-args --params-file config/comm.yaml
ros2 launch eagleeye_comm comm.launch.py backend_url:=http://192.168.50.2:3000

# 관제 없이 주행만 볼 때
ros2 run eagleeye_comm comm_node --ros-args -p backend.enabled:=false
```

| 미리 갖출 것 | |
|---|---|
| `python-socketio` | `pip3 install "python-socketio[client]"` — rosdep 키가 없어 pip 으로 깐다. **없어도 노드는 뜬다**(관제 연동만 꺼진다) |
| 내부 토큰 | `EAGLEEYE_INTERNAL_TOKEN`. 없으면 백엔드가 handshake 에서 끊는데 증상은 '연결 실패' 뿐이라 기동 때 경고한다 |

| 파라미터 | 기본값 | |
|---|---|---|
| `vehicle_code` | `PV_001` | 백엔드에 등록된 차량 코드. 다른 차 명령은 버린다 |
| `backend.url` | `http://127.0.0.1:3000` | 경로(`/ws/vehicle`)는 코드가 붙인다 |
| `backend.token` | `''` | 환경변수가 먼저다 |
| `backend.enabled` | true | 끄면 아무것도 보내지 않는다 |
| `morai_status_timeout_sec` | 3.0 | 이만큼 `/perception/pose` 가 없으면 MORAI OFFLINE — heartbeat 를 멈춘다 |
| `heartbeat.sec` · `telemetry.hz` | 2.0 · 5.0 | |
| `command_log.path` | `~/.local/state/eagleeye/commands.sqlite3` | 명령 멱등 기록. `~` 는 `CommandLog` 가 푼다 — 안 풀면 **작업 폴더 밑에 리터럴 `~` 폴더**가 생겨 어디서 띄웠느냐에 따라 기록이 갈린다 |

## 주의 — Mock 과 같이 띄우지 않는다

백엔드의 `MockLogicClient(PV_001)` 와 이 노드가 **같은 차량 코드로 붙으면 나중 연결이 앞 연결을
끊는다.** 서로 연결을 빼앗아 둘 다 불안정해진다. 프런트 시험용 mock 이 필요하면 `PV_002` 처럼
다른 코드를 쓴다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `comm_node.py` | ROS 배선 · 상태 변화 감지 · 주기 송신 · 상태 줄(5 초) |
| `payload.py` | 보낼 값 만들기 — 상태 매핑 · 단위 · 봉투. ROS 없이 돈다 |
| `channel.py` | Socket.IO 연결 하나. 끊겨 있으면 버린다. ROS 없이 돈다 |
| `command_log.py` | 명령 번호 멱등(SQLite). ROS 없이 돈다 |
| `command_result.py` | 명령이 실제로 먹었는지 상태 변화로 판정. ROS 없이 돈다 |
| `rest.py` | 백엔드 내부 REST — 확답이 필요한 것만. 실패해도 다시 시도하지 않는다 |

## 지키는 것

| 규칙 | 이유 |
|---|---|
| **관제가 죽어도 주행은 계속된다** | 연결 실패 · 끊김 · 모듈 없음 중 무엇이든 노드는 뜨고 보낼 것만 버린다. 주행 노드에는 아무것도 하지 않는다 |
| **끊긴 동안 쌓아 두지 않는다** | 붙는 순간 지난 위치가 관제 화면에 줄지어 찍힌다. 상태는 다음 주기에 다시 보낸다 |
| **같은 명령을 두 번 실행하지 않는다** | 백엔드는 재연결 때마다 PENDING 명령을 다시 보낸다(명세 14 §9.4). 그대로 흘리면 복귀한 차가 또 복귀한다. 프로세스가 죽어도 남아야 해서 파일이다 |
| **수신 콜백에서 예외를 내보내지 않는다** | socketio 수신 스레드가 죽으면 연결은 붙어 있는데 명령만 조용히 안 온다 |
| **아웃바운드 연결만 한다** | rosbridge 를 인터넷에 열지 않는다 — 인증 없는 WebSocket 은 명령 주입 통로다(명세 09 §3.9) |
| 대상 없는 `TRACKING` 은 낮춰 보낸다 | 백엔드 `superRefine` 이 거절해 메시지가 통째로 사라진다. `PATROLLING` 으로 보내고 다음 telemetry 가 고친다 |

## 더 읽을 것

| 문서 | 볼 때 |
|---|---|
| [`docs/spec/14-API계약.md`](../../docs/spec/14-API계약.md) | 차량 채널 · REST · 봉투 |
| [`backend/src/realtime/contracts.ts`](../../backend/src/realtime/contracts.ts) | **실제 계약** — zod 스키마가 기준이다 |
| [`backend/src/dev/mockLogicClient.ts`](../../backend/src/dev/mockLogicClient.ts) | 지금 우리 자리에 앉아 있는 참조 구현 |
| [`eagleeye_decision`](../eagleeye_decision/README.md) | `/comm/command` 를 받는 쪽 |
