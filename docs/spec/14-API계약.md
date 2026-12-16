# 14. 관제 API · 실시간 통신 계약

> 버전: v1.0
> 기준일: 2026-09-15
> 상태: 동결 대상
> 구현 기준: Express + Prisma + PostgreSQL + Socket.IO

이 문서는 FE·BE·AI·SIM이 함께 지키는 현재 MVP 통신 계약이다. 변경 시 영향 파트를 Jira에 적고 관련 파트 리뷰를 받는다.

## 1. 시스템 경계

```text
컴퓨터 A(관제): React + Express + PostgreSQL + MediaMTX
컴퓨터 B(차량): MORAI + AI + 로직 서버 + OBS/FFmpeg

관제 조회·결정       REST       /api/v1/**
AI 사건·명령 결과    REST       /api/v1/internal/**
차량 상태·명령       Socket.IO  /ws/vehicle
관제 화면 갱신       Socket.IO  /ws/monitoring
MORAI 영상           WebRTC     MediaMTX가 제공
```

영상 프레임은 Express, Socket.IO JSON, PostgreSQL을 거치지 않는다.

## 2. 저장 경계

PostgreSQL에 저장한다.

- 관제 담당자, 순찰차, 순찰 루트
- 순찰 세션
- AI가 확정한 사건과 evidence
- 철회·출동·인계 결정과 사건 결과
- 차량 명령과 성공·실패
- 연결 상태 변경 시점의 마지막 heartbeat

계속 저장하지 않는다.

- 매 순간의 위치·속도·방향
- 확정 전 주변 차량과 위험 점수
- bbox와 영상 프레임

실시간 값은 차량별 최신값 하나만 BE 메모리에 덮어쓰고 관제 웹으로 중계한다.

## 3. 식별자·시간·단위

| 값 | 계약 |
|---|---|
| DB ID | UUID |
| `vehicle_code` | 차량 코드, 예: `PV_001` |
| `route_code` | 로직 서버의 자체 waypoint 선택 코드 |
| `track_id` | MORAI에서 관측 차량 번호판 역할 |
| 시간 | ISO 8601 + timezone, DB는 TIMESTAMPTZ |
| 위치 | MORAI 좌표 `x`, `y` |
| 방향 | 라디안 `heading_rad` |
| 속도 | km/h `speed_kph` |
| 점수 | 0~100 |

telemetry는 최대 10 Hz, heartbeat는 2초 주기다. 연결 생존은 차량 시계가 아니라 BE 수신 시각으로 판단한다.

## 4. 인증

관제 REST:

```http
Authorization: Bearer <JWT>
```

AI·로직 서버 REST 및 차량 Socket.IO handshake:

```http
X-Internal-Token: <internal-token>
```

관제 Socket.IO는 연결 후 5초 안에 보낸다.

```json
{ "type": "auth", "data": { "access_token": "eyJ..." } }
```

성공하면 `auth.ok`와 `monitoring.snapshot`, 실패하면 `auth.error` 후 연결 종료다. 인증 전 업무 데이터는 보내지 않는다. 내부 토큰과 관제 JWT는 서로 바꿔 쓰지 않고 URL query에 토큰을 넣지 않는다.

## 5. REST 공통 형식

기본 경로는 `/api/v1`, JSON은 `snake_case`다. 목록은 `page=0`, `size=20`, 최대 100이다.

```json
{ "success": true, "data": {} }
```

```json
{
  "success": false,
  "error": { "code": "VALIDATION_ERROR", "message": "요청 값이 올바르지 않습니다.", "details": null }
}
```

| 오류 | HTTP | 의미 |
|---|---:|---|
| INVALID_JSON | 400 | JSON 해석 실패 |
| UNAUTHORIZED | 401 | 인증 실패 |
| FORBIDDEN | 403 | 인증 종류·권한 불일치 |
| RESOURCE_NOT_FOUND | 404 | 대상 없음 |
| ACTIVE_SESSION_EXISTS | 409 | 활성 세션 중복 |
| VEHICLE_OFFLINE | 409 | 차량 연결 없음 |
| NO_ACTIVE_SESSION | 409 | RUNNING 세션 없음 |
| DUPLICATE_OPEN_EVENT | 409 | 같은 track의 열린 사건 존재 |
| EVENT_ID_CONFLICT | 409 | 같은 event ID 내용 충돌 |
| INVALID_STATE | 409 | 현재 상태에서 불가능 |
| VALIDATION_ERROR | 422 | 필드 규칙 위반 |
| INTERNAL_ERROR | 500 | 예상하지 못한 서버 오류 |

## 6. 상태

연결 상태:

- `ONLINE`: heartbeat 수신 후 6초 이하
- `DEGRADED`: 6초 초과 20초 이하
- `OFFLINE`: 20초 초과, 기록 없음 또는 연결 종료

차량 상태:

```text
IDLE | PATROLLING | TRACKING | RETURNING | ERROR
```

`TRACKING`에는 `target_track_id`가 필요하다.

세션 상태:

```text
CREATED → RUNNING → COMPLETED
   └──────────────→ FAILED
   └──────────────→ CANCELLED
```

실제 차량 출발 시 START_PATROL 성공을 보고해야 RUNNING, 실제 정지 시 STOP_PATROLLING 성공을 보고해야 COMPLETED다.

명령 상태:

```text
PENDING → COMPLETED | FAILED
```

명령은 `START_PATROL`, `RETURN_TO_PATROL`, `STOP_PATROLLING`이다. 재시도는 새 command ID 행으로 만든다.

사건 결과는 `WITHDRAWN`, `HANDED_OVER`, `TARGET_LOST`, `UNRESOLVED`다. `closed_at=null`이면 열린 사건이다.

## 7. REST 엔드포인트

### 7.1 상태·인증

| Method | 경로 | 인증 | 설명 |
|---|---|---|---|
| GET | `/health` | 없음 | API 상태 |
| GET | `/health/db` | 없음 | DB 상태 |
| POST | `/api/v1/auth/login` | 없음 | JWT 로그인 |
| GET | `/api/v1/auth/me` | 관제 JWT | 현재 담당자 |

로그인은 `login_id`, `password`를 받고 JWT, 만료 초, 담당자 정보를 반환한다. 아이디 없음·비밀번호 오류·비활성 계정은 같은 401이다.

### 7.2 차량·루트

| Method | 경로 | 설명 |
|---|---|---|
| GET | `/api/v1/patrol-vehicles` | 차량 목록 |
| GET | `/api/v1/patrol-vehicles/{patrol_vehicle_id}` | 차량 상세 |
| GET | `/api/v1/patrol-routes` | 활성 루트 목록 |

차량 응답은 DB 정보에 `connection_status`, `active_session_id`, `stream_url`을 합친다. `stream_url`은 환경변수 `STREAM_URLS`에서 읽는다. waypoint는 BE에 두지 않고 로직 서버가 `route_code`별로 보유한다.

### 7.3 순찰 세션

| Method | 경로 | 설명 |
|---|---|---|
| POST | `/api/v1/patrol-sessions` | 세션과 START_PATROL 명령 생성 |
| GET | `/api/v1/patrol-sessions/active` | 활성 세션·차량·열린 사건·대기 명령 |
| GET | `/api/v1/patrol-sessions` | 세션 목록 |
| GET | `/api/v1/patrol-sessions/{session_id}` | 사건·명령 포함 상세 |
| POST | `/api/v1/patrol-sessions/{session_id}/stop` | 정상·강제 종료 |

시작 요청:

```json
{ "patrol_vehicle_id": "uuid", "route_id": "uuid" }
```

차량이 OFFLINE이거나 같은 차량에 CREATED/RUNNING 세션이 있으면 409다. 세션과 시작 명령은 한 transaction이다.

종료 요청은 `{ "force": false }`다. RUNNING 정상 종료는 STOP_PATROLLING 명령을 만들고, CREATED는 CANCELLED, 강제 종료는 세션 FAILED·대기 명령 FAILED·열린 사건 UNRESOLVED로 처리한다.

### 7.4 차량 명령

| Method | 경로 | 인증 | 설명 |
|---|---|---|---|
| GET | `/api/v1/vehicle-commands` | 관제 JWT | 목록·세션 필터 |
| GET | `/api/v1/vehicle-commands/{command_id}` | 관제 JWT | 상세 |
| POST | `/api/v1/vehicle-commands/{command_id}/retry` | 관제 JWT | 실패 명령 재시도 |
| POST | `/api/v1/internal/vehicle-commands/{command_id}/result` | 내부 토큰 | 결과 보고 |

```json
{ "result": "COMPLETED", "occurred_at": "2026-09-15T10:00:03+09:00", "reason": null }
```

같은 결과 재전송은 멱등 처리하고 반대 결과로 뒤집으면 409다. timeout 기본값은 시작 30초, 복귀 90초, 정지 30초다.

### 7.5 이상 주행 사건

| Method | 경로 | 인증 | 설명 |
|---|---|---|---|
| POST | `/api/v1/internal/anomaly-events` | 내부 토큰 | 확정 사건 등록 |
| GET | `/api/v1/anomaly-events` | 관제 JWT | 세션·open/closed·페이지 필터 |
| GET | `/api/v1/anomaly-events/{event_id}` | 관제 JWT | evidence 포함 상세 |
| POST | `/api/v1/anomaly-events/{event_id}/decision` | 관제 JWT | WITHDRAW/DISPATCH |
| POST | `/api/v1/anomaly-events/{event_id}/handover` | 관제 JWT | 경찰 인계 완료 |

등록 필수값은 `event_id`, `vehicle_code`, `track_id`, `confirmed_score`, `confirmed_at`이다. evidence는 `summary`와 1초 단위 `timeline`이며 최대 64KB다. 같은 event ID 재전송은 멱등 처리하고 목록·snapshot·Socket.IO에는 evidence를 넣지 않는다.

WITHDRAW는 사건을 닫고 RETURN_TO_PATROL을 만든다. DISPATCH는 사건을 열어 둔다. HANDOVER는 열린 DISPATCH 사건만 닫고 복귀 명령을 만든다. 결정자 ID는 JWT에서 가져온다.

### 7.6 개발 Mock

개발 환경에서만 `/api/v1/dev/mock/**`를 등록한다. 연결·해제, targets 시작·중지, 최신 상태, 가짜 사건, 명령 성공·실패, 차량 상태 변경을 지원한다. production에서는 설정과 관계없이 404다.

## 8. Socket.IO 공통 봉투

```json
{
  "type": "vehicle.telemetry",
  "message_id": "uuid",
  "sent_at": "2026-09-15T10:30:01.250+09:00",
  "data": {}
}
```

BE는 최근 60초의 `message_id`를 기억해 중복을 무시한다. 확답이 필요한 관제 결정과 명령 결과는 REST만 사용한다.

## 9. 차량 채널 `/ws/vehicle`

Socket.IO client는 `path: '/ws/vehicle'`과 내부 토큰 헤더로 연결한다.

### 9.1 차량 → BE

`vehicle.heartbeat`:

```json
{ "type": "vehicle.heartbeat", "message_id": "uuid", "sent_at": "2026-09-15T10:30:00+09:00", "data": { "vehicle_code": "PV_001" } }
```

`vehicle.telemetry`:

```json
{
  "type": "vehicle.telemetry", "message_id": "uuid", "sent_at": "2026-09-15T10:30:01.250+09:00",
  "data": { "vehicle_code": "PV_001", "operating_status": "TRACKING", "target_track_id": "TRACK-17", "speed_kph": 44.6, "x": 128.3, "y": 52.7, "heading_rad": 1.527 }
}
```

`vehicle.status_changed`:

```json
{
  "type": "vehicle.status_changed", "message_id": "uuid", "sent_at": "2026-09-15T10:31:00+09:00",
  "data": { "vehicle_code": "PV_001", "operating_status": "RETURNING", "reason": "TARGET_LOST", "target_track_id": "TRACK-17", "event_id": "uuid-or-null" }
}
```

reason은 `COMMAND`, `AUTO_TRACKING`, `TARGET_LOST`, `SAFETY_STOP`, `ERROR`다. TARGET_LOST이며 TRACKING에서 벗어나면 식별된 열린 사건을 TARGET_LOST로 닫는다. 식별자가 없으면 임의 사건을 닫지 않는다.

`target.risk_updated`:

```json
{
  "type": "target.risk_updated", "message_id": "uuid", "sent_at": "2026-09-15T10:30:01.250+09:00",
  "data": { "vehicle_code": "PV_001", "targets": [{ "track_id": "TRACK-17", "risk_score": 74.2, "risk_level": "HIGH", "behavior": "LANE_WEAVING", "speed_kph": 68.0, "bbox": [412, 220, 96, 64] }] }
}
```

한 메시지에 현재 보이는 차량 전체를 넣고 목록에서 사라진 track ID는 화면에서도 제거한다.

### 9.2 BE → 차량

`command.request`:

```json
{
  "type": "command.request", "message_id": "uuid", "sent_at": "2026-09-15T10:32:00+09:00",
  "data": { "command_id": "uuid", "command_type": "RETURN_TO_PATROL", "session_id": "uuid", "vehicle_code": "PV_001", "route_code": "ROUTE_A", "scenario_id": null, "event_id": "uuid-or-null", "track_id": "TRACK-17-or-null" }
}
```

로직 서버는 command ID를 SQLite에 저장한다. 같은 ID가 다시 오면 재실행하지 않고 과거 결과를 REST로 다시 보고한다. 재연결 후 첫 정상 메시지로 차량이 확인되면 BE는 그 차량의 PENDING 명령을 요청 시각 순으로 재전송한다.

## 10. 관제 채널 `/ws/monitoring`

Socket.IO client는 `path: '/ws/monitoring'`으로 연결한다.

성공 순서:

```text
auth → auth.ok → monitoring.snapshot → 이후 변경 이벤트
```

snapshot data:

```json
{ "vehicles": [], "active_session": null, "open_events": [], "pending_commands": [], "targets": [] }
```

| type | data |
|---|---|
| `vehicle.telemetry` | telemetry 전체 + connection status |
| `vehicle.status_changed` | 최신 순찰차 객체 |
| `vehicle.connection_changed` | 차량 코드·연결 상태·heartbeat |
| `target.risk_updated` | 차량 코드와 최신 targets 전체 |
| `session.updated` | 세션 전체 |
| `anomaly.confirmed` | evidence 제외 새 사건 |
| `anomaly.updated` | evidence 제외 변경 사건 |
| `command.updated` | 명령 전체 |

DB 변경 이벤트는 transaction 커밋 뒤에만 발행한다. 전송 실패 때문에 성공한 DB transaction을 롤백하지 않는다. 관제 웹은 `auth` 외 업무 메시지를 보내지 않고 모든 결정은 REST로 호출한다.

## 11. MediaMTX · WebRTC

MVP에서는 실제 카메라 대신 컴퓨터 B의 MORAI 운전자 시점을 카메라 입력으로 사용한다.

```text
MORAI → OBS/FFmpeg → MediaMTX → WebRTC/WHEP → 관제 웹
```

| 구성 | 책임 |
|---|---|
| OBS/FFmpeg | MORAI 화면 캡처·인코딩·송출 |
| MediaMTX | 입력 수신과 WebRTC/WHEP 제공 |
| Express | 차량별 `stream_url` 제공 |
| FE | 영상 재생·로딩·실패·재연결 UI |

MVP 권장은 1280×720, 30fps, 오디오 없음, 차량별 `pv_001` 같은 스트림이다. 저장·녹화는 범위 밖이다. 같은 LAN에서는 A에 MediaMTX를 두고 B가 A로 송출한다.

## 12. 파트별 책임

- BE: REST, DB transaction, Socket.IO 인증·중계, heartbeat, PENDING 명령, stream URL
- SIM: 차량 채널 연결, heartbeat·telemetry·status, 명령 수신, SQLite 중복 방지, MORAI 제어, 결과 REST
- AI: 최신 위험 점수, 확정 사건과 3분 evidence, 대상 상실을 로직 서버에 전달
- FE: JWT, 관제 snapshot·이벤트 반영, REST 결정, WebRTC/WHEP 플레이어

## 13. 보류·후속

- 실제 로직 서버 필드 대조와 SQLite 검증
- MediaMTX 입력 프로토콜(RTMP/RTSP/WHIP) 선택
- 인터넷 배포 시 HTTPS, 공개 주소, 방화벽, STUN/TURN 검증
- 다중 차량 부하 시험과 영상 접근 인증
- `docs/spec/16-요구사항.md`의 텔레메트리 저장 표현을 최신값 비저장 정책으로 별도 정합화

## 14. 동결 변경 규칙

REST URL·인증, Socket.IO 경로·type, 상태 문자열, `speed_kph`·`heading_rad`, 멱등 키, 저장 경계, 영상 전용 경로는 동결 대상이다. 변경 시 Jira Story와 관련 파트 리뷰가 필요하다.
