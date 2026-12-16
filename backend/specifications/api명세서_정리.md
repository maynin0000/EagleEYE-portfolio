# EagleEYE MVP API 명세서

> 기준: AI가 이상주행을 발견하고 ROS 2로 로직 서버에 직접 자동 추적을 요청한다. 관제 담당자는 순찰 루트 선택, 경찰 출동 여부, 추적 중단과 순찰 복귀를 결정한다. BE는 실시간 상태를 중계하고 보존할 사건·결정·처리 이력을 PostgreSQL에 저장한다.

## 1. 통신 구조와 책임

| 송신 → 수신 | 방식 | 데이터와 책임 |
|---|---|---|
| AI → 로직 | ROS 2 | 자동 추적 대상 ID, 이상주행 판단. BE를 거치지 않는다. |
| AI → BE | WebSocket | 주변 차량 위치·속도·실시간 위험 점수. 화면 표시용이며 매 샘플을 DB에 저장하지 않는다. |
| AI → BE | HTTP POST | 의심·확정 사건과 주요 판정 근거. 같은 사건 재전송 시 같은 `event_id`를 사용한다. |
| 로직 → BE | WebSocket | 순찰차 위치·속도·작업 상태·현재 사건·대상·루트와 명령 처리 결과 |
| BE → 로직 | WebSocket | 관제의 순찰 시작·경로 변경·추적 중단·순찰 복귀 요청 |
| BE → FE | WebSocket | 통합 최신 상태, 사건·명령·출동 알림 |
| FE → BE | REST | 로그인, 조회, 관제 결정, 순찰 루트 선택 |
| Camera → FE | WebRTC 또는 MJPEG | 저장하지 않는 순찰차 원본 실시간 영상 |

AI가 로직 서버에 직접 보낸 자동 추적 명령을 BE가 기록할 수는 있지만, **그 기록을 받은 BE가 같은 명령을 로직 서버로 다시 보내면 안 된다.**

REST 기본 경로는 `/api/v1`, 시간은 ISO 8601과 시간대가 포함된 문자열, 인증은 Bearer access token을 사용한다. API JSON 필드명은 `snake_case`로 통일한다.

## 2. 데이터 모델

1. `operators`
2. `patrol_vehicles`
3. `patrol_routes`
4. `patrol_route_waypoints`
5. `patrol_sessions`
6. `anomaly_events`
7. `anomaly_event_features`
8. `operator_decisions`
9. `vehicle_commands`
10. `command_status_histories`
11. `dispatches`
12. `dispatch_status_histories`
13. `event_status_histories`

상세 컬럼과 제약은 `erd(sql).sql`, TypeScript DB 행 타입은 `erd(ts).ts`를 기준으로 한다.

## 3. 공통 형식

성공 응답:

```json
{"success": true, "data": {}}
```

오류 응답:

```json
{
  "success": false,
  "error": {
    "code": "RESOURCE_NOT_FOUND",
    "message": "대상을 찾을 수 없습니다."
  }
}
```

내부 서버가 재전송할 수 있는 요청은 `message_id` 또는 자원 ID를 멱등성 키로 사용한다. 같은 ID를 다시 받아도 같은 사건이나 명령을 중복 생성·실행하지 않는다.

## 4. 인증

### POST `/api/v1/auth/login`

```json
{"login_id": "operator01", "password": "plain-password"}
```

```json
{
  "success": true,
  "data": {
    "access_token": "jwt-token",
    "token_type": "bearer",
    "operator": {
      "operator_id": "uuid",
      "operator_name": "관제 담당자",
      "organization_name": "EagleEYE 관제센터",
      "role": "OPERATOR"
    }
  }
}
```

`password_hash`는 어떤 API 응답에도 포함하지 않는다. MVP에서 refresh token 저장·폐기 방식을 구현하지 않는 동안 `/auth/refresh`, `/auth/logout`은 범위에서 제외한다.

## 5. 순찰차·루트·세션

| Method | Path | 설명 |
|---|---|---|
| GET | `/api/v1/patrol-vehicles` | 순찰차 목록과 계산된 연결 상태·현재 작업 상태 조회 |
| GET | `/api/v1/patrol-vehicles/{vehicle_id}` | 순찰차 상세 조회 |
| POST | `/api/v1/patrol-vehicles` | 순찰차 등록 |
| PATCH | `/api/v1/patrol-vehicles/{vehicle_id}` | 이름·모델·사용 여부 수정 |
| POST | `/api/v1/internal/patrol-vehicles/{vehicle_id}/heartbeat` | 로직 서버 heartbeat 수신 |
| GET | `/api/v1/patrol-vehicles/{vehicle_id}/telemetry` | 서버가 보관한 최신 텔레메트리 조회 |
| GET | `/api/v1/patrol-routes` | 사용 가능한 순찰 루트 조회 |
| GET | `/api/v1/patrol-routes/{route_id}` | 루트와 경유지 조회 |
| POST | `/api/v1/patrol-sessions` | 차량과 루트를 선택해 순찰 시작 요청 |
| GET | `/api/v1/patrol-sessions/active` | 현재 진행 중인 세션 조회 |
| GET | `/api/v1/patrol-sessions/{session_id}` | 세션 상세 조회 |
| PATCH | `/api/v1/internal/patrol-sessions/{session_id}/status` | 로직 서버의 실제 세션 상태 보고 수신 |

연결 상태는 `last_heartbeat_at`과 현재 시각의 차이로 `ONLINE`, `DEGRADED`, `OFFLINE`을 계산한다. `operating_status`와 연결 상태는 서로 다른 값이다.

순찰 시작 요청:

```json
{
  "patrol_vehicle_id": "uuid",
  "route_id": "uuid",
  "expires_at": "2026-09-09T11:00:00+09:00"
}
```

BE는 한 트랜잭션에서 `CREATED` 세션, `START_PATROL` 관제 결정, `START_PATROL` 명령을 만든다. 로직 서버가 실행 성공을 보고한 뒤 세션을 `RUNNING`으로 바꾼다.

경로 변경은 아래의 공통 관제 결정 API에서 `CHANGE_ROUTE`와 `route_id`를 전달한다. `current_route_id`는 요청 시점이 아니라 실제 적용 완료 후 갱신한다.

## 6. 이상주행 사건

| Method | Path | 설명 |
|---|---|---|
| POST | `/api/v1/internal/anomaly-events` | AI 의심·확정 사건 및 주요 근거 생성·멱등 갱신 |
| GET | `/api/v1/anomaly-events` | 사건 목록·검색·필터 |
| GET | `/api/v1/anomaly-events/{event_id}` | 사건, 판단 근거, 상태 이력 상세 조회 |
| GET | `/api/v1/anomaly-events/{event_id}/features` | 판정 근거 조회 |
| GET | `/api/v1/anomaly-events/{event_id}/histories` | 탐지·사건 처리 상태 이력 조회 |

AI 사건 요청 예시:

```json
{
  "event_id": "AI가 최초 생성한 UUID",
  "session_id": "uuid",
  "track_id": "TRACK-17",
  "plate_number": null,
  "detection_status": "CONFIRMED",
  "anomaly_score": 81.0,
  "observation_duration_ms": 23000,
  "model_version": "risk-rule-v1",
  "suspected_at": "2026-09-09T10:29:37+09:00",
  "confirmed_at": "2026-09-09T10:30:00+09:00",
  "tracking_started_at": "2026-09-09T10:30:01+09:00",
  "last_observed_at": "2026-09-09T10:30:01+09:00",
  "location": {
    "label": "K-City A구간",
    "x": 128.3,
    "y": 52.7,
    "coordinate_frame": "map"
  },
  "features": [
    {
      "feature_code": "LANE_OFFSET",
      "feature_value": 0.85,
      "feature_unit": "m",
      "threshold_value": 0.60,
      "source": "FUSION",
      "measured_at": "2026-09-09T10:30:00+09:00"
    }
  ]
}
```

`detection_status`는 `SUSPECTED`, `CONFIRMED`, `case_status`는 `OPEN`, `CLOSED`, `DISMISSED`, `ABORTED`를 사용한다. `DO_NOT_DISPATCH` 결정만으로 사건을 종료하지 않는다.

MVP에서는 모든 센서 프레임을 저장하지 않고 의심·확정처럼 중요한 판정 시점의 근거만 저장한다. `anomaly_score`와 `major_error_features`는 마지막으로 영구 반영한 판정 시점의 값이다.

## 7. 관제 결정

### POST `/api/v1/operator-decisions`

순찰 시작, 경찰 출동 여부, 추적 중단, 순찰 복귀, 경로 변경과 사건 종료를 하나의 API에서 처리한다.

```json
{
  "session_id": "uuid",
  "event_id": "uuid-or-null",
  "decision_type": "RETURN_TO_PATROL",
  "route_id": "uuid",
  "reason": "추적 대상이 고속도로 진입 구간에 접근함",
  "expires_at": "2026-09-09T10:32:00+09:00"
}
```

결정 유형:

- `START_PATROL`
- `REQUEST_DISPATCH`
- `DO_NOT_DISPATCH`
- `STOP_TRACKING`
- `RETURN_TO_PATROL`
- `CHANGE_ROUTE`
- `CLOSE_EVENT`

`START_PATROL`, `CHANGE_ROUTE`는 사건 없이 가능하다. 출동·미출동·추적 중단·복귀·사건 종료 결정에는 `event_id`가 필요하다. 차량 동작이 필요한 결정이면 BE가 같은 트랜잭션에서 `vehicle_commands`를 생성한다.

```json
{
  "success": true,
  "data": {
    "decision_id": "uuid",
    "command_id": "uuid-or-null",
    "dispatch_id": "uuid-or-null"
  }
}
```

## 8. 차량 명령과 처리 상태

| Method | Path | 설명 |
|---|---|---|
| GET | `/api/v1/vehicle-commands` | 명령 목록 조회 |
| GET | `/api/v1/vehicle-commands/{command_id}` | 명령 상세와 현재 상태 조회 |
| POST | `/api/v1/internal/vehicle-commands/ai-records` | AI가 로직에 직접 보낸 자동 추적 명령 기록 수신 |
| PATCH | `/api/v1/internal/vehicle-commands/{command_id}/status` | 로직 서버의 명령 처리 상태 수신 |
| GET | `/api/v1/vehicle-commands/{command_id}/histories` | 명령 상태 이력 조회 |

명령 유형은 `START_PATROL`, `START_TRACKING`, `STOP_TRACKING`, `RETURN_TO_PATROL`, `CHANGE_ROUTE`, `EMERGENCY_STOP`이다.

명령 상태는 아래 순서로 진행한다.

```text
PENDING → SENT → ACKNOWLEDGED → EXECUTING → COMPLETED
                                      └──→ FAILED
PENDING/SENT/ACKNOWLEDGED ───────────────→ CANCELLED
```

완료의 의미:

| 명령 | `COMPLETED` 판단 시점 |
|---|---|
| `START_PATROL` | 선택한 루트로 실제 순찰을 시작함 |
| `START_TRACKING` | 해당 대상을 실제로 추적하기 시작함 |
| `STOP_TRACKING` | 실제 추적을 중단함 |
| `CHANGE_ROUTE` | 새 루트가 실제 적용됨 |
| `RETURN_TO_PATROL` | 지정 순찰 루트에 복귀해 순찰을 재개함 |

로직 서버의 상태 보고에는 이전 상태를 보내지 않는다.

```json
{
  "message_id": "uuid",
  "command_id": "uuid",
  "new_status": "COMPLETED",
  "occurred_at": "2026-09-09T10:35:00+09:00",
  "detail_message": "순찰 루트로 복귀했습니다."
}
```

BE가 저장된 이전 상태와 허용 전이를 검사하고, 명령의 현재 상태 변경과 이력 추가를 한 트랜잭션으로 처리한다. `expires_at`은 새 실행을 시작할 수 있는 기한이며 이미 실행 중인 작업을 자동 실패시키는 종료 시각이 아니다.

## 9. 경찰 출동

`REQUEST_DISPATCH` 관제 결정이 성공하면 BE가 `dispatches`를 함께 생성한다. 별도의 중복 출동 생성 API는 두지 않는다.

| Method | Path | 설명 |
|---|---|---|
| GET | `/api/v1/dispatches` | 출동 목록 조회 |
| GET | `/api/v1/dispatches/{dispatch_id}` | 출동 상세 조회 |
| PATCH | `/api/v1/dispatches/{dispatch_id}/status` | 출동 상태 변경 |
| GET | `/api/v1/dispatches/{dispatch_id}/histories` | 출동 상태 이력 조회 |

상태는 `REQUESTED`, `ASSIGNED`, `EN_ROUTE`, `ARRIVED`, `HANDED_OVER`, `CANCELLED`, `FAILED`를 사용한다. 현재 상태 변경과 이력 추가는 한 트랜잭션으로 처리한다.

```json
{
  "new_status": "EN_ROUTE",
  "detail_message": "관할 경찰 차량이 출발함",
  "occurred_at": "2026-09-09T10:32:00+09:00"
}
```

## 10. 실시간 WebSocket

### 관제 화면: `/ws/monitoring`

FE가 연결되면 BE는 먼저 전체 snapshot을 보내고 이후 변경 메시지만 전송한다.

```json
{
  "type": "monitoring.snapshot",
  "occurred_at": "2026-09-09T10:30:01+09:00",
  "data": {
    "patrol_vehicles": [],
    "targets": [],
    "active_events": [],
    "active_commands": [],
    "active_dispatches": []
  }
}
```

주요 메시지 타입:

| 방향 | 타입 | 설명 |
|---|---|---|
| 로직 → BE | `vehicle.telemetry` | 순찰차 위치·속도·현재 작업 상태 |
| 로직 → BE | `vehicle.connection_changed` | 연결 상태 변화 |
| AI → BE | `target.risk_updated` | 주변 차량 위치·실시간 위험 점수 |
| BE → FE | `anomaly.created` | 사건 생성 |
| BE → FE | `anomaly.updated` | 사건 점수·상태 변경 |
| BE → FE | `decision.created` | 관제 결정 등록 |
| BE → 로직 | `vehicle.command_requested` | 관제에서 발생한 차량 명령 |
| BE → FE | `command.status_changed` | 명령 처리 상태 변경 |
| BE → FE | `dispatch.status_changed` | 출동 상태 변경 |

순찰차 최신 상태 메시지에는 다음 항목을 포함한다.

```json
{
  "type": "vehicle.telemetry",
  "message_id": "uuid",
  "sequence": 1042,
  "occurred_at": "2026-09-09T10:30:01+09:00",
  "data": {
    "patrol_vehicle_id": "uuid",
    "session_id": "uuid",
    "operating_status": "TRACKING",
    "active_event_id": "uuid",
    "target_track_id": "TRACK-17",
    "current_route_id": "uuid",
    "x": 128.3,
    "y": 52.7,
    "coordinate_frame": "map",
    "speed_mps": 13.2
  }
}
```

`TRACKING`만 보내지 않고 현재 사건과 대상 ID를 함께 보낸다. AI는 같은 순찰 세션 안에서 `track_id`를 재사용하지 않는다. 서버 간 연결은 인증, heartbeat 주기, 재접속과 중복·역순 메시지 처리 규칙을 구현 전에 별도 통신 계약으로 확정한다.

## 11. 실시간 영상

원본 카메라 영상은 PostgreSQL과 REST API에 저장하거나 프레임 단위로 전달하지 않는다. FE는 WebRTC 또는 MJPEG 스트림 주소를 이용한다. BE는 필요한 경우 인증된 스트림 URL과 현재 연결 상태만 제공한다.

## 12. 테스트 데이터

개발 환경에서만 활성화한다.

| Method | Path | 설명 |
|---|---|---|
| POST | `/api/v1/dev/mock/telemetry/start` | 가짜 텔레메트리 시작 |
| POST | `/api/v1/dev/mock/telemetry/stop` | 가짜 텔레메트리 중지 |
| POST | `/api/v1/dev/mock/anomaly-events` | 가짜 사건 생성 |
| POST | `/api/v1/dev/mock/vehicle-commands/{command_id}/advance` | 가짜 명령 상태 진행 |

운영 환경에서는 `/api/v1/dev/**`를 비활성화한다.

## 13. 구현 규칙

- 차량당 `CREATED` 또는 `RUNNING` 세션은 하나만 허용한다.
- 하나의 순찰 세션에서 `track_id`를 재사용하지 않는다.
- 결정·사건·명령이 참조하는 `session_id`는 서로 같아야 한다.
- `REQUEST_DISPATCH` 결정만 출동 건을 생성할 수 있다.
- 동일한 `decision_id`에서 출동 건을 중복 생성하지 않는다.
- AI 직접 추적 기록을 수신한 BE는 같은 추적 명령을 로직 서버로 다시 보내지 않는다.
- ACK는 수신 확인이며 실제 차량 작업 상태는 로직 서버의 실행 결과 이후 변경한다.
- 사건·명령·출동 현재 상태 변경과 상태 이력 추가는 하나의 DB 트랜잭션으로 처리한다.
- 실시간 좌표·점수·영상은 영구 저장하지 않고 최신 상태 저장소와 WebSocket으로 제공한다.
- `updated_at`은 단순 기본값만 믿지 않고 UPDATE 시 애플리케이션 또는 DB 트리거에서 갱신한다.

## 14. MVP 구현 순서

1. 로그인과 관제 담당자 조회
2. 순찰차 heartbeat·최신 텔레메트리·연결 상태 계산
3. 순찰 루트 조회와 순찰 시작
4. AI 사건·주요 판단 근거 멱등 저장
5. 사건 목록·상세와 실시간 snapshot
6. 추적 중단·복귀·경로 변경 명령과 처리 상태
7. 경찰 출동 결정과 출동 상태 이력
8. 개발용 가짜 데이터 생성기

차량·세션의 모든 상태 변화까지 영구 이력으로 보존하려면 별도 이력 테이블을 추가한다. 현재 기본 범위는 사건, 관제 결정, 차량 명령, 경찰 출동의 상태와 이력이다.

---

## 15. 전체 API 목록

> 위의 상세 설명을 구현할 때 빠르게 찾을 수 있도록 기능·메서드·경로를 한곳에 모은 목록이다.  
> `INTERNAL`은 AI·로직 서버가 BE에 보내는 서버 전용 API이고, 일반 관제 화면에서 직접 호출하지 않는다.  
> `WS`는 연결을 유지하면서 상태가 바뀔 때마다 전달하는 WebSocket이고, 영상은 별도의 WebRTC 또는 MJPEG 스트림을 사용한다.

### 15.1 인증

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 1 | 관제 담당자 로그인 | POST | `/api/v1/auth/login` | FE → BE |

### 15.2 순찰차

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 2 | 순찰차 목록 조회 | GET | `/api/v1/patrol-vehicles` | FE → BE |
| 3 | 순찰차 상세 조회 | GET | `/api/v1/patrol-vehicles/{vehicle_id}` | FE → BE |
| 4 | 순찰차 등록 | POST | `/api/v1/patrol-vehicles` | FE → BE |
| 5 | 순찰차 정보 수정 | PATCH | `/api/v1/patrol-vehicles/{vehicle_id}` | FE → BE |
| 6 | 순찰차 heartbeat 수신 | POST(INTERNAL) | `/api/v1/internal/patrol-vehicles/{vehicle_id}/heartbeat` | 로직 → BE |
| 7 | 순찰차 최신 텔레메트리 조회 | GET | `/api/v1/patrol-vehicles/{vehicle_id}/telemetry` | FE → BE |

### 15.3 순찰 루트·세션

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 8 | 순찰 루트 목록 조회 | GET | `/api/v1/patrol-routes` | FE → BE |
| 9 | 순찰 루트·경유지 상세 조회 | GET | `/api/v1/patrol-routes/{route_id}` | FE → BE |
| 10 | 루트를 선택해 순찰 시작 요청 | POST | `/api/v1/patrol-sessions` | FE → BE |
| 11 | 진행 중인 순찰 세션 조회 | GET | `/api/v1/patrol-sessions/active` | FE → BE |
| 12 | 순찰 세션 상세 조회 | GET | `/api/v1/patrol-sessions/{session_id}` | FE → BE |
| 13 | 실제 순찰 세션 상태 보고 | PATCH(INTERNAL) | `/api/v1/internal/patrol-sessions/{session_id}/status` | 로직 → BE |

### 15.4 이상주행 사건

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 14 | AI 의심·확정 사건과 주요 근거 생성·갱신 | POST(INTERNAL) | `/api/v1/internal/anomaly-events` | AI → BE |
| 15 | 이상주행 사건 목록·검색·필터 | GET | `/api/v1/anomaly-events` | FE → BE |
| 16 | 이상주행 사건 상세 조회 | GET | `/api/v1/anomaly-events/{event_id}` | FE → BE |
| 17 | 사건 판정 근거 조회 | GET | `/api/v1/anomaly-events/{event_id}/features` | FE → BE |
| 18 | 사건 상태 변경 이력 조회 | GET | `/api/v1/anomaly-events/{event_id}/histories` | FE → BE |

사건 목록에서 사용하는 대표 검색 조건:

| Query parameter | 의미 | 예시 |
|---|---|---|
| `detection_status` | AI 탐지 상태 | `CONFIRMED` |
| `case_status` | 관제 사건 처리 상태 | `OPEN` |
| `session_id` | 특정 순찰 세션 | UUID |
| `track_id` | AI 추적 차량 ID | `TRACK-17` |
| `min_score` | 최소 위험 점수 | `70` |
| `from`, `to` | 발생 시각 범위 | ISO 8601 |
| `page`, `size` | 페이지 번호와 개수 | `0`, `20` |

### 15.5 관제 결정

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 19 | 관제 결정 입력 | POST | `/api/v1/operator-decisions` | FE → BE |

`decision_type`에 따라 같은 API가 다음 업무를 처리한다.

| `decision_type` | 관제 담당자가 내리는 결정 | 사건 ID 필요 | 차량 명령 생성 |
|---|---|---|---|
| `START_PATROL` | 선택한 루트로 순찰 시작 | 아니요 | 예 |
| `REQUEST_DISPATCH` | 경찰 출동 요청 | 예 | 아니요 |
| `DO_NOT_DISPATCH` | 경찰 출동을 요청하지 않음 | 예 | 아니요 |
| `STOP_TRACKING` | 현재 이상 차량 추적 중단 | 예 | 예 |
| `RETURN_TO_PATROL` | 추적을 끝내고 순찰 루트 복귀 | 예 | 예 |
| `CHANGE_ROUTE` | 다른 순찰 루트로 변경 | 아니요 | 예 |
| `CLOSE_EVENT` | 관제 사건 처리 종료 | 예 | 아니요 |

### 15.6 차량 명령

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 20 | 차량 명령 목록 조회 | GET | `/api/v1/vehicle-commands` | FE → BE |
| 21 | 차량 명령 상세·현재 상태 조회 | GET | `/api/v1/vehicle-commands/{command_id}` | FE → BE |
| 22 | AI가 로직에 직접 보낸 자동 추적 명령 기록 | POST(INTERNAL) | `/api/v1/internal/vehicle-commands/ai-records` | AI → BE |
| 23 | 차량 명령 처리 상태 보고 | PATCH(INTERNAL) | `/api/v1/internal/vehicle-commands/{command_id}/status` | 로직 → BE |
| 24 | 차량 명령 상태 이력 조회 | GET | `/api/v1/vehicle-commands/{command_id}/histories` | FE → BE |

`POST /api/v1/internal/vehicle-commands/ai-records`는 이미 AI가 로직 서버에 직접 전달한 `START_TRACKING`을 기록하기 위한 API다. BE는 이 기록을 다시 로직 서버에 명령으로 보내지 않는다.

### 15.7 경찰 출동

| # | 기능 | 메서드 | 경로 | 호출 주체 |
|---:|---|---|---|---|
| 25 | 경찰 출동 목록 조회 | GET | `/api/v1/dispatches` | FE → BE |
| 26 | 경찰 출동 상세 조회 | GET | `/api/v1/dispatches/{dispatch_id}` | FE → BE |
| 27 | 경찰 출동 상태 변경 | PATCH | `/api/v1/dispatches/{dispatch_id}/status` | FE → BE |
| 28 | 경찰 출동 상태 이력 조회 | GET | `/api/v1/dispatches/{dispatch_id}/histories` | FE → BE |

별도의 출동 생성 API는 사용하지 않는다. `REQUEST_DISPATCH` 관제 결정을 등록할 때 BE가 같은 트랜잭션에서 출동 정보를 생성한다.

### 15.8 실시간 관제 WebSocket

| # | 기능 | 방식 | 경로·메시지 타입 | 방향 |
|---:|---|---|---|---|
| 29 | 관제 실시간 채널 연결 | WS | `/ws/monitoring` | FE ↔ BE |
| 30 | 순찰차 텔레메트리 수신 | WS | `vehicle.telemetry` | 로직 → BE → FE |
| 31 | 순찰차 연결 상태 변경 | WS | `vehicle.connection_changed` | 로직/BE → FE |
| 32 | 주변 차량 위험 점수 갱신 | WS | `target.risk_updated` | AI → BE → FE |
| 33 | 이상주행 사건 생성 알림 | WS | `anomaly.created` | BE → FE |
| 34 | 이상주행 사건 변경 알림 | WS | `anomaly.updated` | BE → FE |
| 35 | 관제 결정 등록 알림 | WS | `decision.created` | BE → FE |
| 36 | 관제 차량 명령 전달 | WS | `vehicle.command_requested` | BE → 로직 |
| 37 | 차량 명령 상태 변경 알림 | WS | `command.status_changed` | BE → FE |
| 38 | 경찰 출동 상태 변경 알림 | WS | `dispatch.status_changed` | BE → FE |

`/ws/monitoring` 연결 직후에는 현재 전체 상태인 `monitoring.snapshot`을 한 번 보내고, 이후에는 바뀐 항목만 메시지로 보낸다.

### 15.9 실시간 영상

| # | 기능 | 방식 | 경로 | 데이터 저장 |
|---:|---|---|---|---|
| 39 | 순찰차 원본 카메라 영상 시청 | WebRTC 또는 MJPEG | 스트리밍 서버에서 확정 | 저장하지 않음 |

영상 프레임은 REST나 일반 WebSocket JSON으로 전달하지 않는다. BE가 맡는다면 로그인한 관제 화면에 스트림 주소와 연결 상태만 제공한다.

### 15.10 개발용 가짜 데이터

| # | 기능 | 메서드 | 경로 | 사용 환경 |
|---:|---|---|---|---|
| 40 | 가짜 순찰차 텔레메트리 시작 | POST | `/api/v1/dev/mock/telemetry/start` | 개발 환경 |
| 41 | 가짜 순찰차 텔레메트리 중지 | POST | `/api/v1/dev/mock/telemetry/stop` | 개발 환경 |
| 42 | 가짜 이상주행 사건 생성 | POST | `/api/v1/dev/mock/anomaly-events` | 개발 환경 |
| 43 | 가짜 차량 명령 상태 진행 | POST | `/api/v1/dev/mock/vehicle-commands/{command_id}/advance` | 개발 환경 |

### 15.11 파트별 API 책임 요약

| 파트 | 직접 사용하는 API·통신 | 책임 |
|---|---|---|
| AI | `POST /internal/anomaly-events`, `POST /internal/vehicle-commands/ai-records`, `target.risk_updated` | 차량 인지·추적·위험 판단, 로직에 자동 추적 요청, BE에 사건과 화면용 상태 전달 |
| 로직 | heartbeat, 세션 상태, 명령 상태, `vehicle.telemetry`, `vehicle.command_requested` | 순찰차 자율주행, 관제 명령 실행, 실행 결과 보고 |
| BE | 모든 REST·내부 API와 `/ws/monitoring` | 인증, 최신 상태 통합, 사건·결정·명령·출동 저장, FE 중계 |
| FE | 로그인·조회·관제 결정 REST, `/ws/monitoring`, 영상 스트림 | 지도·차량·위험도·알림·이력·원본 영상 표시 |
| DB | 외부 API 없음 | 장기 보존이 필요한 사건·근거·결정·명령·출동·상태 이력 저장 |
