# 순찰 세션 및 차량 명령 API 검증

backend 디렉터리에서 실행합니다. 로컬 Docker PostgreSQL과 `.env`가 필요합니다.

```bash
npm run db:generate
npm run typecheck
node tests/run-session-tests.cjs
```

실제 HTTP 요청과 PostgreSQL 트랜잭션을 사용합니다. 테스트마다 UUID가 다른
관제 계정·차량·루트를 만들고, 해당 테스트 소유 데이터만 종료 시 제거합니다.
기존 개발용 계정이나 순찰 기록을 초기화하지 않습니다.

`patrolHistory.test.ts`는 다른 담당자·비활성 담당자의 이름, 차량명·사건 건수,
한국 시간 자정의 제목·기간 경계, 필터 후 전체 건수와 페이지 분할,
리터럴 검색, 잘못된 날짜·상태 거절, 민감 필드 제외를 검증한다.
경로명 변경 SQL은 연결 전용 임시 테이블에서 재실행·식별자 보존을 검증한다.

검증 범위: 인증 누락, 입력 오류, 오프라인 시작 거절, 동시 시작 중복 거절,
활성·목록·상세 조회, 출발 전 취소, 동시 종료 중복 거절, 강제 종료,
미완료 명령 실패 처리 및 열린 사건 UNRESOLVED 종료, 증거 JSON 응답 제외.

차량 명령 검증: 관제/내부 인증 구분, 결과 입력 검증, 같은 결과 재전송,
서로 다른 결과 충돌, 시작/종료 상태 전이, RETURN_TO_PATROL의 사건 보존,
동시 재시도 중복 방지, 원본 실패 명령 보존, 시간 초과 경계값(30/90초),
재시작 시 SERVER_RESTARTED 정리, 오프라인 실패, 강제 종료와 결과 보고 경합.
시간 초과 테스트는 과거 기준시각과 테스트 소유 명령을 사용하며, 그 시각 이전의
기존 PENDING 명령이 발견되면 중단합니다.

Story 83의 내부 결과 API로 실제 상태 전이가 가능합니다. 순찰 세션 단독 테스트는
DB로 RUNNING을 준비하지만, 차량 명령 테스트는 HTTP 결과 API로 전이합니다.
실제 명령 WebSocket 전송과 command.updated 알림은 Story 87의 연결 작업입니다.

운영 서버는 listen 전에 만료 PENDING을 FAILED(SERVER_RESTARTED)로 정리하고,
이후 1초마다 만료된 명령을 FAILED(TIMEOUT)으로 처리합니다. 기본 제한 시간은
START_PATROL/STOP_PATROLLING 30초, RETURN_TO_PATROL 90초이며 기존
TIMEOUT_START_PATROL_SEC / TIMEOUT_STOP_PATROLLING_SEC /
TIMEOUT_RETURN_TO_PATROL_SEC 환경변수로 조정합니다.
실제 차량 상태는 명령 결과로 바꾸지 않고 vehicle.status_changed 수신 시 갱신합니다.

## 확정 사건 등록 (Story 84)

POST /api/v1/internal/anomaly-events는 X-Internal-Token으로 인증합니다.
RUNNING 세션에 최초 등록하면 201, 동일 세션·track_id의 event_id 재전송은
기존 내용을 변경하지 않고 200을 반환합니다. 다른 사건 식별 정보는
EVENT_ID_CONFLICT, 같은 대상의 별도 열린 사건은 DUPLICATE_OPEN_EVENT입니다.
기본 필드 검증 후 세션·중복 확인을 먼저 하므로 재전송의 evidence는 재검증하지 않습니다.

검증 범위: 인증 구분, 비활성 세션, 점수 범위, 동시 중복 등록, 식별 충돌,
근거 원본 보존 및 응답 제외, 구조·1Hz 샘플·최종 점수·UTF-8/JSONB 크기 검증,
근거 생략, 종료된 대상 재등록, 등록과 강제 종료 경합.

새 사건의 DB 트랜잭션이 커밋된 뒤 anomalyNotifications에 anomaly.confirmed를
한 번 발행합니다. 재전송·롤백에는 발행하지 않습니다. 이는 프로세스 내부 연결부이며,
실제 관제 WebSocket으로 전달하는 구독자는 Story 87에서 연결해야 합니다.
따라서 Jira 84의 실시간 화면 전달 조건은 아직 검증 완료가 아닙니다.

명세 확인 필요: window_sec=180, t=0..179, 관측 시작=confirmed_at-180초이면
마지막 샘플은 confirmed_at-1초입니다. 동시에 마지막 시각=confirmed_at이라고
적혀 있어 1초 모순이 있습니다. 현재 샘플 수·t 연속성·최종 점수는 검증하지만
이 절대시각 등식은 강제하지 않습니다. 명세의 예제 above_ratio도 required_ratio보다
낮으므로 서버가 AI의 확정 판정을 다시 계산하지 않습니다.

## 사건 조회 (Story 85)

관제 JWT로 GET /api/v1/anomaly-events를 호출합니다. session_id(UUID),
status(open/closed), page(0부터), size(기본 20, 최대 100)를 지원합니다.
confirmed_at 내림차순이며 같은 시각은 event_id 내림차순으로 정렬합니다.
필터에 맞는 전체 건수와 목록은 동일 DB 스냅샷에서 읽습니다.
존재하지 않는 세션 필터는 빈 목록, 잘못된 세션/상태 필터는 422입니다.

GET /api/v1/anomaly-events/{event_id}는 confirmation_evidence를 포함합니다.
근거가 없으면 null이며, 잘못되었거나 존재하지 않는 사건 ID는 404입니다.
목록 쿼리는 근거 컬럼 자체를 읽지 않습니다. 조회는 기존 사건을 변경하지 않습니다.

통합 테스트는 인증 401/403, 필터 조합, 같은 시각의 페이지 정렬, 전체 건수,
빈 목록, size 상한, 상세 근거 원본/null, 관제 결정·종료 결과를 검증합니다.

## 관제 결정 및 인계 (Story 86)

관제 JWT로 POST /api/v1/anomaly-events/{event_id}/decision에
{ "decision": "DISPATCH" } 또는 { "decision": "WITHDRAW" }를 보냅니다.
DISPATCH는 결정 없는 열린 사건에만 허용되며 명령을 생성하지 않습니다.
WITHDRAW는 결정 전 또는 DISPATCH 사건을 WITHDRAWN으로 닫고 복귀 명령을 만듭니다.
담당자는 요청 본문이 아닌 JWT에서 가져옵니다.

POST /api/v1/anomaly-events/{event_id}/handover는 본문 없이 호출합니다.
열린 DISPATCH 사건만 HANDED_OVER로 닫고 복귀 명령을 생성합니다.
기존 출동 결정 담당자와 시각은 유지합니다. 두 API 모두 근거 JSON을 제외한
{ event, command }를 반환하며, 닫힌 사건과 종료된 세션에는 409를 반환합니다.

사건 변경과 명령 생성은 동일 트랜잭션입니다. 동일 세션·종류의 PENDING 명령이
이미 있으면 409로 거절하고 사건 변경도 롤백합니다. 오프라인일 때는 관제 결정을
저장하고 복귀 명령을 FAILED(VEHICLE_OFFLINE)로 남겨 재연결 후 재시도할 수 있습니다.
실제 명령 전송 및 anomaly.updated/command.updated 화면 알림은 Story 87에서 연결합니다.

검증: 인증 및 담당자 위조 거절, 중복 출동·철회, 출동 후 철회/인계,
철회·인계 경합, 명령 생성 실패 시 롤백, 다른 사건의 대기 복귀 명령과 충돌,
오프라인 실패 명령, 강제 종료 경합 및 기존 종료 결과 보존.

## 개발용 Mock API (Story 79)

개발 환경에서 관제 JWT로 `/api/v1/dev/mock/**`를 호출합니다.

| API | 동작 |
|---|---|
| `POST /vehicle/connect` | 가짜 heartbeat와 telemetry 시작 |
| `POST /vehicle/disconnect` | 생성기를 중지하고 즉시 OFFLINE 처리 |
| `POST /targets/start` | 가짜 대상 4대의 점수를 2초마다 갱신 |
| `POST /targets/stop` | 대상 점수 생성을 중지하고 현재 목록 비우기 |
| `GET /state?vehicle_code=` | WebSocket 확정 전 FE polling용 최신 메모리 상태 |
| `POST /anomaly-events` | 실제 사건 등록 경로로 가짜 확정 사건 저장 |
| `POST /vehicle-commands/{id}/complete` | 실제 명령 결과 경로로 성공 처리 |
| `POST /vehicle-commands/{id}/fail` | 실제 명령 결과 경로로 실패 처리 |
| `POST /vehicle/status` | 차량의 현재 작업 상태 변경 |

POST 요청에서 `vehicle_code`를 생략하면 초기 차량 `PV_001`을 사용합니다.
사건 등록은 `event_id`와 `evidence`를 생략할 수 있으며, 생략된 근거는
180개의 1 Hz 샘플로 생성됩니다. 모든 생성기는 반복 호출해도 하나만 동작합니다.

`NODE_ENV=production`이면 `ENABLE_DEV_API=true`여도 Mock 라우터를 등록하지 않습니다.
개발 환경에서도 `ENABLE_DEV_API=false`로 명시해 끌 수 있습니다. 통합 테스트는
로그인→연결→순찰→명령 완료→사건→철회→실패·재시도→종료 흐름과 두 차단 조건을
별도 프로세스에서 검증합니다. DB를 공유하는 통합 테스트는 활성 세션이 서로 섞이지
않도록 순차 실행합니다.

## 순찰차·관제 실시간 채널 (Story 87)

Socket.IO 서버는 같은 HTTP 서버에 두 경로로 붙습니다.

| 경로 | 접속자 | 인증 |
|---|---|---|
| `/ws/vehicle` | 로직 서버 또는 Mock 차량 | 연결 헤더 `X-Internal-Token` |
| `/ws/monitoring` | 관제 브라우저 | 연결 후 5초 안에 `auth` 메시지로 JWT 전송 |

업무 메시지는 `type`, UUID `message_id`, 시간대가 있는 `sent_at`, `data` 봉투를
사용합니다. 차량 채널은 heartbeat, telemetry, status_changed, risk_updated를 받고,
관제 채널은 인증 성공 직후 snapshot을 받은 다음 변경 이벤트만 받습니다.

실시간 속도와 방향 단위는 로직 서버 합의에 따라 `speed_kph`, `heading_rad`입니다.
위치·관측 대상은 최신값만 메모리에 보관하고 DB에 계속 INSERT하지 않습니다.
동일한 `message_id`를 60초 안에 다시 받으면 중복 중계하지 않습니다.

새 PENDING 명령은 연결된 해당 차량에 `command.request`로 전달합니다. 차량이 다시
연결되어 첫 정상 메시지로 `vehicle_code`를 확인하면 아직 PENDING인 명령을 요청
시각 순으로 재전송합니다. 실제 실행 중복 방지는 로직 서버 SQLite가 담당합니다.

`realtime.test.ts`는 잘못된 내부 토큰, 관제 JWT와 최초 snapshot, heartbeat ONLINE,
telemetry 중복 제거, targets 중계, 순찰 시작 명령 전달, 명령 결과에 따른 세션 갱신,
TARGET_LOST 사건 종료, 즉시 OFFLINE, 재연결 PENDING 재전송과 snapshot 복원을 실제
Socket.IO 클라이언트로 검증합니다.
