# EagleEYE backend — 관제 서버

2026-09-16 기준 구현과 EC2 수동 배포 확인 내용을 정리한다. 기획 초안의 예정 기능과 실제 구현을 구분한다.

## 지금 어디까지 만들어졌나?

백엔드는 관제 화면과 순찰차 사이의 안내 데스크다. 로그인, 순찰 시작/종료, 사건 조회·결정, 차량 명령 관리와 실시간 데이터 중계가 구현되어 있다. Mock 로직 서버로 실제 차량 없이 통신을 시험할 수 있다.

**백엔드는 EC2 수동 배포로 동작을 확인했다. Story 175의 Jenkins 자동 배포 코드는 준비 중이며, Jenkins 설치·실제 자동 배포 검증은 아직 별도 작업이다.** 실제 MORAI·프론트·영상 통합도 남아 있다.

| 영역 | 현재 상태 |
|---|---|
| 개발 환경 | Docker Compose, PostgreSQL 초기화, Prisma 연결 구현 |
| REST API | 로그인, 차량·루트·세션·명령·사건 API 구현 |
| 실시간 통신 | 차량/관제 Socket.IO 인증, snapshot, heartbeat·telemetry·targets, 상태 중계 구현 |
| 명령 처리 | 결과 보고, timeout, 재시도, 재연결 시 PENDING 재전송 구현 |
| 개발 도구 | REST Mock, 독립 Mock 로직 클라이언트, Postman, 자동 테스트 구현 |
| EC2 운영 배포 | Story 167 운영 Compose·Nginx·계정 생성·인증서 갱신 도구 구현. 운영자 수동 배포와 HTTPS·순찰 시작/종료 확인 |
| Jenkins 자동 배포 | Story 175의 Pipeline·배포 스크립트·설치 안내 작성 중. EC2 첫 실행은 아직 검증 전. [Jenkins 안내](JENKINS.md) |
| 영상 | 기존 EC2 Compose·Nginx에 MediaMTX/WebRTC 경로 구성 완료, EC2 반영·실영상 검증 대기 |
| 권한 확장 | 조회/제어 권한 구분, 한 명만 제어하는 제한 미구현 |
| 실제 차량 통합 | 로직 서버의 MORAI 제어·SQLite 실행 중복 방지와 현장 통합 검증 필요 |

## 사용하는 기술

Node.js(개발 Docker 기본 20, 운영 22), TypeScript, Express, PostgreSQL 16, Prisma, Socket.IO, Zod, bcryptjs, JWT를 사용한다.
JWT 만료 기본값은 12시간이며 환경변수로 설정한다. 차량용 내부 토큰과 관제 로그인 JWT는 구분한다.

## 기능이 움직이는 순서

1. 담당자가 로그인하고 순찰 루트 A~E 중 하나를 고른다.
2. 순찰 시작 요청으로 세션과 차량 명령을 만든다. 이때 세션은 `CREATED`다.
3. 백엔드가 연결된 로직 서버로 명령을 전송한다.
4. 로직 서버가 실제 실행 결과를 HTTP로 보고하면 세션을 `RUNNING`으로 바꾼다. 버튼 클릭만으로 출발 완료로 보지 않는다.
5. 로직 서버가 보내는 위치·속도·대상 목록을 관제 화면에 실시간 전달한다.
6. 확정 사건을 등록하면 DB에 저장하고 관제 화면에 알린다.
7. 철회하면 복귀 명령을 만든다. 출동 선택은 결정을 기록하며, 그 자체로 새 차량 명령을 만들지는 않는다.
8. 인계 완료 시 복귀 명령을 만든다. 대상 상실 시 자동 복귀는 AI → 로직 서버가 담당하고 백엔드는 보고를 받아 사건 상태를 정리한다.
9. 순찰 종료 명령의 실제 완료 보고를 받으면 세션과 미종료 사건을 정리한다.

차량의 현재 동작 상태는 별도 `vehicle.status_changed` 메시지로 보고한다. 명령 결과와 차량 상태는 서로 다른 정보다.

## 무엇을 어디에 저장하나?

| 저장 위치 | 내용 |
|---|---|
| `operators` | 관제 담당자 계정, 비밀번호 해시 |
| `patrol_vehicles` | 순찰차 등록 정보와 연결·동작 상태 |
| `patrol_routes` | 루트 코드·이름·시나리오 식별 정보 |
| `patrol_sessions` | 선택한 차량·루트·담당자, 시작/종료 시각·결과 |
| `vehicle_commands` | 차량 명령과 현재 처리 상태, 완료·실패 정보 |
| `anomaly_events` | 확정 사건, 관제 결정, 추적·출동·종료 정보, 확정 근거 |
| 서버 메모리 | 최신 telemetry·targets 등 실시간 화면용 데이터 |

- 위치와 점수의 매 순간 변화를 DB에 계속 쌓는 구조가 아니다.
- `confirmation_evidence`는 사건의 확정 근거를 저장하는 **DB의 JSONB 칸**이다. 최대 64KB로 제한하며, 사건 목록에서는 제외하고 상세 조회에서 제공한다.
- JSONB는 서버 폴더의 `.json` 파일이 아니다. 현재 하루 일지 파일 자동 생성·보관 및 매일 DB 초기화 기능은 없다.
- 따라서 “상세 정보는 아무것도 저장하지 않는다”는 초기 아이디어와 달리, 현재는 확정 근거를 저장한다. 보관 범위는 팀 정책으로 유지·조정해야 한다.
- MORAI의 `track_id`는 번호판 대신 화면에서 대상을 구분하는 값이다. 세션을 넘어 영구적으로 동일한 차량이라는 뜻은 아니다.
- 로직 서버가 `route_code`에 맞는 경로를 가지고 있다는 계약이다. 관제 지도에 그릴 좌표 제공 방식은 프론트·로직 팀과 통합 확인이 필요하다.
- SQL 정본은 [DB 초기화 SQL](db/init/01_schema.sql)이며 Prisma는 이를 바탕으로 DB를 읽어 타입을 생성한다.

## 로컬 개발 실행

Windows의 프로젝트 터미널에서 실행한다. Docker Desktop이 실행 중이어야 한다.

```powershell
cd backend
# .env가 없을 때만 복사한다. 기존 비밀번호·설정을 덮어쓰지 않는다.
Copy-Item .env.example .env
docker compose up -d --build
docker compose ps
curl.exe http://localhost:3000/health
curl.exe http://localhost:3000/health/db
```

위 주소는 기본 PORT=3000인 개발 구성 기준이다.

개발용 초기 데이터에는 `operator01` / `operator02` 계정(비밀번호 `eagleeye1234`), 순찰차 `PV_001`, 루트 `ROUTE_A`~`ROUTE_E`가 있다. **이 계정을 운영에 그대로 노출하면 안 된다.**

초기 SQL은 새 DB 볼륨을 처음 만들 때 실행된다. 파일을 수정하고 컨테이너만 재시작해도 기존 DB가 자동 변경되지는 않는다. DB 볼륨 삭제는 데이터 삭제이므로 일반 실행 절차로 사용하지 않는다.

## REST API 찾아보기

헬스 체크를 제외한 기본 접두사는 `/api/v1`이다. 아래 표는 주요 경로이며 요청/응답 세부 예시는 [Postman 안내](postman/README.md)와 [API 명세](specifications/api명세서_정리.md)를 함께 확인한다. 문서가 코드와 다르면 구현 여부부터 확인하고 계약을 맞춘다.

| 용도 | 메서드·경로 |
|---|---|
| 서버·DB 상태 | `GET /health`, `GET /health/db` |
| 로그인·내 정보 | `POST /auth/login`, `GET /auth/me` |
| 순찰차 목록·상세 | `GET /patrol-vehicles`, `GET /patrol-vehicles/:id` |
| 루트 목록 | `GET /patrol-routes` |
| 순찰 시작·조회 | `POST /patrol-sessions`, `GET /patrol-sessions` |
| 진행 세션·상세 | `GET /patrol-sessions/active`, `GET /patrol-sessions/:id` |
| 순찰 종료 | `POST /patrol-sessions/:id/stop` |
| 명령 목록·상세·재시도 | `GET /vehicle-commands`, `GET /vehicle-commands/:id`, `POST /vehicle-commands/:id/retry` |
| 로직 서버 결과 보고 | `POST /internal/vehicle-commands/:id/result` |
| 확정 사건 등록 | `POST /internal/anomaly-events` |
| 사건 목록·상세 | `GET /anomaly-events`, `GET /anomaly-events/:id` |
| 철회·출동 결정 | `POST /anomaly-events/:id/decision` |
| 인계 완료 | `POST /anomaly-events/:id/handover` |
| 개발용 REST Mock | `/dev/mock/**` — 운영 환경에서는 제공하지 않음 |

## 실시간 데이터 통신

- 차량 접속 경로: `/ws/vehicle`, 내부 토큰으로 인증.
- 관제 접속 경로: `/ws/monitoring`, 연결 후 5초 안에 JWT 인증.
- 위 값은 Socket.IO의 **path 설정**이다. 일반 WebSocket URL이나 namespace로 그대로 대체하지 않는다.
- `message` 이벤트에 `type`, `message_id`, `sent_at`, `data`를 담는다.
- 관제 인증 성공 후 `auth.ok`와 현재 상태 snapshot을 받고, 이후 변경 이벤트를 받는다.
- heartbeat로 연결 상태를 판단한다. 기본 기준은 6초까지 ONLINE, 20초까지 DEGRADED, 그 이후 OFFLINE이다.
- telemetry의 좌표는 MORAI 기준, 방향은 `heading_rad`, 속도는 `speed_kph`를 사용한다.
- 공통 메시지 검증은 [contracts.ts](src/realtime/contracts.ts), 연결·전달은 [server.ts](src/realtime/server.ts)에 있다.
- 현재 메모리 기반 최신 상태·중복 메시지 처리는 서버 재시작이나 여러 백엔드 인스턴스 사이에서 공유되지 않는다.

영상은 이 데이터 통신과 별개다. Socket.IO가 구현되었다고 카메라 영상도 재생되는 것은 아니다.

## 실제 로직 서버 없이 시험하는 방법

두 가지 Mock이 있다.

1. **REST Mock**: API로 가짜 상태·사건을 만들어 프론트와 REST 동작을 확인한다.
2. **독립 Mock 로직 클라이언트**: 가짜 순찰차 프로그램이 실제 Socket.IO로 접속하고 명령을 받아 HTTP 결과를 보고한다.

독립 Mock은 기본적으로 heartbeat를 2초마다, telemetry·targets를 초당 5회 보낸다. `confirm`, `lost`, `fail`, `reconnect` 등으로 상황을 시험한다. 실제 자율주행이나 영상은 생성하지 않는다.

[MOCK_LOGIC.md](MOCK_LOGIC.md)의 환경변수·실행 절차를 따른다.
Mock의 중복 명령 방지는 메모리 기반이므로 실제 로직 서버의 SQLite 영속 중복 방지 검증을 대신하지 않는다.

Mock 도구는 개발용이다. 운영 이미지는 개발 의존성을 제외하므로 운영 컨테이너 안에서 Mock 실행을 전제로 하지 않는다. 원격 시연용 Mock은 별도 개발 프로세스와 접속 설정이 필요하다.

## 테스트와 Postman

Postman Collection은 API 요청을 미리 적어 둔 “검사 문제집”이다.

- [Collection](postman/EagleEYE_Backend.postman_collection.json)과 [로컬 환경](postman/Local.postman_environment.json)을 가져온다.
- [Postman README](postman/README.md)에 따라 로그인부터 순서대로 실행한다.
- 01~06은 REST Mock을 포함한 개발용 실행 흐름이며, 07은 내부 API 예제다.
- 운영에서는 Mock 경로가 없으므로 개발용 Collection 전체를 그대로 운영 검증으로 사용하지 않는다.
- REST 검증만으로 Socket.IO·영상·실제 차량 동작까지 검증되지는 않는다.

자동 테스트는 [tests](tests/)에 있다. 세션, 명령, 사건 등록·조회·결정, REST Mock, 실시간 통신, 독립 Mock을 다룬다.
로컬 DB·환경변수를 준비한 뒤 전용 실행기 `node tests/run-session-tests.cjs`로 실행한다. 추가 준비는 [테스트 안내](tests/README.md)를 확인한다. 테스트는 데이터를 변경하므로 운영 DB에 실행하지 않는다.

Story 167의 로컬 회귀 테스트와 운영자가 확인한 EC2 결과는 [배포 검증 기록](tests/DEPLOYMENT_VALIDATION.md)에 구분해 적었다. 실제 MORAI 검증은 별도로 필요하다.

## EC2 백엔드 수동 배포

[S15P21A205-167](https://ssafy.atlassian.net/browse/S15P21A205-167), 에픽 51, 5 SP.

현재 `docker-compose.yml`은 개발용이다. DB/API 포트 공개, 소스 연결, 개발용 초기 계정이 있으므로 운영에 그대로 올리지 않는다.

이번 브랜치에서 구현한 운영 배포 도구:

1. [운영 Compose](docker-compose.prod.yml), [환경변수 예시](.env.production.example).
2. 비밀값 자동 생성 및 덮어쓰기 방지, 개발 계정 없는 DB 초기화, 운영 계정 생성 도구.
3. 외부 DB/API 포트 없는 Docker 네트워크와 데이터 볼륨.
4. Node 22 운영 이미지와 Nginx HTTPS·Socket.IO 프록시.
5. 인증서 최초 발급용 서비스 및 갱신 스크립트·systemd timer.
6. [EC2 단계별 배포 안내](DEPLOYMENT.md), 백업·복구 절차, HTTPS 검사 도구.

운영자가 EC2에서 수동 배포 후 외부 HTTPS 접속, 로그인, 독립 Mock의 순찰 시작/종료, 인증서 갱신 dry-run 및 자동 갱신 timer를 확인했다. 서버 장애 후 실제 차량 상태 복구와 여러 팀원 PC에서의 검증은 남아 있다.

예상 공개 진입점은 HTTPS 443이다. 80은 HTTP 리다이렉트/인증서 방식에 맞춰 결정한다. UFW는 계속 활성화하고 DB 5432를 외부에 열지 않는다. Docker의 포트 공개도 UFW와 별도로 점검한다.

[DEPLOYMENT.md](DEPLOYMENT.md)에서 MobaXterm에 입력할 명령을 순서대로 확인한다. 컨테이너 내부 health 검사는 `dc exec -T api curl -fsS http://127.0.0.1:3000/health/db`를 사용한다(`dc` 정의는 안내서 참고). 이 브랜치가 develop에 머지되어도 EC2가 자동 갱신되지는 않는다. Jenkins 또는 GitLab CI 자동화는 별도 구성이다.

## 그 이후 남은 일

- 팀의 조회/제어 권한 및 단일 제어자 정책 구현.
- MediaMTX 구성, 다른 컴퓨터에서 영상 송출·WebRTC 재생 및 지연/안정성 검증.
- 프론트의 로그인·지도·실시간 상태·사건 결정·영상 화면 통합.
- 실제 로직 서버의 MORAI 필드·단위, 시작/정지 보고, SQLite 중복 방지, 대상 상실 자동 복귀 검증.
- 재연결, 명령 지연·실패, 영상 단절, 서버 재시작을 포함한 전체 E2E 시연.
- Jenkins 배포 자동화와 운영 비밀값·로그·백업/복구 정리.

## 문서와 보안 원칙

- 현재 판단 기준은 실제 코드와 `backend/specifications`이다. 오래된 기획서만 보고 구현 완료로 판단하지 않는다.
- 이전 README의 시나리오 큐, SIM_JOB/SIM_RUN, S3 클립, LLM 관련 예정 내용을 현재 기능으로 간주하지 않는다.
- `.env`, 토큰, 개인키, 운영 비밀번호를 커밋하거나 로그에 출력하지 않는다.
- 작업 범위는 backend 폴더이며, 공부용 폴더와 명세서 모음 폴더는 커밋·푸시 대상이 아니다.
