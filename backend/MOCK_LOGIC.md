# 프론트 개발용 Mock 로직 서버 (Story 161)

백엔드를 실행한 뒤 별도 터미널에서 켜 두는 가짜 차량입니다. Socket.IO로
위치·속도·대상을 보내고, 관제에서 만든 명령을 받아 HTTP로 결과를 보고합니다.
실제 로직 서버가 준비되면 Mock을 종료하고 같은 계약으로 실제 서버를 연결합니다.

## 실행

backend 폴더에서 `npm ci` 후 `.env.example`을 참고해 로컬 `.env`를 준비합니다.
`INTERNAL_TOKEN`은 접속할 백엔드와 같아야 합니다. `.env`는 커밋하지 않습니다.

```bash
npm run mock:logic
```

기본 주소는 `http://localhost:3000`, 차량 코드는 `PV_001`입니다.
다른 컴퓨터의 백엔드를 사용하면 `.env`에 `MOCK_BACKEND_URL=http://서버IP:3000`을,
다른 등록 차량을 사용하면 `MOCK_VEHICLE_CODE=차량코드`를 지정합니다.
Socket.IO의 `path`는 `/ws/vehicle`입니다. URL 뒤에 붙이는 namespace가 아닙니다.
내부 토큰은 Mock 실행 담당자만 사용하며 프론트 브라우저에 넣지 않습니다.

DB 초기 데이터와 API 실행이 선행되어야 합니다. 기본 개발 계정은
`operator01 / eagleeye1234`, 차량 ID는 `00000000-0000-4000-8000-000000000101`,
A 루트 ID는 `00000000-0000-4000-8000-000000000201`입니다.
실제 환경에서는 차량·루트 목록 API 응답의 ID를 사용하세요.

## 화면 개발 순서

1. 백엔드와 Mock을 켜고 관제에 로그인합니다.
2. 프론트는 `/ws/monitoring` path로 접속하고 5초 안에 `message` 이벤트로
   `{ "type": "auth", "data": { "access_token": "로그인 JWT" } }`를 보냅니다.
3. `message` 이벤트의 `monitoring.snapshot`으로 초기 화면을 채우고,
   `vehicle.telemetry`, `target.risk_updated`, `vehicle.connection_changed`를 반영합니다.
4. 순찰 시작 API를 호출하면 Mock이 약 1초 후 성공을 보고합니다.
   `session.updated`, `command.updated`, `vehicle.status_changed`로 화면을 갱신합니다.
5. Mock 터미널에 `confirm`을 입력하면 확정 사건과 추적 상태가 발생합니다.
   `anomaly.confirmed`를 받아 팝업을 띄우고 사건 상세 API로 근거를 조회합니다.
6. 프론트에서 출동을 선택하면 추적을 유지합니다. 철회 또는 인계를 선택하면
   복귀 명령을 받아 약 1초 후 PATROLLING으로 바뀝니다.
7. 순찰 종료 명령을 받으면 IDLE과 세션 COMPLETED를 보고합니다.

## 터미널 명령

| 입력 | 결과 |
|---|---|
| `confirm` | 순찰 중 사건 1건 등록, TRACKING 전환 |
| `lost` | 추적 대상 상실, RETURNING 후 PATROLLING 자동 복귀 |
| `fail` | 다음 새 명령을 MOCK_FAILURE로 실패 처리 |
| `reconnect` | 연결을 끊고 1.5초 후 다시 접속 |
| `quit` 또는 Ctrl+C | 생성기 종료, 차량 연결 끊김 |

heartbeat는 2초마다, telemetry와 targets는 초당 5회 전송합니다.
좌표는 반지름 100의 가상 원이며 실제 MORAI 지도 경로가 아닙니다.
속도는 km/h, 방향은 rad입니다. 영상은 생성하지 않으므로 MediaMTX 연결은 별도입니다.
확정 근거의 3초 샘플은 화면 확인용이며 AI의 실제 판정 기준을 뜻하지 않습니다.

관측 좌표·점수는 백엔드의 최신값 메모리로 전달됩니다. 확정 사건·명령·세션은
기존 API 정책대로 DB에 저장됩니다. 이 프로그램은 데이터를 자동 삭제하지 않습니다.
같은 차량에 기존 `/dev/mock` 생성기나 실제 로직 서버를 동시에 실행하지 마세요.

## 재연결과 제한

서버 연결 장애 시 자동 재접속합니다. 끊긴 동안의 실시간 데이터는 쌓아두지 않습니다.
실행 중 같은 command_id를 다시 받으면 실행을 반복하지 않고 같은 결과 시각을 보고합니다.
결과 HTTP의 네트워크 오류·5xx는 재시도하고, 4xx는 로그를 남깁니다.
서버가 연결을 강제로 해제한 경우 `reconnect`로 다시 연결할 수 있습니다.

명령 기록과 차량 상태는 Mock 프로세스 메모리에 있습니다. 프로세스를 종료했다가
다시 실행하면 IDLE에서 시작하므로, 진행 중 세션은 관제에서 정리하고 새로 시작하세요.
실제 로직 서버의 SQLite 기반 재시작 복구·영속 중복 방지는 별도 검증 대상입니다.
Mock으로 통과했다고 MORAI 제어·지도 정합성·영상까지 검증된 것은 아닙니다.

## 검증

```bash
npm run db:generate
npm run typecheck
node tests/run-session-tests.cjs
```

mockLogicClient.test.ts는 실제 HTTP·Socket.IO·PostgreSQL로 실행하며 테스트 소유
계정·차량·루트·세션만 생성하고 정리합니다. 실시간 중계, 시작·종료 결과, 중복 명령,
사건 확정·대상 상실, 재접속 대기 명령, 명령 실패를 검사합니다.
