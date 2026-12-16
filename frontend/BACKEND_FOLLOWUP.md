# 프론트 연동 관련 백엔드 확인 사항

## 순찰 이력 담당자 이름

세션 목록과 상세 응답에 DB의 `operators.operator_name`을 `operator_name` 필드로 추가했다. 구현 위치는 `backend/src/services/patrolSessions.ts`이며, 순찰 시작과 활성 세션 응답도 같은 세션 뷰를 사용한다. 비밀번호 해시나 다른 계정 정보는 응답에 포함하지 않는다. 프론트는 로그인 계정과 무관하게 이 필드를 사용하므로 **프론트와 백엔드를 함께 배포해야** 다른 담당자의 이름이 표시된다. 백엔드가 이름을 아직 제공하지 않으면 화면에는 `담당자 정보 없음`이 표시된다.

`backend/tests/patrolSessions.test.ts`에는 다른 담당자의 세션을 로그인한 상태에서 목록과 상세의 실제 이름이 반환되는 검증을 추가했다. 프론트 이력 테스트도 다른 계정 이름 표시를 검증한다. 배포 후 서로 다른 두 계정으로 순찰 기록을 만들고 목록, 상세, 담당자 검색을 확인한다.

## 이상 알림 상태 표시

최근 이상 알림에 이미 처리한 사건이 `확인 필요`로 남는 문제를 해결하기 위해 **필수로 추가할 백엔드 API는 없습니다.** 현재 백엔드는 사건의 처리 결과를 저장하고 조회할 수 있으며, 상태 변경도 실시간으로 전송합니다. 프론트엔드가 처리 결과를 최근 알림 목록에 반영하지 않고 `localStorage`에 저장된 최초 알림을 계속 보여주는 것이 직접적인 원인입니다.

## 현재 제공되는 기능

| 용도 | 현재 계약 | 확인 위치 |
| --- | --- | --- |
| 사건 목록 조회 | `GET /anomaly-events?status=open\|closed&page=0&size=...` | `backend/src/routes/anomalyQueries.ts`, `backend/src/services/anomalyQueries.ts` |
| 사건 상세 조회 | `GET /anomaly-events/:eventId`, `outcome`, `closed_at`, `operator_decision` 포함 | `backend/src/routes/anomalyQueries.ts` |
| 철회 및 출동 결정 | `POST /anomaly-events/:eventId/decision`, 결과의 `event` 반환 | `backend/src/routes/anomalyDecisions.ts`, `backend/src/services/anomalyDecisions.ts` |
| 현장 인계 완료 | `POST /anomaly-events/:eventId/handover`, 결과의 `event` 반환 | 같은 파일 |
| 실시간 상태 변경 | `anomaly.updated` 이벤트로 변경된 사건 전송 | `backend/src/services/anomalyDecisions.ts`, `backend/src/realtime/server.ts` |
| 순찰 중 미처리 사건 | 활성 순찰 응답의 `open_events`, `closed_at`이 없는 사건만 포함 | `backend/src/services/patrolSessions.ts` |

`outcome === null`은 아직 최종 처리되지 않은 사건을 뜻합니다. `DISPATCH` 결정 직후에도 현장 인계가 끝나지 않았다면 `outcome`은 `null`이고 `operator_decision`은 `DISPATCH`입니다. 따라서 이 상태를 단순히 `확인 필요`로만 표시할지, `출동 중`으로 구분할지는 프론트 표시 정책에서 정해야 합니다. 철회와 현장 인계 완료는 각각 `WITHDRAWN`, `HANDED_OVER`로 구분할 수 있습니다.

## 프론트엔드에서 먼저 할 작업

1. 처리 API가 반환한 `result.event`로 `recentAlerts`의 동일 `event_id` 항목과 `localStorage`를 함께 갱신합니다.
2. 수신하는 `anomaly.updated` 이벤트로 현재 열려 있는 사건, 미처리 건수, 최근 알림 표시를 갱신합니다. 현재 `WorkspaceView.vue`의 실시간 핸들러는 이 이벤트를 처리하지 않습니다.
3. 페이지를 새로 열거나 새로고침했을 때 `localStorage`만 상태의 근거로 사용하지 말고 사건 목록 또는 상세 조회 결과로 재동기화합니다. 저장된 오래된 항목은 서버 응답으로 교체하거나 제거합니다.
4. `outcome`과 `operator_decision`을 함께 사용해 미결정, 출동 중, 철회, 인계 완료를 구분합니다. `outcome === null`만으로 모든 사건을 `확인 필요`로 묶지 않습니다.

## 선택적 백엔드 개선

- 최근 알림을 브라우저를 바꾸거나 저장소를 지워도 동일하게 보여줘야 한다면, 기존 `GET /anomaly-events` 목록 API를 프론트에서 사용하면 됩니다. 현재 목록은 최신 `confirmed_at` 순으로 정렬되고 페이지네이션을 지원합니다. 별도 신규 API는 우선 필요하지 않습니다.
- 특정 관제자에게만 알림을 보여야 하거나 알림의 읽음/닫음 상태를 여러 기기에서 공유해야 한다는 요구가 생기면, 사건의 처리 상태와 별개인 사용자별 알림 상태 모델 및 API를 새로 설계해야 합니다. 현재의 X 닫기는 브라우저 화면에서만 알림 창을 닫으며 사건을 처리하지 않습니다.

## 검증 기준

- 새 사건은 미처리로 표시되고, X로 알림 창을 닫아도 미처리 사건으로 남습니다.
- 철회 또는 현장 인계 완료 후 재조회와 새로고침에서도 각각의 처리 결과가 유지됩니다.
- 출동 결정 후 인계 전에는 미처리 건수에 남되, 최근 알림 문구는 `출동 중` 등 별도 상태로 구분됩니다.
- 다른 관제 화면에서 처리한 사건도 `anomaly.updated` 수신 또는 재조회 후 동일한 상태로 표시됩니다.

## 배포 환경 순찰 종료 점검

일반 종료의 `POST /patrol-sessions/:sessionId/stop`은 순찰을 즉시 `COMPLETED`로 바꾸지 않습니다. `STOP_PATROLLING` 명령을 만들고, 차량에서 해당 명령에 대한 `COMPLETED` 결과가 보고될 때 `backend/src/services/vehicleCommands.ts`가 세션을 완료 처리합니다. 따라서 종료 요청 후 새로고침해도 계속 순찰 중이고 차량이 사용 중이라면, 프론트 표시 문제와 별도로 명령 결과가 완료되지 않은 것입니다.

배포 담당자는 해당 세션의 `GET /patrol-sessions/:sessionId`에 포함된 종료 명령의 `command_status`, `failure_reason`, `requested_at`을 확인하고, 명령 전달 경로와 차량의 결과 보고가 실제 연결되는지 점검해야 합니다. `FAILED`라면 원인을 해결하고 재시도해야 하며, `PENDING`이라면 차량 응답 또는 타임아웃을 확인해야 합니다. 프론트가 완료 응답 전에 화면만 종료로 바꾸거나 차량을 선택 가능하게 만드는 것은 서버의 실제 점유 상태와 불일치하므로 해결책이 아닙니다. 강제 종료는 세션을 `FAILED`로 기록하므로 정상 종료 대용으로 자동 실행하지 않습니다.

프론트는 종료 요청 후 30초 동안 완료 응답이 없으면 `종료 요청에 실패했습니다.` 알림을 3초간 표시하고 종료 버튼을 `종료 요청`으로 바꾼 뒤 폴링을 멈춥니다. 이 시간은 사용자 피드백을 위한 프론트 타임아웃이며 서버 세션의 상태 변경 근거가 아닙니다. 네트워크 지연이나 늦은 차량 응답이 있을 수 있으므로 프론트가 자동으로 강제 종료 API를 호출하거나 세션을 `FAILED`로 간주하지 않습니다.

자동 비정상 종료가 필요하다면 백엔드가 차량의 마지막 heartbeat, 명령 전달 여부, 재시도 횟수와 서버 기준 제한 시간을 함께 판단해 세션과 차량 점유 상태를 원자적으로 갱신해야 합니다. 이 경우 `session.updated`와 `command.updated`로 확정 결과와 실패 사유를 전송해야 프론트가 서버 상태를 그대로 반영할 수 있습니다.
